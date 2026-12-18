"""SLAM live viewer: start ct_frontend runs, watch their map, trajectory and loop closures as they run, change
parameters while they run, score them when they finish. Standard library only (numpy for the score).

    ../../.venv/bin/python slam_viewer/server.py [--port 8095] [--runs /mnt/disk-1/datasets/slam_runs]
        [--bin cpp_frontend/build/ct_frontend] [--input name=path.bin ...] [--max-runs 2] [--mem 8G]

Open http://127.0.0.1:8095 (bound to 127.0.0.1 only). Each run is a folder under --runs: meta.json (dataset, options),
events.jsonl (ct_frontend --events: progress, submaps, poses, loops, counters, parameter changes), control.txt (the
live parameters: ct_frontend --control re-reads it every 50 scans), out.tum (the trajectory), out.json (its summary).
Runs are started like the batch scripts: in a systemd user scope with a memory cap and no swap, at nice 10, at most
--max-runs at once.

Runs written by another program (a 3-D lidar experiment, a replay) are viewed the same way: a folder under --runs
with meta.json {"external": true, ...} and events.jsonl (the format: README.md); it counts as running while the file
grows and has no "end" event.

Two frameworks: ours (ct_frontend --slam) and Cartographer (cpp_frontend/build_carto/carto_offline in the micromamba
env "carto", official 2-D settings from cpp_frontend/carto.lua, odometry on, no IMU; CARTO_EVENTS writes the same
event stream). Cartographer's result is carto_global.tum (scored like out.tum).

API: GET /api/datasets, GET /api/runs, GET /api/matchers, POST /api/start {dataset, framework: ours|cartographer, matcher,
flags, params, label},
POST /api/param {run, key, value}, POST /api/stop {run}, GET /api/events?run=ID[&speed=S] (server-sent events: the
file from its start, then as it grows; with speed > 0 a replay: paced by the log time, S x real time, no tail),
GET /api/score?run=ID (relation error, or ATE against a ground-truth trajectory).
"""

from __future__ import annotations

import argparse
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
COMP = HERE.parent  # the repository root
# the run options the page offers: name -> ct_frontend arguments
FLAGS = {"--lc-adaptive": ["--lc-adaptive"], "--lc-degenerate": ["--lc-degenerate"], "--lc-free-side": ["--lc-free-side"],
         "--odom-check": ["--odom-check", "10"], "--fe-fix": ["--odom-tau", "0.06", "--rot-search", "1", "--rescue", "3", "--odom-stall", "2", "--odom-seed", "0.1"],
         "--lc-bnb": ["--lc-bnb"], "--async": ["--async"],
         "--lc-pair-info": ["--lc-pair-info"], "--free-space": ["--free-space"], "--map-opt": ["--map-opt", "3"]}
SEG_RE = re.compile(r"^\d+:\d+(,\d+:\d+)*$")
CARTO_BIN = COMP / "cpp_frontend" / "build_carto" / "carto_offline"
# ct_frontend built with Ceres (-DWITH_CERES=ON in the carto env): the ceres-p2l matcher; its libraries from that env
CERES_BIN = COMP / "cpp_frontend" / "build_ceres" / "ct_frontend"
CERES_LIB = Path.home() / ".local/share/mamba/envs/carto/lib"
# --matcher (cpp_frontend/matchers.hpp): name -> description
MATCHERS = {
    "ct": "continuous-time GICP / point-to-line with priors (default)",
    "ct-p2l": "continuous-time, point-to-line only",
    "ct-gicp": "continuous-time, GICP only",
    "icp-p2l": "single-pose ICP, point-to-line, adaptive threshold (KISS-ICP)",
    "icp-symm": "single-pose ICP, symmetric residuals (Rusinkiewicz 2019)",
    "icp-p2c": "single-pose ICP, point-to-centroid",
    "csm+ct": "correlative search (x, y, heading), then continuous-time refinement",
    "ceres-p2l": "single-pose point-to-line solved by Ceres (needs build_ceres)",
}
# --solver (ct_kfmap.hpp): the pose-graph solver
SOLVERS = {
    "ceres": "Ceres, sparse Cholesky: same accuracy, 10-20x faster optimisation (default; needs build_ceres)",
    "gn-pcg": "Gauss-Newton, preconditioned conjugate gradients",
    "lm-pcg": "Levenberg-Marquardt on the same linear solver",
}
# --lc-detectors: loop candidate sources
DETECTORS = ["radius", "overlap", "place", "sc"]
T_RE = re.compile(rb'"t":(-?[0-9.]+)')
NAME_RE = re.compile(r"^[A-Za-z0-9_.-]{1,80}$")


def datasets(extra: dict[str, str]) -> list[dict]:
    """The inputs found: Freiburg logs (relations), Stata sequence and simulation (ground-truth trajectory)."""
    out = []
    fr = Path("/mnt/disk-1/datasets/freiburg")
    for d in sorted(fr.glob("*/scans_odom_imu_bt.bin")):
        rel = fr / "raw" / f"{d.parent.name}.relations"
        out.append({"name": d.parent.name, "bin": str(d), "data": str(d.parent / "data.npz"),
                    "relations": str(rel) if rel.exists() else None, "gt": None})
    q = Path("/mnt/disk-1/datasets/stata/seq/2012-01-27-07-37-01")
    if (q / "scans_odom_imu_bt.bin").exists():
        out.append({"name": "stata", "bin": str(q / "scans_odom_imu_bt.bin"), "data": str(q / "data.npz"),
                    "relations": None, "gt": str(q / "gt.tum")})
    m = Path("/mnt/disk-1/datasets/stata/mapsim/rec1")
    if (m / "scans_odom_imu_bt.bin").exists():
        out.append({"name": "sim", "bin": str(m / "scans_odom_imu_bt.bin"), "data": str(m / "data.npz"),
                    "relations": None, "gt": str(m / "gt.tum")})
    for name, path in extra.items():  # --input name=path (e.g. a repaired log); its ground truth: the dataset's
        base = next((x for x in out if name.startswith(x["name"])), None)
        out.append({"name": name, "bin": path, "data": base["data"] if base else None,
                    "relations": base["relations"] if base else None, "gt": base["gt"] if base else None})
    return out


class Viewer:
    def __init__(self, a):
        self.runs_dir = Path(a.runs).expanduser()
        self.runs_dir.mkdir(parents=True, exist_ok=True)
        self.bin = str((COMP / a.bin).resolve()) if not os.path.isabs(a.bin) else a.bin
        self.extra = dict(x.split("=", 1) for x in a.input)
        self.max_runs, self.mem = a.max_runs, a.mem
        self.procs: dict[str, subprocess.Popen] = {}
        self.lock = threading.Lock()

    def dataset(self, name):
        return next((d for d in datasets(self.extra) if d["name"] == name), None)

    def status(self, rid):
        p = self.procs.get(rid)
        if p is not None and p.poll() is None:
            return "running"
        run = self.runs_dir / rid
        ev = run / "events.jsonl"
        if p is None and ev.exists():  # a run another program writes (an external producer: meta.json "external")
            meta = json.loads((run / "meta.json").read_text())
            if meta.get("external"):
                with open(ev, "rb") as fh:
                    fh.seek(max(0, ev.stat().st_size - 4096))
                    ended = b'"e":"end"' in fh.read()
                if ended:
                    return "finished"
                return "running" if time.time() - ev.stat().st_mtime < 15 else "stopped"
        if p is None and ev.exists() and time.time() - ev.stat().st_mtime < 15:  # started before a server restart
            with open(ev, "rb") as fh:
                fh.seek(max(0, ev.stat().st_size - 4096))
                if b'"e":"end"' not in fh.read():
                    return "running"
        if p is not None:
            return "finished" if p.returncode == 0 else "stopped" if p.returncode in (-15, -9, 143, 137) else "failed"
        if ev.exists():
            with open(ev, "rb") as fh:
                fh.seek(max(0, ev.stat().st_size - 4096))
                if b'"e":"end"' in fh.read():
                    return "finished"
        if (run / "out.json").exists() and (run / "out.json").stat().st_size > 0 and (run / "out.tum").exists():
            return "finished"
        return "stopped"

    def runs(self):
        out = []
        for r in sorted(self.runs_dir.iterdir(), key=lambda p: p.stat().st_mtime, reverse=True):
            if not (r / "meta.json").exists():
                continue
            meta = json.loads((r / "meta.json").read_text())
            out.append({**meta, "id": r.name, "status": self.status(r.name)})
        return out

    @staticmethod
    def matcher_ok(name: str) -> bool:
        return name != "ceres-p2l" or CERES_BIN.exists()

    def matchers(self) -> list[dict]:
        return [{"name": k, "about": v, "available": self.matcher_ok(k)} for k, v in MATCHERS.items()]

    def backends(self) -> dict:
        return {"solvers": [{"name": k, "about": v, "available": k != "ceres" or CERES_BIN.exists()} for k, v in SOLVERS.items()],
                "detectors": DETECTORS}

    def start(self, body):
        ds = self.dataset(str(body.get("dataset", "")))
        if ds is None:
            raise ValueError("no such dataset")
        fw = str(body.get("framework") or "ours")
        if fw not in ("ours", "cartographer"):
            raise ValueError("framework: ours or cartographer")
        cbin = Path(ds["bin"]).parent / "carto_odom_imu_bt.bin"
        if fw == "cartographer" and not cbin.exists():
            raise ValueError(f"no Cartographer input for {ds['name']} ({cbin.name})")
        flags = [f for f in body.get("flags", []) if f in FLAGS] if fw == "ours" else []
        segments = str(body.get("segments") or "").replace(" ", "")
        if segments and not SEG_RE.match(segments):
            raise ValueError("segments: scan ranges a:b,c:d")
        if segments and fw != "ours":
            raise ValueError("segments: ours only")
        realtime = float(body.get("realtime") or 0)
        if not 0 <= realtime <= 1000:
            raise ValueError("realtime: a speed between 0 (as fast as it goes) and 1000")
        frames = str(body.get("frames") or "latest")
        if frames not in ("latest", "queue", "step"):
            raise ValueError("frames: latest (drop to the newest), queue (every frame, lag grows) or step (every frame, "
                             "the clock waits)")
        seg_from = str(body.get("seg_init_run") or "")
        if seg_from and (not NAME_RE.match(seg_from) or not (self.runs_dir / seg_from / "meta.json").exists()):
            raise ValueError("start poses: no such run")
        params = {str(k): float(v) for k, v in (body.get("params") or {}).items() if re.match(r"^[a-z_]{2,40}$", str(k))}
        matcher = str(body.get("matcher") or "ct")
        if fw != "ours":
            matcher = None
        elif matcher not in MATCHERS:
            raise ValueError("matcher: one of " + ", ".join(MATCHERS))
        elif not self.matcher_ok(matcher):
            raise ValueError(f"matcher {matcher}: not built here (cpp_frontend/build_ceres, -DWITH_CERES=ON)")
        default_solver = "ceres" if CERES_BIN.exists() else "gn-pcg"
        solver = str(body.get("solver") or default_solver) if fw == "ours" else None
        if solver is not None and solver not in SOLVERS:
            raise ValueError("solver: one of " + ", ".join(SOLVERS))
        if solver == "ceres" and not CERES_BIN.exists():
            raise ValueError("solver ceres: not built here (cpp_frontend/build_ceres, -DWITH_CERES=ON)")
        detectors = body.get("detectors")
        if fw != "ours" or detectors is None:
            detectors = None
        else:
            detectors = [d for d in detectors if d in DETECTORS]
            if not detectors:
                raise ValueError("detectors: at least one of " + ", ".join(DETECTORS))
        with self.lock:
            running = [k for k, p in self.procs.items() if p.poll() is None]
            if len(running) >= self.max_runs:
                raise RuntimeError(f"{len(running)} runs going (at most {self.max_runs}): stop one or wait")
            label = re.sub(r"[^A-Za-z0-9_.-]", "_", str(body.get("label") or "run"))[:40]
            rid = time.strftime("%Y%m%d-%H%M%S") + f"-{ds['name']}-" + ("carto-" if fw == "cartographer" else "") + label
            run = self.runs_dir / rid
            run.mkdir()
            (run / "control.txt").write_text("")
            env = dict(os.environ)
            if fw == "ours":
                exe = self.bin
                if matcher == "ceres-p2l" or solver == "ceres":
                    exe = str(CERES_BIN)
                    env["LD_LIBRARY_PATH"] = str(CERES_LIB) + ":" + env.get("LD_LIBRARY_PATH", "")
                argv = [exe, ds["bin"], str(run / "out.tum"), "--slam", *[a for f in flags for a in FLAGS[f]]]
                if matcher != "ct":
                    argv += ["--matcher", matcher]
                argv += ["--solver", solver]
                if detectors is not None:
                    argv += ["--lc-detectors", ",".join(detectors)]
                if realtime > 0:
                    argv += ["--realtime", f"{realtime:g}", "--realtime-mode", frames]
                if segments:
                    argv += ["--segments", segments]
                    if seg_from:
                        argv += ["--seg-init", self.seg_init(seg_from, run / "seg_init.tum")]
                for k, v in params.items():
                    argv += ["--kp", f"{k}={v:g}"]
                argv += ["--events", str(run / "events.jsonl"), "--control", str(run / "control.txt"),
                         "--dump-graph", str(run / "graph.txt")]  # the pose graph: for the interactive loop editor
            else:
                params = {}
                argv = ["micromamba", "run", "-n", "carto", str(CARTO_BIN), str(cbin), str(run / "carto"),
                        str(COMP / "cpp_frontend"), "carto.lua"]
                env.update(CARTO_IMU="0", CARTO_ODOM="1", CARTO_EVENTS=str(run / "events.jsonl"))
            meta = {"dataset": ds["name"], "framework": fw, "matcher": matcher, "solver": solver, "detectors": detectors, "flags": flags, "params": params, "label": label,
                    "segments": segments or None, "seg_init_run": seg_from or None, "realtime": realtime or None,
                    "frames": frames if realtime > 0 else None,
                    "argv": argv, "started": time.strftime("%Y-%m-%d %H:%M:%S")}
            (run / "meta.json").write_text(json.dumps(meta, indent=1))
            cmd = ["systemd-run", "--user", "--scope", "--quiet", "-p", f"MemoryMax={self.mem}", "-p", "MemorySwapMax=0",
                   "nice", "-n", "10", *argv]
            with open(run / "out.json", "w") as fo, open(run / "err.txt", "w") as fe:
                self.procs[rid] = subprocess.Popen(cmd, stdout=fo, stderr=fe, start_new_session=True, cwd=str(run), env=env)
        return {"id": rid}

    def seg_init(self, rid, out):
        """Segment start poses from another run: its online trajectory (the pose it had live at each scan) if it has
        finished, else its progress events (a few a second), as a TUM file."""
        src = self.runs_dir / rid
        online = src / "out.tum.online.tum"
        if online.exists() and online.stat().st_size:
            out.write_bytes(online.read_bytes())
            return str(out)
        meta = json.loads((src / "meta.json").read_text())
        ds = self.dataset(meta.get("dataset", ""))
        if ds is None or not ds.get("data"):
            raise ValueError("start poses: that run's dataset has no timestamps")
        import numpy as np

        t = np.load(ds["data"])["t"]
        lines = []
        with open(src / "events.jsonl", "rb") as fh:
            for ln in fh:
                if not ln.startswith(b'{"e":"prog"'):
                    continue
                try:
                    e = json.loads(ln)
                except ValueError:
                    continue
                i, th = int(e["i"]), float(e["th"])
                if 0 <= i < len(t):
                    lines.append(f"{t[i]:.6f} {e['x']:.6f} {e['y']:.6f} 0 0 0 {np.sin(th / 2):.12f} {np.cos(th / 2):.12f}\n")
        if not lines:
            raise ValueError("start poses: that run has no progress yet")
        out.write_text("".join(lines))
        return str(out)

    def stop(self, rid):
        p = self.procs.get(rid)
        if p is not None and p.poll() is None:
            os.killpg(p.pid, signal.SIGTERM)
            return {}
        # a run started before a server restart: its processes are found by the events file on their command line
        meta = json.loads((self.runs_dir / rid / "meta.json").read_text())
        if meta.get("external"):
            raise ValueError("written by another program: stop it there")
        key = str(self.runs_dir / rid / "events.jsonl").encode()
        hit = []
        for d in Path("/proc").iterdir():
            if d.name.isdigit():
                try:
                    if key in (d / "cmdline").read_bytes():
                        hit.append(int(d.name))
                except OSError:
                    pass
        if not hit:
            raise ValueError("not running")
        for pid in hit:
            try:
                os.kill(pid, signal.SIGTERM)
            except OSError:
                pass
        return {}

    def set_param(self, rid, key, value):
        if self.status(rid) != "running":
            raise ValueError("not running")
        if not re.match(r"^[a-z_]{2,40}$", key):
            raise ValueError("bad parameter name")
        f = self.runs_dir / rid / "control.txt"
        cur = dict(line.split() for line in f.read_text().splitlines() if len(line.split()) == 2)
        cur[key] = f"{float(value):g}"
        f.write_text("".join(f"{k} {v}\n" for k, v in cur.items()))
        return {}

    def score(self, rid):
        run = self.runs_dir / rid
        meta = json.loads((run / "meta.json").read_text())
        ds = self.dataset(meta.get("dataset", ""))
        tum = run / ("carto_global.tum" if meta.get("framework") == "cartographer" else "out.tum")
        if not tum.exists() or tum.stat().st_size == 0:
            raise ValueError("no trajectory yet")
        sys.path.insert(0, str(COMP / "scripts"))
        import numpy as np

        out = {}
        try:
            txt = (run / "out.json").read_text()
            m = re.findall(r"\{\"[a-z_]+\".*\}", txt)
            out["summary"] = json.loads(m[-1]) if m else {}
        except (ValueError, OSError):
            pass
        if ds and ds["relations"]:
            import eval_relations as ER

            R = np.loadtxt(ds["relations"], ndmin=2)
            te, E = ER.load_tum(str(tum))

            def idx(tq):
                k = np.clip(np.searchsorted(te, tq), 1, len(te) - 1)
                return np.where(np.abs(te[k - 1] - tq) < np.abs(te[k] - tq), k - 1, k)

            r = ER.rel(E, idx(R[:, 0]), idx(R[:, 1]))
            c, s = np.cos(R[:, 7]), np.sin(R[:, 7])
            dx, dy = r[:, 0] - R[:, 2], r[:, 1] - R[:, 3]
            et = np.hypot(c * dx + s * dy, -s * dx + c * dy)
            er = np.degrees(np.abs(ER.wrap(r[:, 2] - R[:, 7])))
            lng = np.abs(R[:, 1] - R[:, 0]) > 10
            out["relations"] = {"mean_cm": float(et.mean() * 100), "mean_deg": float(er.mean()),
                                "revisits_mean_cm": float(et[lng].mean() * 100) if lng.any() else None,
                                "revisits_within_1m_pct": float(np.mean(et[lng] <= 1) * 100) if lng.any() else None,
                                "max_cm": float(et.max() * 100), "n": int(len(et))}
        if ds and ds["gt"]:
            from map_verify import tier2_gt, load_tum

            out["ground_truth"] = tier2_gt(ds["gt"], load_tum(str(tum)))
        return out


def make_handler(v: Viewer):
    class H(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):  # quiet
            pass

        def send_json(self, obj, code=200):
            b = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            u = urlparse(self.path)
            q = {k: v2[0] for k, v2 in parse_qs(u.query).items()}
            try:
                if u.path in ("/", "/index.html"):
                    b = (HERE / "index.html").read_bytes()
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(b)))
                    self.end_headers()
                    self.wfile.write(b)
                elif u.path == "/api/datasets":
                    self.send_json([{k: d[k] for k in ("name", "relations", "gt")} for d in datasets(v.extra)])
                elif u.path == "/api/runs":
                    self.send_json(v.runs())
                elif u.path == "/api/matchers":
                    self.send_json(v.matchers())
                elif u.path == "/api/backends":
                    self.send_json(v.backends())
                elif u.path == "/api/score":
                    self.send_json(v.score(self.run_id(q)))
                elif u.path == "/api/events":
                    self.stream(self.run_id(q), float(q.get("speed") or 0))
                else:
                    self.send_json({"error": "not found"}, 404)
            except (ValueError, RuntimeError, OSError) as e:
                self.send_json({"error": str(e)}, 400)

        def do_POST(self):
            u = urlparse(self.path)
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n) or b"{}")
                if u.path == "/api/start":
                    self.send_json(v.start(body))
                elif u.path == "/api/stop":
                    self.send_json(v.stop(self.run_id(body)))
                elif u.path == "/api/param":
                    self.send_json(v.set_param(self.run_id(body), str(body["key"]), body["value"]))
                else:
                    self.send_json({"error": "not found"}, 404)
            except (ValueError, RuntimeError, OSError, KeyError) as e:
                self.send_json({"error": str(e)}, 400)

        def run_id(self, q):
            rid = str(q.get("run", ""))
            if not NAME_RE.match(rid) or not (v.runs_dir / rid / "meta.json").exists():
                raise ValueError("no such run")
            return rid

        def stream(self, rid, speed=0.0):
            """The events file as server-sent events: everything so far, then what is appended, until the run ends.
            speed > 0: a replay, paced by the progress events' log time (speed x real time), then eof."""
            f = v.runs_dir / rid / "events.jsonl"
            if speed > 0:
                return self.replay(f, speed)
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            for _ in range(100):  # the run may not have opened its file yet
                if f.exists():
                    break
                time.sleep(0.1)
            pos, buf, last_beat = 0, b"", time.time()
            try:
                while True:
                    chunk = b""
                    if f.exists():
                        with open(f, "rb") as fh:
                            fh.seek(pos)
                            chunk = fh.read(4 << 20)
                        pos += len(chunk)
                    if chunk:
                        buf += chunk
                        lines = buf.split(b"\n")
                        buf = lines[-1]
                        out = b"".join(b"data: " + ln + b"\n\n" for ln in lines[:-1] if ln)
                        self.wfile.write(out)
                        self.wfile.flush()
                        continue
                    if v.status(rid) != "running":
                        self.wfile.write(b"event: eof\ndata: {}\n\n")
                        self.wfile.flush()
                        return
                    if time.time() - last_beat > 10:
                        self.wfile.write(b": beat\n\n")
                        self.wfile.flush()
                        last_beat = time.time()
                    time.sleep(0.2)
            except (BrokenPipeError, ConnectionResetError):
                return

        def replay(self, f, speed):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            t_first, w0, pending = None, time.time(), []
            try:
                with open(f, "rb") as fh:
                    for ln in fh:
                        ln = ln.rstrip(b"\n")
                        if not ln:
                            continue
                        if ln.startswith(b'{"e":"prog"'):
                            m = T_RE.search(ln)
                            if m:
                                t = float(m.group(1))
                                if t_first is None:
                                    t_first = t
                                wait = w0 + (t - t_first) / speed - time.time()
                                if wait > 0:  # flush what is due, then wait for this one's time
                                    if pending:
                                        self.wfile.write(b"".join(pending)); self.wfile.flush(); pending = []
                                    time.sleep(min(wait, 5.0))
                                    if wait > 5.0:  # a long pause in the log (the robot stopped): do not wait it out
                                        w0 -= wait - 5.0
                        pending.append(b"data: " + ln + b"\n\n")
                        if len(pending) > 200:
                            self.wfile.write(b"".join(pending)); self.wfile.flush(); pending = []
                if pending:
                    self.wfile.write(b"".join(pending))
                self.wfile.write(b"event: eof\ndata: {}\n\n")
                self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                return

    return H


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8095)
    ap.add_argument("--runs", default="/mnt/disk-1/datasets/slam_runs")
    ap.add_argument("--bin", default="cpp_frontend/build/ct_frontend")
    ap.add_argument("--input", action="append", default=[], help="name=path.bin: another input (ground truth: the "
                                                                   "dataset its name starts with)")
    ap.add_argument("--max-runs", type=int, default=2)
    ap.add_argument("--mem", default="8G")
    a = ap.parse_args()
    v = Viewer(a)
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), make_handler(v))
    print(f"SLAM viewer: http://127.0.0.1:{a.port}  (runs in {v.runs_dir}, binary {v.bin})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
