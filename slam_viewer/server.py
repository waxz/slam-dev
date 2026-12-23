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

Two frameworks: ours (ct_frontend --slam) and Cartographer (carto_offline of github.com/waxz/cartographer-dev, a
checkout next to this repository or CARTO_DEV, in the micromamba env "carto"; config/freiburg.lua, odometry on, no IMU; CARTO_EVENTS writes the same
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
         "--lc-bnb": ["--lc-bnb"], "--async": ["--async"],  # the back end on its own thread: never waits, the same result as synchronous
         "--lc-pair-info": ["--lc-pair-info"], "--free-space": ["--free-space"], "--map-opt": ["--map-opt", "3"]}
SEG_RE = re.compile(r"^\d+:\d+(,\d+:\d+)*$")
CARTO_DEV = Path(os.environ.get("CARTO_DEV", COMP.parent / "cartographer-dev"))
CARTO_BIN = CARTO_DEV / "build" / "carto_offline"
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


# simulated datasets (scripts/sim2d.py): one directory each; environments saved from the viewer under _envs/
SIM_DIR = Path(os.environ.get("SLAM_SIM_DIR", "/mnt/disk-1/datasets/slam_sim"))
ENV_DIRS = [COMP / "sim_envs", SIM_DIR / "_envs"]


def datasets(extra: dict[str, str]) -> list[dict]:
    """The inputs found, each with its kind: "log" (recorded sensor data: Freiburg logs with relations, the Stata
    sequence with a ground truth) or "sim" (simulated: a ground-truth trajectory, and the environment's walls)."""
    out = []
    fr = Path("/mnt/disk-1/datasets/freiburg")
    for d in sorted(fr.glob("*/scans_odom_imu_bt.bin")):
        rel = d.parent / "relations"  # in the rebuilt clock (freiburg_reader.py --relations)
        rel = rel if rel.exists() else fr / "raw" / f"{d.parent.name}.relations"
        out.append({"name": d.parent.name, "bin": str(d), "data": str(d.parent / "data.npz"), "kind": "log",
                    "relations": str(rel) if rel.exists() else None, "gt": None})
    q = Path("/mnt/disk-1/datasets/stata/seq/2012-01-27-07-37-01")
    if (q / "scans_odom_imu_bt.bin").exists():
        out.append({"name": "stata", "bin": str(q / "scans_odom_imu_bt.bin"), "data": str(q / "data.npz"), "kind": "log",
                    "relations": None, "gt": str(q / "gt.tum")})
    m = Path("/mnt/disk-1/datasets/stata/mapsim/rec1")
    if (m / "scans_odom_imu_bt.bin").exists():
        out.append({"name": "sim", "bin": str(m / "scans_odom_imu_bt.bin"), "data": str(m / "data.npz"), "kind": "sim",
                    "relations": None, "gt": str(m / "gt.tum")})
    lor = Path("/mnt/disk-1/datasets/openloris")  # OpenLORIS-Scene sequences (scripts/openloris_reader.py)
    for d in sorted(lor.glob("*/scans_odom_imu_bt.bin")) if lor.exists() else []:
        out.append({"name": "openloris:" + d.parent.name, "bin": str(d), "data": None, "kind": "log", "relations": None,
                    "gt": str(d.parent / "gt.tum") if (d.parent / "gt.tum").exists() else None})
    for d in sorted(SIM_DIR.glob("*/scans_odom_imu_bt.bin")) if SIM_DIR.exists() else []:
        r = d.parent
        meta = json.loads((r / "meta.json").read_text()) if (r / "meta.json").exists() else {}
        out.append({"name": "sim:" + r.name, "bin": str(d), "data": None, "kind": "sim", "relations": None,
                    "gt": str(r / "gt.tum") if (r / "gt.tum").exists() else None,
                    "env": str(r / "env.json") if (r / "env.json").exists() else None, "meta": meta})
    for name, path in extra.items():  # --input name=path (e.g. a repaired log); its ground truth: the dataset's
        base = next((x for x in out if name.startswith(x["name"])), None)
        out.append({"name": name, "bin": path, "data": base["data"] if base else None, "kind": "log",
                    "relations": base["relations"] if base else None, "gt": base["gt"] if base else None})
    return out


def gt_ate(gt_path: str, tum_path: str) -> dict:
    """Trajectory error against a ground truth (as scripts/map_verify.tier2_gt, numpy only): the median position
    error after aligning the first poses, and the RMSE after the best rigid fit (cm)."""
    import numpy as np

    def load(p):
        a = np.loadtxt(p, ndmin=2)
        a = a[np.argsort(a[:, 0])]
        return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]

    tg, G = load(gt_path)
    te, E = load(tum_path)
    tq = tg[(tg >= te[0]) & (tg <= te[-1])]
    Eq = np.c_[[np.interp(tq, te, E[:, k]) for k in range(3)]].T
    Gq = np.c_[[np.interp(tq, tg, G[:, k]) for k in range(3)]].T
    dth = Gq[0, 2] - Eq[0, 2]
    c, s = np.cos(dth), np.sin(dth)
    rel = Eq[:, :2] - Eq[0, :2]
    Ea = Gq[0, :2] + np.c_[c * rel[:, 0] - s * rel[:, 1], s * rel[:, 0] + c * rel[:, 1]]
    e1 = np.hypot(*(Ea - Gq[:, :2]).T)
    ma, mb = Eq[:, :2].mean(0), Gq[:, :2].mean(0)
    U, _, Vt = np.linalg.svd((Eq[:, :2] - ma).T @ (Gq[:, :2] - mb))
    R = Vt.T @ np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    e2 = np.hypot(*((Eq[:, :2] - ma) @ R.T + mb - Gq[:, :2]).T)
    return {"ate_first_cm_p50": float(np.median(e1) * 100), "ate_rigid_cm_rmse": float(np.sqrt(np.mean(e2 ** 2)) * 100)}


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

    # ---- the simulator (scripts/sim2d.py) ------------------------------------------------------------------------
    @staticmethod
    def env_path(name: str) -> Path | None:
        if not NAME_RE.match(name):
            return None
        for d in reversed(ENV_DIRS):  # a saved environment overrides a built-in one of the same name
            if (d / f"{name}.json").exists():
                return d / f"{name}.json"
        return None

    def sim_envs(self) -> list[dict]:
        out, seen = [], set()
        for d in reversed(ENV_DIRS):
            for p in sorted(d.glob("*.json")) if d.exists() else []:
                if p.stem in seen:
                    continue
                seen.add(p.stem)
                try:
                    e = json.loads(p.read_text())
                except ValueError:
                    continue
                pts = [c for w in e.get("walls", []) for c in (w[:2], w[2:])]
                xs, ys = [p_[0] for p_ in pts], [p_[1] for p_ in pts]
                out.append({"name": p.stem, "about": e.get("about", ""), "walls": len(e.get("walls", [])),
                            "obstacles": len(e.get("obstacles", [])), "route": len(e.get("route", [])),
                            "size": [round(max(xs) - min(xs), 1), round(max(ys) - min(ys), 1)] if pts else None,
                            "saved": d != ENV_DIRS[0]})
        return out

    def sim_env(self, name: str) -> dict:
        p = self.env_path(name)
        if p is None:
            raise ValueError("no such environment")
        return json.loads(p.read_text())

    def save_env(self, body: dict) -> dict:
        name = str(body.get("name") or "")
        if not NAME_RE.match(name):
            raise ValueError("name: letters, digits, . _ - (at most 80)")
        env = body.get("env") or {}
        try:
            walls = [[float(v) for v in w] for w in env.get("walls", [])]
            obst = [[float(v) for v in w] for w in env.get("obstacles", [])]
            route = [[float(v) for v in p_] for p_ in env.get("route", [])]
        except (TypeError, ValueError):
            raise ValueError("walls / obstacles: [x0, y0, x1, y1] numbers; route: [x, y] numbers") from None
        if not walls or any(len(w) != 4 for w in walls + obst) or len(route) < 2 or any(len(p_) != 2 for p_ in route):
            raise ValueError("an environment needs walls ([x0, y0, x1, y1] each) and a route of at least 2 [x, y] points")
        d = ENV_DIRS[1]
        d.mkdir(parents=True, exist_ok=True)
        out = {"name": name, "about": str(env.get("about", ""))[:200], "walls": walls, "obstacles": obst, "route": route,
               "laps": int(env.get("laps", 1) or 1)}
        (d / f"{name}.json").write_text(json.dumps(out, indent=1))
        return {"name": name}

    def sim_defaults(self) -> dict:
        sys.path.insert(0, str(COMP / "scripts"))
        import sim2d

        return sim2d.DEFAULTS

    sim_jobs_: dict = {}

    def sim_generate(self, body: dict) -> dict:
        sys.path.insert(0, str(COMP / "scripts"))
        import sim2d

        env = str(body.get("env") or "")
        ep = self.env_path(env)
        if ep is None:
            raise ValueError("no such environment")
        name = re.sub(r"[^A-Za-z0-9_.-]", "_", str(body.get("name") or env))[:60]
        if not name or name.startswith("_"):
            raise ValueError("name: letters, digits, . _ -")
        cfg = sim2d.merge(sim2d.DEFAULTS, {})
        given = body.get("config") or {}
        for sec in ("lidar", "robot", "odom"):  # only the known keys, as numbers
            for k, v in (given.get(sec) or {}).items():
                if k in cfg[sec]:
                    cfg[sec][k] = None if v in (None, "") else float(v)
        for k in ("seed", "laps"):
            if given.get(k) not in (None, ""):
                cfg[k] = int(given[k])
        with self.lock:
            j = self.sim_jobs_.get(name)
            if j and j["proc"].poll() is None:
                raise RuntimeError(f"{name}: being generated")
            out = SIM_DIR / name
            out.mkdir(parents=True, exist_ok=True)
            (out / "request.json").write_text(json.dumps(cfg, indent=1))
            cmd = ["nice", "-n", "10", sys.executable, str(COMP / "scripts" / "sim2d.py"), str(ep), str(out),
                   "--config", str(out / "request.json")]
            log = open(out / "sim.log", "w")
            self.sim_jobs_[name] = {"proc": subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT), "started": time.time(),
                                    "env": env}
        return {"name": name, "dataset": "sim:" + name}

    def sim_jobs(self) -> list[dict]:
        out = []
        for name, j in sorted(self.sim_jobs_.items(), key=lambda kv: -kv[1]["started"]):
            rc = j["proc"].poll()
            st = "running" if rc is None else "done" if rc == 0 else "failed"
            meta = {}
            if st == "done" and (SIM_DIR / name / "meta.json").exists():
                meta = json.loads((SIM_DIR / name / "meta.json").read_text())
            err = (SIM_DIR / name / "sim.log").read_text()[-400:] if st == "failed" else None
            out.append({"name": name, "dataset": "sim:" + name, "env": j["env"], "status": st,
                        "seconds": round(time.time() - j["started"], 1), "meta": meta, "error": err})
        return out

    # ---- walls (scripts/walls.py) on a finished run --------------------------------------------------------------
    def walls(self, rid: str, snap: bool = False, mode: str = "field") -> dict:
        if not NAME_RE.match(rid) or not (self.runs_dir / rid / "meta.json").exists():
            raise ValueError("no such run")
        run = self.runs_dir / rid
        meta = json.loads((run / "meta.json").read_text())
        ds = self.dataset(meta.get("dataset", ""))
        tum = run / "out.tum"
        if ds is None or not tum.exists() or tum.stat().st_size == 0:
            raise ValueError("the run has no trajectory yet (or its dataset is gone)")
        cmd = [sys.executable, str(COMP / "scripts" / "walls.py"), ds["bin"], str(tum), str(run / "walls")]
        if ds.get("env") and ds.get("gt"):
            cmd += ["--env", ds["env"], "--gt", ds["gt"]]
        if snap:
            cmd.append("--snap")
        if mode not in ("field", "lines"):
            raise ValueError("mode: field (lines and arcs) or lines")
        cmd += ["--mode", mode]
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
        if r.returncode != 0:
            raise RuntimeError("walls.py: " + (r.stderr or r.stdout)[-300:])
        out = json.loads((run / "walls" / "walls.json").read_text())
        if ds.get("env"):
            env = json.loads(Path(ds["env"]).read_text())
            out["true_walls"] = env.get("walls", [])
            out["true_arcs"] = env.get("arcs", [])
        return out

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
            rid = time.strftime("%Y%m%d-%H%M%S") + "-" + ds["name"].replace(":", "-") + "-" + ("carto-" if fw == "cartographer" else "") + label
            run = self.runs_dir / rid
            run.mkdir()
            (run / "control.txt").write_text("")
            env = dict(os.environ)
            notes: list[str] = []
            if fw == "ours":
                exe = self.bin
                if matcher == "ceres-p2l" or solver == "ceres":
                    exe = str(CERES_BIN)
                    env["LD_LIBRARY_PATH"] = str(CERES_LIB) + ":" + env.get("LD_LIBRARY_PATH", "")
                argv = [exe, ds["bin"], str(run / "out.tum"), "--slam", *[a for f in flags for a in FLAGS[f]]]
                if (ds["name"].startswith("openloris:") or ds.get("kind") == "sim") and "--odom-tau" in argv:
                    # the odometry timing-jitter prior and its heading search suit the CARMEN logs (odometry up to 180 ms
                    # late); with timely odometry (OpenLORIS, the simulator) they weaken a good heading prior: off
                    i = argv.index("--odom-tau")
                    del argv[i:i + 2]
                    if "--rot-search" in argv:
                        j = argv.index("--rot-search")
                        del argv[j:j + 2]
                    notes.append("--odom-tau / --rot-search left out (not a CARMEN log)")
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
                        str(CARTO_DEV / "config"), "freiburg.lua"]
                env.update(CARTO_IMU="0", CARTO_ODOM="1", CARTO_EVENTS=str(run / "events.jsonl"))
            meta = {"dataset": ds["name"], "framework": fw, "matcher": matcher, "solver": solver, "detectors": detectors, "flags": flags, "params": params, "label": label,
                    "segments": segments or None, "seg_init_run": seg_from or None, "realtime": realtime or None,
                    "frames": frames if realtime > 0 else None, "notes": notes,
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
            out["ground_truth"] = gt_ate(ds["gt"], str(tum))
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
                    self.send_json([{k: d.get(k) for k in ("name", "kind", "relations", "gt", "meta")} for d in datasets(v.extra)])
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
