#!/usr/bin/env python3
"""Compare lidar3d_slam settings on several sequences, each under input changes that should not matter (noise floor).

    python lio/tools/l3d_grid.py VARIANTS.txt --data DIR --slam3d PATH/slam3d --out DIR [--seqs a,b] [--mem-gb 16]

VARIANTS.txt: one `label|key=value key=value` per line, added to BASE. DIR holds <seq>.lid and ground_truth/.

Memory: slam3d used to load the whole sequence (7.2 GB on math-hard), and five at once froze the machine on 2026-12-23. It
now reads sweep by sweep (0.14 GB), and whatever the binary does, every run gets a hard limit of its own (a systemd scope with MemoryMax and no swap; the kernel kills that run, not the
machine), and a run starts only when the limits of all runs together stay within the budget: --mem-gb, and never more
than the memory that is free minus RESERVE_GB. Finished runs are kept in OUT/results.jsonl, so an interrupted grid resumes.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import threading
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
GB = 1024**3
RESERVE_GB = 6.0  # left to the rest of the machine
RUN_GB = 2.0  # hard limit of one run (measured 0.14 GB on math-hard; a finer map needs more)
GT = {"quad-easy": "gt-nc-quad-easy.csv", "quad-medium": "gt-nc-quad-medium.csv", "quad-hard": "gt-nc-quad-hard.csv",
      "math-hard": "gt_math_hard.csv", "stairs": "gt-nc-stairs.csv"}
BASE = ("odometry=imu deskewer=motion desk.ref=0.5 pre.voxel=0.3 pre.rmax=50 lost=coast map.voxel=1.0 "
        "map.max_pts=60 map.nearby=19 backend=0 map.res=0.10").split()
# (key, change): applied to the value the variant uses, so that a variant may set the key itself
JITTER = [None, ("pre.rmax", -0.3), ("pre.rmax", 0.3), ("pre.rmin", 0.01), ("pre.rmin", -0.01), ("pre.rmin", 0.005),
          ("pre.rmin", -0.005), ("pre.rmin", 0.015), ("pre.rmin", -0.015), ("pre.rmin", 0.02)]
DEFAULTS = {"pre.rmin": 0.8, "pre.rmax": 50.0}


def jitter_sets(sets, k):
    """The settings with the k-th input change added."""
    if JITTER[k] is None:
        return sets
    key, d = JITTER[k]
    v = next((float(x.split("=")[1]) for x in reversed(sets) if x.startswith(key + "=")), DEFAULTS[key])
    return sets + [f"{key}={v + d:g}"]


def mem_available():
    for line in open("/proc/meminfo"):
        if line.startswith("MemAvailable"):
            return int(line.split()[1]) * 1024
    raise RuntimeError("no MemAvailable in /proc/meminfo")


class Budget:
    """Admits a run only while the limits of the admitted runs fit the budget. A run that could never fit is an error."""

    def __init__(self, total):
        self.total, self.used, self.cv = total, 0, threading.Condition()

    def acquire(self, n):
        if n > self.total:
            raise MemoryError(f"one run needs a limit of {n / GB:.1f} GB, the budget is {self.total / GB:.1f} GB")
        with self.cv:
            self.cv.wait_for(lambda: self.used + n <= self.total)
            self.used += n

    def release(self, n):
        with self.cv:
            self.used -= n
            self.cv.notify_all()


def capped(cmd, limit):
    """The command inside a systemd scope that is killed when it exceeds `limit` bytes."""
    return ["systemd-run", "--user", "--scope", "--quiet", "--collect", "-p", f"MemoryMax={limit}", "-p", "MemorySwapMax=0",
            "-p", "OOMPolicy=kill", "--"] + cmd


def check_cap():
    """The limit must really work here, or nothing is started."""
    try:
        r = subprocess.run(capped([sys.executable, "-c", "x = bytearray(300 * 1024**2); print('alive')"], 100 * 1024**2),
                           capture_output=True, text=True, timeout=60)
        ok = subprocess.run(capped(["true"], 100 * 1024**2), capture_output=True, timeout=60).returncode == 0
    except (OSError, subprocess.TimeoutExpired) as e:
        sys.exit(f"cannot limit memory with systemd-run: {e}")
    if not ok or "alive" in r.stdout:
        sys.exit("systemd-run does not enforce MemoryMax here: refusing to start (it could freeze the machine)")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("variants"), ap.add_argument("--data", required=True), ap.add_argument("--slam3d", required=True)
    ap.add_argument("--out", required=True), ap.add_argument("--seqs", default="quad-easy,math-hard,stairs")
    ap.add_argument("--mem-gb", type=float, default=16.0), ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--jitter", type=int, default=5, choices=range(1, len(JITTER) + 1), help="how many of the input changes to run")
    ap.add_argument("--run-gb", type=float, default=RUN_GB, help="hard memory limit of one run")
    ap.add_argument("--timeout", type=float, default=1200)
    a = ap.parse_args()
    data, out, slam3d = Path(a.data).resolve(), Path(a.out).resolve(), Path(a.slam3d).resolve()
    out.mkdir(parents=True, exist_ok=True)
    seqs = a.seqs.split(",")
    variants = [ln.strip().split("|") for ln in open(a.variants) if "|" in ln and not ln.startswith("#")]
    check_cap()
    total = int(min(a.mem_gb * GB, mem_available() - RESERVE_GB * GB))
    if total <= 0:
        sys.exit(f"only {mem_available() / GB:.1f} GB free: not starting")
    limit = int(a.run_gb * GB)
    if limit > total:
        sys.exit(f"a run may use {a.run_gb:.1f} GB, the budget is {total / GB:.1f} GB: not starting")
    print(f"memory budget {total / GB:.1f} GB, limit per run {a.run_gb:.1f} GB", flush=True)
    exe = hashlib.sha256(slam3d.read_bytes()).hexdigest()[:12]
    log = out / "results.jsonl"
    done = {}
    if log.exists():
        for ln in log.read_text().splitlines():
            r = json.loads(ln)
            done[r["key"]] = r
    budget, lock = Budget(total), threading.Lock()

    def one(job):
        s, label, extra, k = job
        sets = jitter_sets(BASE + extra.split(), k)
        key = hashlib.sha256(" ".join([exe, s] + sets).encode()).hexdigest()[:16]
        if key in done:
            return {**done[key], "label": label, "jitter": k}
        d = out / f"{s}_{label}_{k}"
        shutil.rmtree(d, ignore_errors=True)
        d.mkdir()
        cmd = [sys.executable, str(HERE / "l3d_eval.py"), str(data / f"{s}.lid"), str(data / "ground_truth" / GT[s]),
               "--slam3d", str(slam3d), "--out", str(d), "--stamp-shift", "0.05"]
        for x in sets:
            cmd += ["--set", x]
        budget.acquire(limit)
        try:
            r = subprocess.run(capped(cmd, limit), capture_output=True, text=True, timeout=a.timeout,
                               env={**os.environ, "OMP_NUM_THREADS": str(max(1, (os.cpu_count() or 4) // a.jobs))})
            txt, rc = r.stdout + r.stderr, r.returncode
        except subprocess.TimeoutExpired:
            txt, rc = "timeout", -1
        finally:
            budget.release(limit)
        m = re.search(r"front ATE ([\d.e+-]+)", txt)
        res = {"key": key, "seq": s, "label": label, "jitter": k, "set": sets, "ate_m": float(m[1]) if m else None}
        lg = d / "run0" / "log.txt"
        if lg.exists():
            res["log"] = [ln for ln in lg.read_text().splitlines() if re.search("plane fits|rejected|per sweep", ln)]
        if m is None:  # not stored: a failed run is tried again next time
            print(f"FAILED {s} {label} {k} (exit {rc}, {'killed: memory limit?' if rc in (-9, 137) else txt[-200:]})", flush=True)
            return res
        with lock, open(log, "a") as f:
            f.write(json.dumps(res) + "\n")
            f.flush()
            os.fsync(f.fileno())
        return res

    jobs = [(s, v[0], v[1], k) for s in seqs for v in variants for k in range(a.jitter)]
    rows, bad = {}, 0
    with ThreadPoolExecutor(a.jobs) as ex:
        for r in ex.map(one, jobs):
            g = rows.setdefault((r["seq"], r["label"]), [])
            g.append(r)
            if len(g) == a.jitter:
                v = np.array([x["ate_m"] for x in g if x["ate_m"] is not None])
                bad += a.jitter - len(v)
                if len(v):
                    print(f"{r['seq']:9s} {r['label']:14s} median {np.median(v):.4f} [{v.min():.4f} .. {v.max():.4f}] n={len(v)}", flush=True)
                    for ln in next((x.get("log", []) for x in g if x.get("log")), []):
                        print("            " + ln)
    print(f"DONE, {bad} failed")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
