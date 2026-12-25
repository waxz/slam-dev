#!/usr/bin/env python3
"""faults.py REC.cam [--at 40,90] [--len 1,3,10] [--kinds dark,drop,...] [--set a=b ...]: what does damage do to vslam?

Each fault (cpp/include/vs/faults.hpp) is put into the recording at each time; the run is compared with the ground truth and the healthy run.
  live       ATE of the live path (healthy one in the first row)
  during     largest live error while the fault lasts and 1 s after, beyond the healthy run's; both aligned on the path before the fault
  later      the same, largest from 5 to 15 s after the fault
  final      ATE of the corrected path; lost: images without a pose"""
import argparse
import json
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import score as S  # noqa: E402

KINDS = "drop half dark dim glare blur noise hand freeze left right imu".split()


def rigid(A, B):
    return S.ate.umeyama(A, B)[:2]


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("rec", type=Path), a.add_argument("--at", default="40,90"), a.add_argument("--len", default="1,3,10")
    a.add_argument("--kinds", default=",".join(KINDS)), a.add_argument("--set", action="append", default=[]), a.add_argument("--jobs", type=int, default=4)
    a.add_argument("--bin", default=str(HERE.parent / "cpp" / "build" / "vslam"))
    p = a.parse_args()
    sets = [x for s in p.set for x in ("--set", s)]
    cases = [None] + [(k, float(t), float(n)) for k in p.kinds.split(",") for n in p.len.split(",") for t in p.at.split(",")]
    with tempfile.TemporaryDirectory(dir="/dev/shm") as d:
        def run(i):
            c = cases[i]
            q = subprocess.run([p.bin, str(p.rec), "--out", f"{d}/{i}", *sets, *(["--fault", "%s:%g:%g" % c] if c else [])], capture_output=True, text=True)
            if q.returncode:
                return {"crash": q.returncode, "text": q.stderr[-200:]}
            r = json.loads(q.stdout.splitlines()[-1])
            r["live"] = S.score(p.rec, f"{d}/{i}.live.txt")["ate"]
            f = np.loadtxt(f"{d}/{i}.final.txt", ndmin=2)
            r["final"] = S.score(p.rec, f"{d}/{i}.final.txt")["ate"] if len(f) > 100 else np.nan
            r["path"] = np.loadtxt(f"{d}/{i}.live.txt")[:, :4]
            return r
        with ThreadPoolExecutor(p.jobs) as e:
            res = list(e.map(run, range(len(cases))))
    h = res[0]
    print(f"{p.rec.stem}: healthy: live {h['live']:.2f} m, final {h['final']:.2f} m, lost {h['lost']}")
    print(f"{'fault':8s} {'s':>4s} {'at':>4s} | {'during':>7s} {'later':>6s} | {'live':>6s} {'final':>6s} {'lost':>5s} loops")
    H = h["path"]
    for c, r in list(zip(cases, res))[1:]:
        k, t, n = c
        if "crash" in r:
            print(f"{k:8s} {n:4.0f} {t:4.0f} | CRASH {r['crash']} {r['text']}")
            continue
        X = r["path"]
        t0 = H[0, 0]
        Y = np.stack([np.interp(X[:, 0], H[:, 0], H[:, j]) for j in (1, 2, 3)], 1)
        s = X[:, 0] - t0
        b = s < t
        R, q = rigid(X[b, 1:], Y[b])
        e = np.linalg.norm(X[:, 1:] @ R.T + q - Y, axis=1)
        w = (s >= t) & (s < t + n + 1)
        v = (s >= t + n + 5) & (s < t + n + 15)
        later = f"{e[v].max():.2f}" if v.any() else "end"
        print(f"{k:8s} {n:4.0f} {t:4.0f} | {e[w].max() if w.any() else np.nan:7.2f} {later:>6s} | {r['live']:6.2f} {r['final']:6.2f} {r['lost']:5d} {r['loops']}", flush=True)


if __name__ == "__main__":
    main()
