"""Simulate (or load) a sequence, run the pipeline, report metrics, plot the map and the trajectories."""

from __future__ import annotations

import argparse
import pickle
import time
from pathlib import Path

import numpy as np
from lidar3d_slam import SlamPipeline, evaluate
from lidar3d_slam.sim import SimConfig, Simulator

LEVELS = {
    "L0": {
        "range_sigma": 0.01,
        "dropout": 0.01,
        "odom_scale": 1.0,
        "odom_yaw_bias": 0.0,
    },
    "L1": {},
    "L2": {
        "range_sigma": 0.04,
        "dropout": 0.05,
        "odom_scale": 1.04,
        "odom_yaw_bias": 0.01,
        "odom_rot_sigma": 0.002,
    },
}


def get_data(level, n, cache):
    f = Path(cache) / f"seq_{level}_{n}.pkl"
    if f.exists():
        return pickle.loads(f.read_bytes())
    sim = Simulator(SimConfig(**LEVELS[level]))
    t = time.time()
    frames, gt = sim.run(n, progress=True)
    print(f"simulated {len(frames)} sweeps in {time.time() - t:.0f}s")
    f.parent.mkdir(parents=True, exist_ok=True)
    f.write_bytes(pickle.dumps((frames, gt, sim.boxes)))
    return frames, gt, sim.boxes


def run(frames, backend, deskewer="motion", odometry="wheel", passes=1, **mods):
    modules = {"deskewer": deskewer, "odometry": odometry, **mods}
    pipe = SlamPipeline(modules, backend=backend, deskew_passes=passes)
    t = time.time()
    for fr in frames:
        pipe.process(fr)
    t_front = time.time() - t
    pipe.finalize()
    return pipe, t_front, time.time() - t


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--level", default="L1", choices=list(LEVELS))
    ap.add_argument("--n", type=int, default=0, help="sweeps (0 = whole loop)")
    ap.add_argument("--cache", default="/tmp/claude-0/s/840028564401/scratchpad/l3d")
    ap.add_argument("--odometry", default="wheel")
    ap.add_argument("--deskew", default="motion")
    ap.add_argument("--passes", type=int, default=1)
    ap.add_argument("--no-backend", action="store_true")
    ap.add_argument("--detector", default="combined")
    ap.add_argument("--plot", default="")
    a = ap.parse_args()
    frames, gt, boxes = get_data(a.level, a.n or 759, a.cache)
    pipe, tf, tt = run(
        frames,
        None if a.no_backend else {"detector": a.detector},
        a.deskew,
        a.odometry,
        a.passes,
    )
    gtl = list(gt)
    r = pipe.res
    f, rg = evaluate.ate(r.poses, gtl)
    print(
        f"front end   : ATE first-pose {f * 100:.1f} cm, rigid {rg * 100:.1f} cm, end drift {evaluate.end_error(r.poses, gtl) * 100:.1f} cm, "
        f"{np.mean([i['ms'] for i in r.info]):.0f} ms/sweep"
    )
    if pipe.backend:
        f2, rg2 = evaluate.ate(r.poses_opt, gtl)
        print(
            f"with backend: ATE first-pose {f2 * 100:.1f} cm, rigid {rg2 * 100:.1f} cm, end drift {evaluate.end_error(r.poses_opt, gtl) * 100:.1f} cm, "
            f"{len(pipe.backend.kfs)} keyframes, {len(pipe.backend.loops)} loop edges"
        )
