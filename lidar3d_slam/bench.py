"""Module-swap table: the same sequence through different front-end modules, with and without the back end."""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from lidar3d_slam import evaluate
from run import get_data, run

CONFIGS = {
    "wheel+deskew": {"odometry": "wheel", "deskewer": "motion"},
    "wheel, no deskew": {"odometry": "wheel", "deskewer": "none"},
    "constvel+deskew": {"odometry": "constvel", "deskewer": "motion"},
    "constvel, no deskew": {"odometry": "constvel", "deskewer": "none"},
    "weak front end": {
        "odometry": "wheel",
        "deskewer": "none",
        "preprocessor": ("voxel", {"voxel": 0.7}),
        "local_map": ("window", {"n_scans": 4, "voxel": 0.5}),
        "matcher": ("p2plane", {"max_iter": 6, "planarity": 0.2}),
    },
}


def one(args):
    level, name, cache = args
    frames, gt, _ = get_data(level, 759, cache)
    cfg = dict(CONFIGS[name])
    try:
        pipe, tf, tt = run(
            frames,
            {"detector": "combined"},
            cfg.pop("deskewer"),
            cfg.pop("odometry"),
            1,
            **cfg,
        )
    except ValueError:  # the tracker lost the map and diverged
        return {"config": name, "failed": True}
    g = list(gt)
    r = pipe.res
    f0, r0 = evaluate.ate(r.poses, g)
    f1, r1 = evaluate.ate(r.poses_opt, g)
    return {
        "config": name,
        "front_first": f0,
        "front_rigid": r0,
        "front_end": evaluate.end_error(r.poses, g),
        "back_first": f1,
        "back_rigid": r1,
        "back_end": evaluate.end_error(r.poses_opt, g),
        "loops": len(pipe.backend.loops),
        "kfs": len(pipe.backend.kfs),
        "ms": float(np.mean([i["ms"] for i in r.info])),
        "t_back": tt - tf,
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--level", default="L2")
    ap.add_argument("--cache", default="/tmp/claude-0/s/840028564401/scratchpad/l3d")
    ap.add_argument("--configs", nargs="*", default=list(CONFIGS))
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    get_data(a.level, 759, a.cache)
    with ProcessPoolExecutor(min(len(a.configs), 4)) as ex:
        rows = list(ex.map(one, [(a.level, c, a.cache) for c in a.configs]))
    print(
        f"{'config':22s} {'front ATE':>10s} {'rigid':>7s} {'end':>7s} | {'+back ATE':>10s} {'rigid':>7s} {'end':>7s} loops ms/sweep"
    )
    for r in rows:
        if r.get("failed"):
            print(f"{r['config']:22s} diverged")
            continue
        print(
            f"{r['config']:22s} {r['front_first'] * 100:8.1f}cm {r['front_rigid'] * 100:5.1f}cm {r['front_end'] * 100:5.1f}cm | "
            f"{r['back_first'] * 100:8.1f}cm {r['back_rigid'] * 100:5.1f}cm {r['back_end'] * 100:5.1f}cm {r['loops']:5d} {r['ms']:7.0f}"
        )
    if a.out:
        Path(a.out).write_text(json.dumps(rows, indent=1))
