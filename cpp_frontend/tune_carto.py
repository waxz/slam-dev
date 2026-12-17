"""Tune Cartographer 2D by the official procedure (tuning.html, algo_walkthrough.html), ROS-free.

    python3 tune_carto.py <data_dir> <stage> [--sets L1,L2,L3,C1] [--base "<lua stmts>"] [--jobs 8]

stage "local":  loop closure off (optimize_every_n_nodes = 0, no constraint search), local SLAM poses scored;
                coordinate descent over the parameter groups below, one group at a time, keeping the best.
stage "global": loop closure on, on top of --base (the tuned local settings); optimised node poses scored.

One parameter set for all data sets ("tune for a platform, not a bag"): the objective is the geometric mean of
the first-pose ATE over the data sets. Results go to <data_dir>/tune_<stage>.jsonl, one line per (config, set).
"""

import argparse
import json
import os
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run_carto import BIN, export  # noqa: E402
from run_cpp import score  # noqa: E402

T = "TRAJECTORY_BUILDER_2D."
G = "POSE_GRAPH."

# groups in the order of the tuning guide; each option is a list of Lua statements
LOCAL_GROUPS = [
    ("submap size", [[f"{T}submaps.num_range_data = {k}"] for k in (45, 90, 180)]),
    (
        "ceres weights",
        [
            [
                f"{T}ceres_scan_matcher.translation_weight = {a}",
                f"{T}ceres_scan_matcher.rotation_weight = {b}",
            ]
            for a, b in ((1, 4), (10, 40), (100, 400), (200, 400), (1000, 4000))
        ],
    ),
    (
        "point density",
        [
            [
                f"{T}adaptive_voxel_filter.max_length = {ml}",
                f"{T}adaptive_voxel_filter.min_num_points = {mp}",
            ]
            for ml, mp in ((0.5, 200), (0.2, 400), (0.1, 800), (0.05, 1500))
        ],
    ),
    ("voxel filter", [[f"{T}voxel_filter_size = {v}"] for v in (0.025, 0.05)]),
    ("max range", [[f"{T}max_range = {r}"] for r in (30.0, 14.0)]),
    (
        "grid resolution",
        [[f"{T}submaps.grid_options_2d.resolution = {r}"] for r in (0.05, 0.03, 0.1)],
    ),
    (
        "online correlative matching",
        [[f"{T}use_online_correlative_scan_matching = {v}"] for v in ("false", "true")],
    ),
    (
        "hit / miss probability",
        [
            [
                f"{T}submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = {h}",
                f"{T}submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = {m}",
            ]
            for h, m in ((0.55, 0.49), (0.6, 0.45), (0.7, 0.4))
        ],
    ),
]

GLOBAL_GROUPS = [
    (
        "loop closure min score",
        [[f"{G}constraint_builder.min_score = {s}"] for s in (0.55, 0.65, 0.75)],
    ),
    (
        "loop closure search window",
        [
            [
                f"{G}constraint_builder.fast_correlative_scan_matcher.linear_search_window = {w}"
            ]
            for w in (7.0, 3.0, 1.0)
        ],
    ),
    (
        "odometry rotation weight",
        [
            [f"{G}optimization_problem.odometry_rotation_weight = {w}"]
            for w in (1e5, 1e3, 0)
        ],
    ),
    (
        "huber scale",
        [[f"{G}optimization_problem.huber_scale = {h}"] for h in (10.0, 1.0, 100.0)],
    ),
    (
        "optimize every n nodes",
        [[f"{G}optimize_every_n_nodes = {k}"] for k in (90, 30)],
    ),
]

LOCAL_ONLY = [
    f"{G}optimize_every_n_nodes = 0",
    f"{G}constraint_builder.sampling_ratio = 0",
]


def run_one(args):
    base, L, stmts, stage = args
    sim = Path(base) / f"nz_{L}"
    b = export(sim, "odom_imu")
    key = abs(hash((L, tuple(stmts), stage))) % 10**12
    pre = Path(base) / "tune_out" / f"{stage}_{L}_{key}"
    pre.parent.mkdir(exist_ok=True)
    env = dict(os.environ, CARTO_ODOM="1", IMU_BIAS="0.01", CARTO_SET=";".join(stmts))
    if stage == "local":
        env["CARTO_SKIP_FINAL"] = "1"
    r = subprocess.run(
        [
            "micromamba",
            "run",
            "-n",
            "carto",
            str(BIN),
            str(b),
            str(pre),
            str(HERE),
            "carto.lua",
        ],
        capture_output=True,
        text=True,
        env=env,
    )
    if r.returncode != 0:
        return {"set": L, "stmts": stmts, "failed": r.stderr[-500:]}
    tum = Path(f"{pre}_{'local' if stage == 'local' else 'global'}.tum")
    return {"set": L, "stmts": stmts, **score(sim, tum)}


def evaluate(base, sets, configs, stage, jobs, log):
    jobs_list = [(base, L, c, stage) for c in configs for L in sets]
    with ProcessPoolExecutor(jobs) as ex:
        res = list(ex.map(run_one, jobs_list))
    with open(log, "a") as f:
        for r in res:
            f.write(json.dumps(r) + "\n")
    out = []
    for c in configs:
        rows = [r for r in res if r["stmts"] == c]
        if any("failed" in r for r in rows):
            out.append((float("inf"), c, rows))
            continue
        gm = float(
            np.exp(np.mean([np.log(max(r["ate_first_cm"], 1e-3)) for r in rows]))
        )
        out.append((gm, c, rows))
    return out


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("data_dir")
    ap.add_argument("stage", choices=["local", "global"])
    ap.add_argument("--sets", default="L1,L2,L3,C1")
    ap.add_argument(
        "--base",
        default="",
        help="Lua statements (;-separated) kept fixed, e.g. the tuned local ones",
    )
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args()
    sets = a.sets.split(",")
    log = Path(a.data_dir) / f"tune_{a.stage}.jsonl"
    best = [s for s in a.base.split(";") if s] + (
        LOCAL_ONLY if a.stage == "local" else []
    )
    groups = LOCAL_GROUPS if a.stage == "local" else GLOBAL_GROUPS
    for name, options in groups:
        configs = [best + o for o in options]
        res = evaluate(a.data_dir, sets, configs, a.stage, a.jobs, log)
        for gm, c, rows in res:
            per = " ".join(
                f"{r['set']} {r.get('ate_first_cm', float('nan')):.2f}" for r in rows
            )
            print(
                f"[{name}] {gm:7.2f} cm | {per} | {' ; '.join(c[len(best) :])}",
                flush=True,
            )
        gm, c, _ = min(res, key=lambda x: x[0])
        best = c
        print(
            f"[{name}] kept: {' ; '.join(c[-len(options[0]) :])}  (geo-mean {gm:.2f} cm)",
            flush=True,
        )
    keep = [s for s in best if s not in LOCAL_ONLY]
    print("BEST", ";".join(keep), flush=True)


if __name__ == "__main__":
    main()
