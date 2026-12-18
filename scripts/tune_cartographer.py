"""Run Cartographer configs over seeds/conditions in parallel and report mean ATE.

Usage: tune_cartographer.py --seeds 100 101 --name base --set 'TRAJECTORY_BUILDER_2D.x=1' ...
Results append to <work>/tune_log.jsonl. Tuning uses seeds disjoint from evaluation.
"""

import argparse
import itertools
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from evaluate import ate, load_tum

HERE = Path(__file__).resolve().parent
MODES = {"none": (0, "odom"), "imu_enc": (1, "odom_imu"), "wheel": (1, "odom")}


def sim_dir(work, cond, seed):
    d = work / f"sim_{cond}_{seed}"
    if not (d / "data.npz").exists():
        cmd = [
            sys.executable,
            str(HERE / "sim_generate.py"),
            "--out",
            str(d),
            "--duration",
            "120",
            "--seed",
            str(seed),
        ]
        if cond != "clean":
            cmd += ["--stress", cond]
        subprocess.run(cmd, check=True, capture_output=True)
    return d


def run_one(job):
    work, name, overrides, cond, seed, mode, idx = job
    odom, key = MODES[mode]
    out = work / "runs" / f"{name}_{cond}_{seed}_{mode}"
    env = dict(
        os.environ,
        CARTO_OVERRIDES=";".join(overrides),
        ROS_DOMAIN_ID=str(10 + idx % 80),
    )
    subprocess.run(
        [
            str(HERE / "cartographer" / "run.sh"),
            str(sim_dir(work, cond, seed)),
            str(out),
            str(odom),
            "4",
            key,
        ],
        env=env,
        capture_output=True,
    )
    try:
        r = ate(
            load_tum(out / "est.tum"),
            load_tum(sim_dir(work, cond, seed) / "gt.tum"),
            "se3",
            0.06,
        )
        return cond, seed, mode, r["ate_rmse"]
    except Exception:
        return cond, seed, mode, float("nan")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--work", required=True)
    ap.add_argument("--name", required=True)
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--seeds", nargs="+", type=int, required=True)
    ap.add_argument("--conds", nargs="+", default=["clean", "slip"])
    ap.add_argument("--modes", nargs="+", default=["none", "imu_enc"])
    ap.add_argument("--jobs", type=int, default=3)
    a = ap.parse_args()
    work = Path(a.work)
    (work / "runs").mkdir(parents=True, exist_ok=True)
    for c, s in itertools.product(a.conds, a.seeds):
        sim_dir(work, c, s)
    jobs = [
        (work, a.name, a.set, c, s, m, i)
        for i, (c, s, m) in enumerate(itertools.product(a.conds, a.seeds, a.modes))
    ]
    with ThreadPoolExecutor(a.jobs) as ex:
        res = list(ex.map(run_one, jobs))
    summ = {}
    for m in a.modes:
        v = [r[3] for r in res if r[2] == m]
        summ[m] = {
            "mean": float(np.nanmean(v)),
            "n_fail": int(np.isnan(v).sum()),
            "all": [round(x, 2) for x in v],
        }
    rec = {"name": a.name, "set": a.set, "seeds": a.seeds, "summary": summ}
    with open(work / "tune_log.jsonl", "a") as f:
        f.write(json.dumps(rec) + "\n")
    print(
        a.name,
        {m: round(summ[m]["mean"], 2) for m in a.modes},
        {m: summ[m]["all"] for m in a.modes},
    )
