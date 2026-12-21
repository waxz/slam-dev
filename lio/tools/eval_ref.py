#!/usr/bin/env python3
"""Run a front end (lio_ref) on a LID1 recording and score it against ground truth (docs/lio_design.md, L1).

    python lio/tools/eval_ref.py REC.lid GT.csv --config CFG.yaml --out DIR [--bin fast_lio_fastmq] [--loader loader3d]
                                 [--speed 0] [--no-lever-arm] [--skip-first-s 0] [--runs 1]

The front end and loader3d run over fastmq under a private prefix; with --speed 0 the loader waits for the front end
(back-pressure), so every scan is processed, as offline. The front end estimates the IMU body; the ground truth is
the recording's base frame, so each estimated pose is moved to the base with T_imu_base = T_base_imu^-1 from the
recording's metadata (--no-lever-arm: compare the IMU directly). Writes DIR/result.json (the front end's and the
loader's summaries, ATE / RPE from ate.py (the estimate interpolated at the GT stamps: FAST-LIO stamps a pose at the
latest kept point, which moves from scan to scan), the diagnostics' flag counts) and DIR/ate.png; with --runs N, N runs
in DIR/run<k>/ and whether their trajectories are byte-identical.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ate  # noqa: E402
import lid  # noqa: E402


def last_json(text):
    for line in reversed(text.splitlines()):
        if line.startswith("{"):
            return json.loads(line)
    return None


def run_once(rec, cfg, out, binary, loader, speed, prefix):
    out.mkdir(parents=True, exist_ok=True)
    for t in [f"{prefix}.{x}" for x in ("meta", "lidar", "imu", "odom", "ctl")] + [f"{prefix}_ref.{x}" for x in ("odom", "scan", "diag")]:
        try:
            os.unlink("/dev/shm/" + t.lstrip("/"))
        except OSError:
            pass
    with open(out / "lio_ref.log", "w") as log:
        fe = subprocess.Popen([str(binary), "--config", str(cfg), "--prefix", prefix, "--pub", prefix + "_ref", "--out", str(out)],
                              stdout=subprocess.PIPE, stderr=log, text=True)
        time.sleep(0.5)
        t0 = time.time()
        ld = subprocess.run([str(loader), str(rec), "--prefix", prefix, "--speed", f"{speed:g}"], capture_output=True, text=True)
        fe_out, _ = fe.communicate(timeout=600)
    return {"front_end": last_json(fe_out), "loader": last_json(ld.stdout), "wall_s": time.time() - t0,
            "traj_sha1": hashlib.sha1((out / "traj.tum").read_bytes()).hexdigest()}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("rec"), ap.add_argument("gt")
    ap.add_argument("--config", required=True), ap.add_argument("--out", required=True)
    ap.add_argument("--bin", default=str(Path.home() / "dev/lio_ref/build/bin/fast_lio_fastmq"))
    ap.add_argument("--loader", default=str(HERE.parent / "build" / "loader3d"))
    ap.add_argument("--speed", type=float, default=0.0)
    ap.add_argument("--no-lever-arm", action="store_true")
    ap.add_argument("--skip-first-s", type=float, default=0.0)
    ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--max-dt", type=float, default=0.02)
    ap.add_argument("--nearest", action="store_true", help="nearest pose within --max-dt, not interpolated at the GT stamps")
    a = ap.parse_args(argv)
    out = Path(a.out)
    meta = lid.LidFile(a.rec).meta
    Tbi = (meta.get("extrinsics") or {}).get("T_base_imu")
    T_est_gt = None if (a.no_lever_arm or Tbi is None) else np.linalg.inv(np.asarray(Tbi, float).reshape(4, 4))
    runs = []
    for k in range(a.runs):
        d = out if a.runs == 1 else out / f"run{k}"
        runs.append(run_once(Path(a.rec), Path(a.config), d, a.bin, a.loader, a.speed, f"lioev{os.getpid()}"))
    d0 = out if a.runs == 1 else out / "run0"
    r = ate.evaluate(ate.load(d0 / "traj.tum"), ate.load(Path(a.gt)), T_est_gt, a.max_dt, a.skip_first_s, interp=not a.nearest)
    ate.plot(r, out / "ate.png", f"{Path(a.rec).stem} · {Path(a.config).name}")
    r.pop("_aligned")
    res = {"recording": str(a.rec), "gt": str(a.gt), "config": str(a.config), "speed": a.speed, "interp": not a.nearest,
           "T_est_gt": None if T_est_gt is None else T_est_gt.round(9).tolist(),
           "lever_arm": T_est_gt is not None, "accuracy": r, "runs": runs,
           "identical": len({x["traj_sha1"] for x in runs}) == 1}
    (out / "result.json").write_text(json.dumps(res, indent=1))
    fe = runs[0]["front_end"] or {}
    print(json.dumps({"ate_rmse_m": r["ate"]["rmse_m"], "ate_max_m": r["ate"]["max_m"], "rot_rmse_deg": r["ate"]["rot_rmse_deg"],
                      "rpe": r["rpe"], "coverage": r["coverage"], "gt_length_m": r["gt_length_m"],
                      "scans": fe.get("scans_processed"), "mean_ms": fe.get("mean_ms"), "flags": fe.get("flags"),
                      "identical_runs": res["identical"], "runs": a.runs}, indent=1))


if __name__ == "__main__":
    sys.exit(main())
