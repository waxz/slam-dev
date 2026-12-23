#!/usr/bin/env python3
"""Score the lidar3d_slam back end on someone else's odometry (FAST-LIO2, GLIM): the back end alone, front end replaced.

    python lio/tools/l3d_backend_eval.py REC.lid GT REF_TRAJ.tum --slam3d PATH/slam3d --out DIR [--set key=value ...]

REF_TRAJ: a TUM trajectory of the IMU (lio_ref traj.tum, GLIM odom_marg.txt). It is resampled at each sweep's middle,
moved to the lidar frame, made relative to its first pose (zero start: the back end sees no ground truth), and handed to
`slam3d --odom-poses`. The input and the optimised trajectories are scored against the ground truth with the same
protocol as l3d_eval.py (IMU against ground truth, Umeyama SE(3), no lever arm). Writes DIR/result.json.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ate  # noqa: E402
import l3d_eval  # noqa: E402
import lid  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("rec"), ap.add_argument("gt"), ap.add_argument("ref")
    ap.add_argument("--slam3d", required=True), ap.add_argument("--out", required=True)
    ap.add_argument("--set", action="append", default=[]), ap.add_argument("--max-dt", type=float, default=0.05)
    ap.add_argument("--mid", type=float, default=0.05, help="seconds after the frame stamp the reference is sampled at")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    L = lid.LidFile(a.rec)
    stamps = np.array([L.frame(i)[0] for i in range(len(L.lidar_offsets))])
    ext = L.meta["extrinsics"]
    T_imu_lidar = np.asarray(ext["T_imu_lidar"], float).reshape(4, 4)
    T_lidar_imu = np.linalg.inv(T_imu_lidar)
    gt = ate.load(Path(a.gt))
    te, Te = ate.load(Path(a.ref))
    ig, Ta = ate.associate(stamps + a.mid, te, Te, 0.5, True)  # queries inside the reference's time span
    P = np.tile(np.eye(4), (len(stamps), 1, 1))
    have = np.zeros(len(stamps), bool)
    have[ig] = True
    P[ig] = Ta @ T_imu_lidar  # lidar frame
    first = np.argmax(have)
    for i in range(len(stamps)):  # frames outside the reference: hold the nearest pose
        if not have[i]:
            P[i] = P[first] if i < first else P[np.where(have)[0][np.searchsorted(np.where(have)[0], i) - 1]]
    P = np.linalg.inv(P[first]) @ P
    np.savetxt(out / "ref_poses.txt", P.reshape(-1, 16), fmt="%.12g")
    t0 = time.time()
    cmd = [a.slam3d, a.rec, "--odom-poses", str(out / "ref_poses.txt"), "--out", str(out / "poses.txt"),
           "--out-opt", str(out / "poses_opt.txt"), "--loops", str(out / "loops.txt")]
    for s in a.set:
        cmd += ["--set", s]
    r = subprocess.run(cmd, capture_output=True, text=True)
    (out / "log.txt").write_text(r.stdout + r.stderr)
    if r.returncode:
        print("slam3d failed:", r.stderr[-500:])
        return 1
    res = {"set": a.set, "ref": a.ref, "wall_s": time.time() - t0}
    for name, pf in (("input", "poses.txt"), ("optimised", "poses_opt.txt")):
        l3d_eval.poses_to_tum(out / pf, stamps + a.mid, T_lidar_imu, out / f"traj_{name}.tum")
        e = ate.evaluate(ate.load(out / f"traj_{name}.tum"), gt, None, a.max_dt, 0.0, interp=True)
        res[name] = {"ate_m": e["ate"]["rmse_m"]}
    loops = (out / "loops.txt").read_text().splitlines() if (out / "loops.txt").exists() else []
    res["loops_accepted"] = sum(l.startswith("accepted") for l in loops)
    res["loops_dropped"] = sum(l.startswith("dropped") for l in loops)
    (out / "result.json").write_text(json.dumps(res, indent=1))
    print(f"input {res['input']['ate_m']:.4g} m -> optimised {res['optimised']['ate_m']:.4g} m; "
          f"{res['loops_accepted']} loops accepted, {res['loops_dropped']} dropped; {res['wall_s']:.0f} s")
    for l in r.stdout.splitlines():
        if "verifier" in l:
            print(l)
    return 0


if __name__ == "__main__":
    sys.exit(main())
