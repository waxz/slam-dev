#!/usr/bin/env python3
"""Run lidar3d_slam (C++ slam3d) on a recording and score it like eval_ref.py.

    python lio/tools/l3d_eval.py REC GT --slam3d PATH/slam3d --out DIR [--set key=value ...] [--runs 1]
                                 [--max-frames N] [--extrinsics JSON] [--imu TOPIC]

REC is a LID1 file, or a bag (parts of a split one: a.bag,b.bag), which slam3d reads itself (ROS 1) or gets through a
pipe (ROS 2). Either way sweep by sweep: no copy of the recording is written. Poses (row-major 4x4 of the lidar) -> TUM of the IMU frame (the
recording's T_imu_lidar), scored against the ground truth with the published protocol (IMU against ground truth, no lever arm).
"""
from __future__ import annotations

import argparse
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


def is_bag(rec):
    return not str(rec).endswith(".lid")


def source(rec, file=None, imu=None):
    """(extrinsics, topics) of the recording; a bag's own extrinsics are filled from a JSON file."""
    if not is_bag(rec):
        return lid.LidFile(rec).meta["extrinsics"], {}
    b = lid.Bag(str(rec).split(","), imu=imu)
    meta = {"extrinsics": b.extrinsics()}
    topics = {"lidar": b.lidar.topic, "imu": b.imu.topic if b.imu else None}
    b.reader.close()
    if file:
        lid.fill_extrinsics(meta, lid.extrinsics_file(file))
    return meta["extrinsics"], topics


def run_slam3d(slam3d, rec, args, topics=None):
    """slam3d on the recording: (return code, its output). It reads LID1 and ROS 1 bags itself; other bags are decoded
    here into a pipe."""
    # OpenMP's idle threads must not spin: they take the cores from the bag reader (12 -> 8-9 ms per sweep)
    env = {"OMP_WAIT_POLICY": "passive", **os.environ}
    opt = [x for k in ("lidar", "imu") if (topics or {}).get(k) for x in ("--" + k, topics[k])]
    parts = str(rec).split(",")
    if not is_bag(rec) or all(p.endswith(".bag") for p in parts):
        r = subprocess.run([slam3d, str(rec)] + opt + args, capture_output=True, text=True, env=env)
        return r.returncode, r.stdout + r.stderr
    src = subprocess.Popen([sys.executable, str(HERE / "lid.py"), "stream"] + parts + opt, stdout=subprocess.PIPE)
    r = subprocess.run([slam3d, "-"] + args, stdin=src.stdout, capture_output=True, text=True, env=env)
    src.stdout.close()  # slam3d stopped early (--n): the decoder gets a broken pipe
    src.wait()
    return r.returncode, r.stdout + r.stderr


def poses_to_tum(path, stamps, T_lidar_imu, out):
    P = np.loadtxt(path).reshape(-1, 4, 4)
    n = min(len(P), len(stamps))
    with open(out, "w") as f:
        for t, T in zip(stamps[:n], P[:n]):
            Ti = T @ T_lidar_imu
            q = ate.R_quat(Ti[:3, :3])
            f.write(f"{t:.9f} {Ti[0, 3]:.6f} {Ti[1, 3]:.6f} {Ti[2, 3]:.6f} {q[0]:.8f} {q[1]:.8f} {q[2]:.8f} {q[3]:.8f}\n")


def write_state(d, stamps):
    """info.txt (ms, rms, matched points, iterations, degenerate per sweep) -> state.csv as analyze.py reads it"""
    info = np.loadtxt(d / "info.txt", ndmin=2)
    n = min(len(info), len(stamps))
    np.savetxt(d / "state.csv", np.c_[stamps[:n], info[:n, 2], info[:n, 1], info[:n, 3]], delimiter=",",
               header="stamp,effective,res_mean,iters", comments="")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("rec"), ap.add_argument("gt"), ap.add_argument("--slam3d", required=True), ap.add_argument("--out", required=True)
    ap.add_argument("--config", help="a slam3d configuration (lidar3d_slam/config/*.conf); --set overrides it")
    ap.add_argument("--set", action="append", default=[]), ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--max-frames", type=int, default=0)
    ap.add_argument("--extrinsics", help="JSON extrinsics for a bag without /tf_static")
    ap.add_argument("--imu", help="the IMU topic of a bag (lid.py chooses one when it is not given)")
    ap.add_argument("--max-dt", type=float, default=0.05)
    ap.add_argument("--stamp-shift", type=float, default=0.0, help="the poses belong to this many seconds after each frame stamp (deskew ref 0.5: 0.05)")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    ext, topics = source(a.rec, a.extrinsics, a.imu)
    T_lidar_imu = np.linalg.inv(np.asarray(ext["T_imu_lidar"], float).reshape(4, 4))
    gt = ate.load(Path(a.gt))
    runs = []
    for k in range(a.runs):
        d = out / f"run{k}"
        d.mkdir(exist_ok=True)
        cmd = ["--out", str(d / "poses.txt"), "--out-opt", str(d / "poses_opt.txt"), "--info", str(d / "info.txt"),
               "--stamps", str(d / "stamps.txt")]
        if a.max_frames:
            cmd += ["--n", str(a.max_frames)]
        if a.config:
            cmd += ["--config", a.config]
        for s in a.set:
            cmd += ["--set", s]
        t0 = time.time()
        rc, txt = run_slam3d(a.slam3d, a.rec, cmd, topics)
        wall = time.time() - t0
        (d / "log.txt").write_text(txt)
        if rc or not (d / "poses.txt").exists():
            print("slam3d failed:", txt[-500:])
            return 1
        stamps = np.loadtxt(d / "stamps.txt", ndmin=1)
        res = {"wall_s": wall, "frames": len(stamps), "ms_per_frame": 1e3 * wall / len(stamps)}
        for name, pf in (("front", "poses.txt"), ("opt", "poses_opt.txt")):
            if not (d / pf).exists():
                continue
            poses_to_tum(d / pf, stamps + a.stamp_shift, T_lidar_imu, d / f"traj_{name}.tum")
            e = ate.evaluate(ate.load(d / f"traj_{name}.tum"), gt, None, a.max_dt, 0.0, interp=True)
            res[name] = {"ate_m": e["ate"]["rmse_m"], "rpe": e.get("rpe")}
        write_state(d, stamps + a.stamp_shift)
        runs.append(res)
        print(f"run{k}: {wall:.0f} s ({res['ms_per_frame']:.0f} ms/frame) front ATE {res['front']['ate_m']:.4g} m"
              + (f", + back end {res['opt']['ate_m']:.4g} m" if "opt" in res else ""), flush=True)
    (out / "result.json").write_text(json.dumps({"kind": "l3d", "config": a.config, "set": a.set, "runs": runs}, indent=1, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
