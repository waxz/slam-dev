"""KISS-ICP (pip `kiss-icp`) on a 2-D sequence: scans as 3-D points with z = 0, per-beam timestamps for its deskew.

    python3 run_kiss.py <seq_or_sim_dir> <out.tum> [--voxel 0.1] [--timing per_scan_ms.txt]

KISS-ICP is odometry only (no loop closure, no wheel odometry input; constant-velocity prediction). It starts at
the identity (zero start pose); no ground truth is read. Its deskew takes point times normalised to the interval
between scans, which is what beam_time / scan period gives.
"""

import argparse
import time
from pathlib import Path

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("seq")
    ap.add_argument("out")
    ap.add_argument(
        "--voxel",
        type=float,
        default=None,
        help="voxel size (m); default: KISS-ICP's max_range / 100",
    )
    ap.add_argument("--max-range", type=float, default=30.0)
    ap.add_argument("--timing", default=None)
    ap.add_argument(
        "--odom",
        default=None,
        help="odom key (e.g. odom_imu): use odometry as KISS-ICP's motion "
        "prediction (initial guess and deskew). Our adaptation, not a published KISS-ICP mode",
    )
    a = ap.parse_args()
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP

    d = np.load(Path(a.seq) / "data.npz")
    t, ang, R = d["t"], d["angles"], d["scans"]
    n_b = R.shape[1]
    period = float(d["scan_period"])
    bt = d["beam_time"] if "beam_time" in d.files else np.arange(n_b) / n_b * period
    cfg = KISSConfig()
    cfg.data.max_range = a.max_range
    cfg.data.min_range = 0.15
    cfg.data.deskew = True
    cfg.mapping.voxel_size = a.voxel if a.voxel else a.max_range / 100.0
    kiss = KissICP(cfg)
    poses, ms = [], []
    odom = None
    if a.odom:
        od = d[a.odom]
        c0_, s0_ = (
            np.cos(od[0, 2]),
            np.sin(od[0, 2]),
        )  # relative to the first reading (zero start)
        dxy = (od[:, :2] - od[0, :2]) @ np.array([[c0_, -s0_], [s0_, c0_]])
        odom = np.c_[dxy, od[:, 2] - od[0, 2]]

    def se3(x, y, th):
        T = np.eye(4)
        T[0, 0], T[0, 1], T[1, 0], T[1, 1] = (
            np.cos(th),
            -np.sin(th),
            np.sin(th),
            np.cos(th),
        )
        T[0, 3], T[1, 3] = x, y
        return T

    for i in range(len(t)):
        if odom is not None and i > 0:
            # KISS-ICP predicts the pose at stamp i as last_pose @ last_delta: the motion from i-1 to i
            kiss.last_delta = np.linalg.inv(se3(*odom[i - 1])) @ se3(*odom[i])
        r = R[i].astype(np.float64)
        ok = np.isfinite(r) & (r > 0.15) & (r < a.max_range)
        pts = np.c_[
            r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok]), np.zeros(ok.sum())
        ]
        dt = (t[i + 1] - t[i]) if i + 1 < len(t) else period
        ts = np.clip(bt[ok] / max(dt, 1e-6), 0.0, 1.0)
        c0 = time.perf_counter()
        kiss.register_frame(pts, ts)
        ms.append((time.perf_counter() - c0) * 1e3)
        poses.append(kiss.last_pose.copy())
    with open(a.out, "w") as f:
        for ti, T in zip(t, poses, strict=True):
            yaw = np.arctan2(T[1, 0], T[0, 0])
            f.write(
                f"{ti:.6f} {T[0, 3]:.9f} {T[1, 3]:.9f} 0 0 0 {np.sin(yaw / 2):.12f} {np.cos(yaw / 2):.12f}\n"
            )
    if a.timing:
        np.savetxt(a.timing, np.array(ms), fmt="%.4f")
    ms = np.array(ms)
    print(
        f'{{"ms_per_scan": {ms.mean():.3f}, "p50": {np.percentile(ms, 50):.3f}, "p95": {np.percentile(ms, 95):.3f}, '
        f'"max": {ms.max():.3f}}}'
    )


if __name__ == "__main__":
    main()
