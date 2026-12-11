"""Generate a synthetic warehouse sequence with ground truth and stress conditions.

Outputs (in --out): ``gt.tum`` ground truth, ``odom.tum`` noisy wheel dead-reckoning,
``data.npz`` (imu, odom, 2-D lidar scans). This is a 2-D kinematic world (the
ir-sim warehouse layout): enough to drive Cartographer (2-D lidar+IMU+odom), NOT
enough for FAST-LIO2 / LIO-SAM / Swarm-LIO2, which need 3-D point clouds and
real IMU dynamics. See README for how the 3-D side is handled.

Stress conditions (--stress, comma separated):
  slip      wheel odometry scale error + random slip bursts
  dropout   lidar returns lost in time windows
  corridor  only the aisle walls are kept (longitudinal degeneracy): racks only,
            outer walls and dock removed from the lidar's view
  dynamic   moving discs crossing the aisles act as dynamic obstacles
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(
    0, str(Path(__file__).resolve().parents[1] / "26active_localization_poc")
)
from warehouse import WORLD_H, WORLD_W, rack_specs

LIDAR_N, LIDAR_FOV, LIDAR_RANGE, LIDAR_SIGMA = 360, 2 * np.pi, 20.0, 0.02


def segments(include_walls: bool = True) -> np.ndarray:
    segs = []
    for cx, cy, w, h in rack_specs():
        x0, x1, y0, y1 = cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2
        c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        segs += [(*c[i], *c[(i + 1) % 4]) for i in range(4)]
    if include_walls:
        c = [(0, 0), (WORLD_W, 0), (WORLD_W, WORLD_H), (0, WORLD_H)]
        segs += [(*c[i], *c[(i + 1) % 4]) for i in range(4)]
    return np.array(segs, float)


def raycast(pose, segs, angles, rng, sigma=LIDAR_SIGMA, max_r=LIDAR_RANGE):
    """Ranges for rays from ``pose`` (x,y,yaw) against segments; max_r+ = no hit."""
    ox, oy = pose[:2]
    th = pose[2] + angles
    dx, dy = np.cos(th)[:, None], np.sin(th)[:, None]
    x3, y3, x4, y4 = (segs[:, k][None] for k in range(4))
    ex, ey = x4 - x3, y4 - y3
    den = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        t = ((x3 - ox) * ey - (y3 - oy) * ex) / den
        u = ((x3 - ox) * dy - (y3 - oy) * dx) / den
    ok = (np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1)
    t = np.where(ok, t, np.inf).min(1)
    return np.where(t > max_r, np.inf, t + rng.normal(0, sigma, len(t)))


def route() -> np.ndarray:
    """Closed tour through the cross aisles and the long horizontal aisles."""
    return np.array(
        [
            [4, 2],
            [36, 2],
            [36, 6],
            [20, 6],
            [20, 10],
            [36, 10],
            [36, 14],
            [20, 14],
            [20, 18],
            [4, 18],
            [4, 10],
            [12, 10],
            [12, 2],
            [4, 2],
        ],
        float,
    )


def simulate(duration, dt, stress, seed, speed=1.0):
    rng = np.random.default_rng(seed)
    stress = set(filter(None, stress))
    wp = route()
    segs = segments(include_walls="corridor" not in stress)
    angles = np.linspace(-LIDAR_FOV / 2, LIDAR_FOV / 2, LIDAR_N, endpoint=False)
    n = int(duration / dt)
    pose = np.r_[wp[0], np.arctan2(*(wp[1] - wp[0])[::-1])]
    odom = pose.copy()
    k = 1
    gt, od, imu, scans, ts, odom_v = [], [], [], [], [], []
    drop = (
        [(duration * f, duration * f + 8.0) for f in (0.3, 0.6)]
        if "dropout" in stress
        else []
    )
    slip_scale = 1.04 if "slip" in stress else 1.0
    slip_until = -1.0
    for i in range(n):
        t = i * dt
        # pure pursuit toward waypoint k (differential drive kinematics)
        tgt = wp[k % len(wp)]
        if np.linalg.norm(tgt - pose[:2]) < 0.6:
            k += 1
            tgt = wp[k % len(wp)]
        err = np.arctan2(tgt[1] - pose[1], tgt[0] - pose[0]) - pose[2]
        err = np.arctan2(np.sin(err), np.cos(err))
        w = np.clip(2.0 * err, -1.5, 1.5)
        v = speed * max(0.2, np.cos(err))
        pose = pose + dt * np.array([v * np.cos(pose[2]), v * np.sin(pose[2]), w])
        # wheel odometry: noise + scale error + slip bursts (yaw drifts, not translation)
        if "slip" in stress and t > slip_until and rng.random() < 0.01 * dt * 10:
            slip_until = t + 1.5
        slipping = t < slip_until
        v_m = v * slip_scale * (1 + rng.normal(0, 0.01)) * (1.4 if slipping else 1.0)
        w_m = w + rng.normal(0, 0.01) + (rng.normal(0, 0.15) if slipping else 0.0)
        odom = odom + dt * np.array([v_m * np.cos(odom[2]), v_m * np.sin(odom[2]), w_m])
        gyro = w + rng.normal(0, 0.005) + 0.002
        acc = np.array([(v - (odom_v[-1] if odom_v else v)) / dt, v * w]) + rng.normal(
            0, 0.05, 2
        )
        odom_v.append(v)
        if any(a <= t < b for a, b in drop):
            r = np.full(LIDAR_N, np.inf)
        else:
            s = segs
            if "dynamic" in stress:
                th = 0.4 * t
                ang = np.linspace(0, 2 * np.pi, 9)
                for cx, cy in ((24 + 6 * np.cos(th), 6), (20, 10 + 4 * np.sin(th))):
                    s = np.vstack(
                        [
                            s,
                            np.c_[
                                cx + 0.4 * np.cos(ang[:-1]),
                                cy + 0.4 * np.sin(ang[:-1]),
                                cx + 0.4 * np.cos(ang[1:]),
                                cy + 0.4 * np.sin(ang[1:]),
                            ],
                        ]
                    )
            r = raycast(pose, s, angles, rng)
        ts.append(t)
        gt.append(pose.copy())
        od.append(odom.copy())
        imu.append([gyro, *acc])
        scans.append(r.astype(np.float32))
    return (
        np.array(ts),
        np.array(gt),
        np.array(od),
        np.array(imu),
        np.array(scans),
        angles,
    )


def write_tum(path, ts, poses):
    z = np.zeros(len(ts))
    q = np.c_[z, z, np.sin(poses[:, 2] / 2), np.cos(poses[:, 2] / 2)]
    np.savetxt(path, np.c_[ts, poses[:, :2], z, q], fmt="%.6f")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--out", required=True)
    ap.add_argument("--duration", type=float, default=300.0)
    ap.add_argument("--dt", type=float, default=0.1)
    ap.add_argument(
        "--stress", default="", help="comma list: slip,dropout,corridor,dynamic"
    )
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    ts, gt, od, imu, scans, ang = simulate(
        a.duration, a.dt, a.stress.split(","), a.seed
    )
    write_tum(out / "gt.tum", ts, gt)
    write_tum(out / "odom.tum", ts, od)
    np.savez_compressed(
        out / "data.npz", t=ts, gt=gt, odom=od, imu=imu, scans=scans, angles=ang
    )
    print(
        f"{out}: {len(ts)} frames, path {np.linalg.norm(np.diff(gt[:, :2], axis=0), axis=1).sum():.0f} m"
    )
