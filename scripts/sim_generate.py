"""Generate a synthetic warehouse sequence with ground truth and stress conditions.

Outputs (in --out): ``gt.tum`` ground truth, ``odom.tum`` wheel dead-reckoning (``odom.tum``) and IMU+encoder odometry (``odom_imu.tum``),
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
import os
import sys
from pathlib import Path

import numpy as np

# the simulator's sensor and odometry models come from ir-sim (IRSIM_ROOT: its checkout; default: next to this repo)
IRSIM_ROOT = Path(os.environ.get("IRSIM_ROOT", Path(__file__).resolve().parents[2] / "ir-sim"))
sys.path.insert(0, str(IRSIM_ROOT / "usage" / "26active_localization_poc"))
sys.path.insert(0, str(IRSIM_ROOT / "irsim_devices" / "src"))
from irsim_devices.estimation import (
    DiffEncoderOdometry,
    ImuEncoderOdometry,
)
from warehouse import WORLD_H, WORLD_W, rack_specs

TRACK, REST_S = (
    0.5,
    float(os.environ.get("SIM_REST", 3.0)),
)  # wheel track (m); initial rest for gyro-bias calibration
GYRO_BIAS = 0.01  # rad/s, constant bias on the simulated gyro
# 1440 beams = 0.25 deg, like the Cartographer demo lidar (1079 beams, 0.25 deg)
LIDAR_N, LIDAR_FOV, LIDAR_RANGE, LIDAR_SIGMA = 1440, 2 * np.pi, 20.0, 0.02
# diagnostics: override lidar resolution / noise (e.g. SIM_LIDAR_N=1440 SIM_LIDAR_SIGMA=0)
ACC_V = float(os.environ.get("SIM_ACC_V", 0.0))  # m/s^2, 0 = unlimited
ACC_W = float(os.environ.get("SIM_ACC_W", 1.5))  # rad/s^2
LIDAR_RANGE = float(os.environ.get("SIM_LIDAR_RANGE", LIDAR_RANGE))
OUTLIER = float(os.environ.get("SIM_OUTLIER", 0.0))  # fraction of random-range beams
DROPOUT = float(os.environ.get("SIM_DROPOUT", 0.0))  # fraction of lost beams
LIDAR_N = int(os.environ.get("SIM_LIDAR_N", LIDAR_N))
LIDAR_SIGMA = float(os.environ.get("SIM_LIDAR_SIGMA", LIDAR_SIGMA))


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
    """Ranges for rays against segments; ``max_r``+ means no hit.

    ``pose`` is one (x, y, yaw) for an instantaneous scan, or an (N, 3) array with
    one pose per beam (a scan swept while the robot moves, i.e. motion skew).
    """
    p = np.atleast_2d(np.asarray(pose, float))
    ox, oy = p[:, 0:1], p[:, 1:2]
    th = p[:, 2] + angles
    dx, dy = np.cos(th)[:, None], np.sin(th)[:, None]
    x3, y3, x4, y4 = (segs[:, k][None] for k in range(4))
    ex, ey = x4 - x3, y4 - y3
    den = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        t = ((x3 - ox) * ey - (y3 - oy) * ex) / den
        u = ((x3 - ox) * dy - (y3 - oy) * dx) / den
    ok = (np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1)
    t = np.where(ok, t, np.inf).min(1)
    r = np.where(t > max_r, np.inf, t + rng.normal(0, sigma, len(t)))
    n = len(r)
    if OUTLIER > 0:  # spurious returns at a random range (dust, glass, crosstalk)
        bad = rng.random(n) < OUTLIER
        r = np.where(bad, rng.uniform(0.3, max_r, n), r)
    if DROPOUT > 0:  # beams that return nothing
        r = np.where(rng.random(n) < DROPOUT, np.inf, r)
    return r


def scene_segments(segs, stress, t):
    """Static segments plus the moving discs of the 'dynamic' stress at time t."""
    if "dynamic" not in stress:
        return segs
    th = 0.4 * t
    ang = np.linspace(0, 2 * np.pi, 9)
    extra = [
        np.c_[
            cx + 0.4 * np.cos(ang[:-1]),
            cy + 0.4 * np.sin(ang[:-1]),
            cx + 0.4 * np.cos(ang[1:]),
            cy + 0.4 * np.sin(ang[1:]),
        ]
        for cx, cy in ((24 + 6 * np.cos(th), 6), (20, 10 + 4 * np.sin(th)))
    ]
    return np.vstack([segs, *extra])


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


def coverage_route() -> np.ndarray:
    """Serpentine through all five horizontal aisles, back down the east strip."""
    return np.array(
        [
            [4, 2],
            [36, 2],
            [36, 6],
            [4, 6],
            [4, 10],
            [36, 10],
            [36, 14],
            [4, 14],
            [4, 18],
            [38, 18],
            [38, 2],
        ],
        float,
    )


def simulate(duration, dt, stress, seed, speed=1.0, world="warehouse", skew=False):
    rng = np.random.default_rng(seed)
    stress = set(filter(None, stress))
    if world == "rooms":
        import rooms_world

        wp = rooms_world.route()
        segs = rooms_world.segments()
    elif world == "warehouse_full":
        wp = coverage_route()
        segs = segments()
    else:
        wp = route()
        segs = segments(include_walls="corridor" not in stress)
    angles = np.linspace(-LIDAR_FOV / 2, LIDAR_FOV / 2, LIDAR_N, endpoint=False)
    n = int(duration / dt)
    pose = np.r_[wp[0], np.arctan2(*(wp[1] - wp[0])[::-1])]
    wheel_odo = DiffEncoderOdometry(TRACK, pose)
    fused_odo = ImuEncoderOdometry(TRACK, pose=pose)
    k = 1
    gt, od, od2, imu, scans, ts, odom_v = [], [], [], [], [], [], []
    drop = (
        [(duration * f, duration * f + 8.0) for f in (0.3, 0.6)]
        if "dropout" in stress
        else []
    )
    slip_until = -1.0
    prev_v = prev_w = 0.0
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
        if t < REST_S:
            v = w = 0.0
        if ACC_V > 0:  # realistic actuators: slew-limit speed and yaw rate
            v = prev_v + np.clip(v - prev_v, -ACC_V * dt, ACC_V * dt)
            w = prev_w + np.clip(w - prev_w, -ACC_W * dt, ACC_W * dt)
        prev_v, prev_w = v, w
        pose = pose + dt * np.array([v * np.cos(pose[2]), v * np.sin(pose[2]), w])
        # wheel encoders: per-wheel travel with calibration error, noise and, under
        # the 'slip' stress, bursts where the left wheel slips (travels too far)
        if "slip" in stress and t > slip_until and rng.random() < 0.1 * dt:
            slip_until = t + 1.5
        slipping = t < slip_until
        d_l = (v - w * TRACK / 2) * dt * 1.01 + rng.normal(0, 2e-4) * (v != 0)
        d_r = (v + w * TRACK / 2) * dt * 0.995 + rng.normal(0, 2e-4) * (v != 0)
        if slipping:
            d_l *= 1.4
        gyro = w + GYRO_BIAS + rng.normal(0, 0.005)
        odom = wheel_odo.update(dt, d_l, d_r)
        odom2 = fused_odo.update(dt, d_l, d_r, gyro_z=gyro)
        acc = np.array([(v - (odom_v[-1] if odom_v else v)) / dt, v * w]) + rng.normal(
            0, 0.05, 2
        )
        odom_v.append(v)
        if skew:
            r = None  # cast after the loop, once the next pose is known
        elif any(a <= t < b for a, b in drop):
            r = np.full(LIDAR_N, np.inf)
        else:
            r = raycast(pose, scene_segments(segs, stress, t), angles, rng)
        ts.append(t)
        gt.append(pose.copy())
        od.append(odom.copy())
        od2.append(odom2.copy())
        imu.append([gyro, *acc])
        scans.append(None if r is None else r.astype(np.float32))
    if skew:
        # Beam j of scan i is measured at t_i + (j / N) * dt, i.e. the sweep spans one
        # scan period; the pose is interpolated between consecutive true poses.
        g = np.array(gt)
        frac = (np.arange(LIDAR_N) / LIDAR_N)[:, None]
        for i in range(n):
            nxt = g[i + 1] if i + 1 < n else g[i] + (g[i] - g[max(i - 1, 0)])
            if any(a <= ts[i] < b for a, b in drop):
                r = np.full(LIDAR_N, np.inf)
            else:
                r = raycast(
                    g[i] + frac * (nxt - g[i]),
                    scene_segments(segs, stress, ts[i]),
                    angles,
                    rng,
                )
            scans[i] = r.astype(np.float32)
    return (
        np.array(ts),
        np.array(gt),
        np.array(od),
        np.array(imu),
        np.array(scans),
        angles,
        np.array(od2),
    )


def rooms_segs(world, corridor=False):
    if world == "warehouse_full":
        return segments()
    if world == "rooms":
        import rooms_world

        return rooms_world.segments()
    return segments(include_walls=not corridor)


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
    ap.add_argument("--dt", type=float, default=0.05, help="scan period (s)")
    ap.add_argument(
        "--stress", default="", help="comma list: slip,dropout,corridor,dynamic"
    )
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument(
        "--skew",
        action="store_true",
        help="motion skew: each beam is cast from the pose at its own sweep time",
    )
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument(
        "--world", default="warehouse", choices=["warehouse", "warehouse_full", "rooms"]
    )
    ap.add_argument(
        "--profile",
        default="default",
        choices=["default", "stata"],
        help="stata: sensor, motion, odometry and IMU fitted to the MIT Stata Center data (sim_stata.py)",
    )
    ap.add_argument(
        "--clutter", type=int, default=0, help="pieces of furniture added off the route"
    )
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    if a.profile == "stata":
        import sim_stata

        if a.world == "rooms":
            import rooms_world

            wp, segs, wh = rooms_world.route(), rooms_world.segments(), (rooms_world.W, rooms_world.H)
        else:
            wp = coverage_route() if a.world == "warehouse_full" else route()
            segs = segments(include_walls="corridor" not in a.stress)
            wh = (WORLD_W, WORLD_H)
        rng_c = np.random.default_rng(a.seed + 7919)
        if a.clutter:
            segs = sim_stata.add_clutter(segs, wp, a.clutter, rng_c, wh)
        r = sim_stata.simulate(a.duration, a.dt, a.seed, wp, segs)
        write_tum(out / "gt.tum", r["t"], r["gt"])
        write_tum(out / "odom.tum", r["t"], r["odom"])
        write_tum(out / "odom_imu.tum", r["t"], r["odom_imu"])
        np.savez_compressed(
            out / "data.npz", **r, skew=True, scan_period=a.dt, segs=segs, profile="stata"
        )
        print(
            f"{out}: {len(r['t'])} scans (stata profile), path "
            f"{np.linalg.norm(np.diff(r['gt'][:, :2], axis=0), axis=1).sum():.0f} m, "
            f"{a.clutter} clutter pieces"
        )
        raise SystemExit(0)
    ts, gt, od, imu, scans, ang, od2 = simulate(
        a.duration,
        a.dt,
        a.stress.split(","),
        a.seed,
        speed=a.speed,
        world=a.world,
        skew=a.skew,
    )
    write_tum(out / "gt.tum", ts, gt)
    write_tum(out / "odom.tum", ts, od)
    write_tum(out / "odom_imu.tum", ts, od2)
    np.savez_compressed(
        out / "data.npz",
        t=ts,
        gt=gt,
        odom=od,
        odom_imu=od2,
        imu=imu,
        scans=scans,
        angles=ang,
        skew=a.skew,
        scan_period=a.dt,
        segs=rooms_segs(a.world, "corridor" in a.stress),
    )
    print(
        f"{out}: {len(ts)} frames, path {np.linalg.norm(np.diff(gt[:, :2], axis=0), axis=1).sum():.0f} m"
    )
