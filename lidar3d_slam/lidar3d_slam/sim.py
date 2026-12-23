"""A small 3-D lidar simulator (numpy only): box world, spinning multi-ring lidar, wheel odometry, gravity.

Used to feed and test the SLAM framework without extra dependencies. Each beam is cast from the robot pose at
the beam's own time, so the sweeps are motion-distorted exactly as a real spinning lidar's are.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import se3
from .types import Frame


@dataclass
class SimConfig:
    rings: int = 16
    fov_deg: float = 30.0  # total vertical field of view (VLP-16: 30)
    azimuth: int = 360
    rate: float = 10.0
    max_range: float = 30.0
    range_sigma: float = 0.02
    dropout: float = 0.02
    speed: float = 1.5
    laps: float = 1.0
    still: float = 1.0  # seconds at rest at the start
    lidar_height: float = 1.0
    rp_amp_deg: tuple = (1.0, 0.7)  # roll / pitch wobble of the platform
    odom_scale: float = 1.02  # wheel translation scale error
    odom_yaw_bias: float = 0.004  # rad/s gyro bias on the odometry yaw rate
    odom_trans_sigma: float = 0.003
    odom_rot_sigma: float = 0.0008
    gravity_sigma: float = 0.002  # rad
    seed: int = 0


def make_world():
    """Ring corridor around a central block (outer 40 x 30 m, corridor 6 m) with pillars and crates."""
    boxes = []

    def box(x0, y0, z0, x1, y1, z1):
        boxes.append([x0, y0, z0, x1, y1, z1])

    H = 3.0
    box(-0.3, -0.3, 0, 40.3, 0, H)  # outer walls
    box(-0.3, 30, 0, 40.3, 30.3, H)
    box(-0.3, 0, 0, 0, 30, H)
    box(40, 0, 0, 40.3, 30, H)
    box(6, 6, 0, 34, 24, H)  # central block
    rng = np.random.default_rng(7)
    for x in (11.5, 17.0, 22.5, 29.0):  # pillars on the south / north sides
        box(x, 0.0, 0, x + 0.4, 0.4, H)
        box(x + 1.7, 29.6, 0, x + 2.1, 30.0, H)
    for y in (10.0, 15.5, 20.5):  # pillars on the west / east sides
        box(0, y, 0, 0.4, y + 0.4, H)
        box(39.6, y + 1.2, 0, 40.0, y + 1.6, H)
    for _ in range(14):  # crates against the central block and the outer walls
        side = rng.integers(0, 4)
        w, d, h = rng.uniform(0.4, 1.0), rng.uniform(0.4, 1.0), rng.uniform(0.3, 1.6)
        if side == 0:
            x, y = rng.uniform(7, 33), 6 - d
        elif side == 1:
            x, y = rng.uniform(7, 33), 24
        elif side == 2:
            x, y = 6 - w, rng.uniform(7, 23)
        else:
            x, y = 34, rng.uniform(7, 23)
        box(x, y, 0, x + w, y + d, h)
    return np.array(boxes)


def _rounded_rect(x0, y0, x1, y1, r, step=0.05):
    pts = []

    def line(a, b):
        n = max(int(np.linalg.norm(np.subtract(b, a)) / step), 1)
        return [np.add(a, (np.subtract(b, a)) * k / n) for k in range(n)]

    def arc(c, a0, a1):
        n = max(int(abs(a1 - a0) * r / step), 1)
        return [
            (c[0] + r * np.cos(a), c[1] + r * np.sin(a))
            for a in np.linspace(a0, a1, n, endpoint=False)
        ]

    pts += line((x0 + r, y0), (x1 - r, y0))
    pts += arc((x1 - r, y0 + r), -np.pi / 2, 0)
    pts += line((x1, y0 + r), (x1, y1 - r))
    pts += arc((x1 - r, y1 - r), 0, np.pi / 2)
    pts += line((x1 - r, y1), (x0 + r, y1))
    pts += arc((x0 + r, y1 - r), np.pi / 2, np.pi)
    pts += line((x0, y1 - r), (x0, y0 + r))
    pts += arc((x0 + r, y0 + r), np.pi, 1.5 * np.pi)
    return np.array(pts)


class Trajectory:
    """Ground-truth platform pose as a function of time: rounded rectangle through the corridor."""

    def __init__(self, cfg: SimConfig):
        self.cfg = cfg
        base = _rounded_rect(3, 3, 37, 27, 2.0)
        self.path = np.vstack([base] * int(np.ceil(cfg.laps)) + [base[:1]])
        seg = np.linalg.norm(np.diff(self.path, axis=0), axis=1)
        self.s = np.concatenate([[0], np.cumsum(seg)])
        self.length = self.s[-1] * cfg.laps / np.ceil(cfg.laps)
        self.duration = cfg.still + self.length / cfg.speed
        a = cfg.rp_amp_deg
        self.rp = (np.deg2rad(a[0]), np.deg2rad(a[1]))

    def pose(self, t):
        t = np.atleast_1d(np.asarray(t, float))
        c = self.cfg
        s = np.clip(c.speed * (t - c.still), 0, self.length)
        x = np.interp(s, self.s, self.path[:, 0])
        y = np.interp(s, self.s, self.path[:, 1])
        ds = 0.3
        xa, ya = (
            np.interp(s + ds, self.s, self.path[:, 0]),
            np.interp(s + ds, self.s, self.path[:, 1]),
        )
        xb, yb = (
            np.interp(s - ds, self.s, self.path[:, 0]),
            np.interp(s - ds, self.s, self.path[:, 1]),
        )
        yaw = np.unwrap(np.arctan2(ya - yb, xa - xb))
        moving = (t > c.still).astype(float)
        roll = self.rp[0] * np.sin(0.9 * s) * moving
        pitch = self.rp[1] * np.sin(0.55 * s + 1.0) * moving
        out = np.zeros((len(t), 4, 4))
        for k in range(len(t)):
            out[k] = se3.make(se3.rpy(roll[k], pitch[k], yaw[k]), [x[k], y[k], 0.0])
        return out


def raycast(boxes, origins, dirs, max_range):
    """Nearest hit distance of each ray against the boxes plus floor (z=0) and ceiling (z=3); inf if none."""
    lo, hi = boxes[:, :3], boxes[:, 3:]
    d = np.where(np.abs(dirs) < 1e-12, 1e-12, dirs)
    t1 = (lo[None] - origins[:, None]) / d[:, None]
    t2 = (hi[None] - origins[:, None]) / d[:, None]
    tmin = np.minimum(t1, t2).max(axis=2)
    tmax = np.maximum(t1, t2).min(axis=2)
    hit = (tmax >= np.maximum(tmin, 0)) & (tmax > 0)
    tt = np.where(hit, np.where(tmin > 0, tmin, tmax), np.inf).min(axis=1)
    for zp in (0.0, 3.0):  # floor and ceiling
        with np.errstate(divide="ignore", invalid="ignore"):
            tz = (zp - origins[:, 2]) / d[:, 2]
        tt = np.where((tz > 0) & (tz < tt), tz, tt)
    return np.where(tt <= max_range, tt, np.inf)


class Simulator:
    def __init__(self, cfg: SimConfig | None = None, boxes=None):
        self.cfg = cfg or SimConfig()
        self.boxes = make_world() if boxes is None else boxes
        self.traj = Trajectory(self.cfg)
        c = self.cfg
        el = np.deg2rad(np.linspace(-c.fov_deg / 2, c.fov_deg / 2, c.rings))
        az = np.linspace(0, 2 * np.pi, c.azimuth, endpoint=False)
        E, A = np.meshgrid(
            el, az, indexing="ij"
        )  # rings x azimuth, azimuth in firing order
        self.dirs = np.stack(
            [np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], axis=-1
        ).reshape(-1, 3)
        self.frac = np.tile(az / (2 * np.pi), c.rings)
        self.ext = se3.make(
            np.eye(3), [0, 0, c.lidar_height]
        )  # lidar in the base frame

    def n_frames(self):
        return int((self.traj.duration - 1.0 / self.cfg.rate) * self.cfg.rate)

    def gt_pose(self, i):
        """Lidar pose in the world at the start of sweep ``i``."""
        return self.traj.pose(i / self.cfg.rate)[0] @ self.ext

    def run(self, n=None, progress=False):
        """Return (frames, gt_poses) with gt = lidar pose at each sweep start."""
        c = self.cfg
        rng = np.random.default_rng(c.seed)
        n = self.n_frames() if n is None else min(n, self.n_frames())
        dt = 1.0 / c.rate
        gt = [self.gt_pose(i) for i in range(n + 1)]
        frames = []
        for i in range(n):
            t = i * dt + self.frac * dt
            P = self.traj.pose(t) @ self.ext  # (M,4,4) lidar pose at each beam time
            origins = P[:, :3, 3]
            dirs = np.einsum("mij,mj->mi", P[:, :3, :3], self.dirs)
            r = raycast(self.boxes, origins, dirs, c.max_range)
            ok = np.isfinite(r) & (rng.random(len(r)) > c.dropout) & (r > 0.3)
            r = r[ok] + rng.normal(0, c.range_sigma, ok.sum())
            pts = (
                self.dirs[ok] * r[:, None]
            )  # in the lidar frame at the beam's own time
            D = se3.inv(gt[i]) @ gt[i + 1]
            xi = se3.log(D)
            # odometry: translation scale error, yaw-rate bias (accumulates) and noise
            xi_n = xi.copy()
            xi_n[3:] = xi[3:] * c.odom_scale + rng.normal(0, c.odom_trans_sigma, 3) * (
                np.linalg.norm(xi[3:]) > 1e-6
            )
            xi_n[:3] = (
                xi[:3]
                + rng.normal(0, c.odom_rot_sigma, 3)
                + np.array([0, 0, c.odom_yaw_bias * dt])
            )
            R = gt[i][:3, :3]
            roll, pitch, _ = se3.to_rpy(R)
            frames.append(
                Frame(
                    index=i,
                    stamp=i * dt,
                    points=pts.astype(np.float64),
                    frac=self.frac[ok].copy(),
                    odom=se3.exp(xi_n),
                    gravity=np.array([roll, pitch]) + rng.normal(0, c.gravity_sigma, 2),
                )
            )
            if progress and i % 50 == 0:
                print(f"  sim sweep {i}/{n}")
        return frames, np.array(gt[:n])
