# ruff: noqa: F841, B023
"""Feasibility: treat every lidar beam as an observation event (asynchronous EKF)
versus scan-batch matching, localising against a known map under motion skew and noise.

Isolates the front-end question: does updating the pose at each beam's own timestamp help,
and what does it cost? State [x y th vx vy w], constant-velocity model, no IMU / odometry.
"""

import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates

S = Path("/tmp/claude-0/s/840028564401/scratchpad/dx")
RES = 0.02


def field(segs, pad=3.0):
    x0, y0 = segs[:, [0, 2]].min() - pad, segs[:, [1, 3]].min() - pad
    x1, y1 = segs[:, [0, 2]].max() + pad, segs[:, [1, 3]].max() + pad
    nx, ny = int((x1 - x0) / RES) + 1, int((y1 - y0) / RES) + 1
    occ = np.ones((ny, nx), bool)
    for a, b, c, d in segs:
        n = max(2, int(np.hypot(c - a, d - b) / (RES / 2)))
        ix = ((a + (c - a) * np.linspace(0, 1, n) - x0) / RES).round().astype(int)
        iy = ((b + (d - b) * np.linspace(0, 1, n) - y0) / RES).round().astype(int)
        occ[iy, ix] = False
    dist = distance_transform_edt(occ) * RES
    gy, gx = np.gradient(dist, RES)
    return dist, gx, gy, x0, y0


class Field:
    def __init__(self, segs):
        self.d, self.gx, self.gy, self.x0, self.y0 = field(segs)

    def q(self, p, grad=True):
        u = (p[:, 0] - self.x0) / RES
        v = (p[:, 1] - self.y0) / RES
        c = np.vstack([v, u])
        d = map_coordinates(self.d, c, order=1, mode="nearest")
        if not grad:
            return d
        return (
            d,
            map_coordinates(self.gx, c, order=1, mode="nearest"),
            map_coordinates(self.gy, c, order=1, mode="nearest"),
        )


def endpoints(r, ang, pose):
    th = pose[..., 2] + ang
    return np.stack([pose[..., 0] + r * np.cos(th), pose[..., 1] + r * np.sin(th)], -1)


def batch(F, d, n, deskew, sig=0.05):
    t, scans, ang, gt = d["t"], d["scans"].astype(float), d["angles"], d["gt"]
    dt = float(d["scan_period"])
    N = len(ang)
    frac = (np.arange(N) / N)[:, None]
    est = [gt[0].copy()]
    vel = gt[1] - gt[0]
    out_t = []
    for i in range(1, n):
        r = scans[i]
        ok = np.isfinite(r) & (r > 0.15) & (r < 20)
        pose = est[-1] + vel
        for _ in range(8):
            ps = pose + (frac * vel if deskew else 0.0)
            ps = np.broadcast_to(ps, (N, 3)) if not deskew else ps
            p = endpoints(r, ang, ps)[ok]
            dd, gx, gy = F.q(p)
            w = 1.0 / np.maximum(1.0, np.abs(dd) / (2 * sig))  # Huber-ish
            pw = p - ps[ok][:, :2]
            J = np.c_[gx, gy, -pw[:, 1] * gx + pw[:, 0] * gy]
            A = (J * w[:, None]).T @ J + 1e-6 * np.eye(3)
            step = -np.linalg.solve(A, (J * w[:, None]).T @ dd)
            pose = pose + step
            if np.abs(step).max() < 1e-5:
                break
        vel = 0.8 * vel + 0.2 * (pose - est[-1])
        est.append(pose)
    return np.array(est)


def ekf(F, d, n, sig=0.05, qa=3.0, qw=3.0, gate=9.0):
    t, scans, ang, gt = d["t"], d["scans"].astype(float), d["angles"], d["gt"]
    dt = float(d["scan_period"])
    N = len(ang)
    db = dt / N
    x = np.r_[gt[0], (gt[1] - gt[0]) / dt]
    P = np.diag([1e-4, 1e-4, 1e-5, 1e-2, 1e-2, 1e-2])
    Fm = np.eye(6)
    Fm[0, 3] = Fm[1, 4] = Fm[2, 5] = db
    Q = np.diag([0, 0, 0, qa * db, qa * db, qw * db]) + np.diag(
        [qa * db**3 / 3] * 2 + [qw * db**3 / 3] + [0, 0, 0]
    )
    R = sig**2
    est = [x[:3].copy()]
    cs = np.cos(ang)
    sn = np.sin(ang)
    for i in range(1, n):
        r = scans[i]
        pose_start = None
        for j in range(N):
            x = Fm @ x
            P = Fm @ P @ Fm.T + Q
            if j == 0:
                pose_start = x[:3].copy()
            rj = r[j]
            if not (np.isfinite(rj) and 0.15 < rj < 20):
                continue
            th = x[2] + ang[j]
            px = x[0] + rj * np.cos(th)
            py = x[1] + rj * np.sin(th)
            u = (px - F.x0) / RES
            v = (py - F.y0) / RES
            iu, iv = int(u), int(v)
            if iu < 1 or iv < 1 or iv >= F.d.shape[0] - 2 or iu >= F.d.shape[1] - 2:
                continue
            fu, fv = u - iu, v - iv

            def bil(a):
                return (
                    a[iv, iu] * (1 - fu) * (1 - fv)
                    + a[iv, iu + 1] * fu * (1 - fv)
                    + a[iv + 1, iu] * (1 - fu) * fv
                    + a[iv + 1, iu + 1] * fu * fv
                )

            y = bil(F.d)
            gx, gy = bil(F.gx), bil(F.gy)
            H = np.zeros(6)
            H[0], H[1] = gx, gy
            H[2] = -(py - x[1]) * gx + (px - x[0]) * gy
            PH = P @ H
            Sv = H @ PH + R
            if y * y / Sv > gate:  # per-beam outlier gate
                continue
            K = PH / Sv
            x = x + K * (-y)
            P = P - np.outer(K, PH)
        est.append(pose_start)
    return np.array(est)


def case(args):
    lvl, which, n = args
    d = dict(np.load(S / f"nz_{lvl}/data.npz"))
    F = Field(d["segs"])
    t0 = time.perf_counter()
    if which == "ekf":
        e = ekf(F, d, n)
    else:
        e = batch(F, d, n, deskew=(which == "batch_deskew"))
    el = time.perf_counter() - t0
    g = d["gt"][:n]
    err = np.hypot(*(e[:, :2] - g[:, :2]).T)
    return lvl, which, np.sqrt(np.mean(err**2)), err.max(), el / n * 1e3


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 600
    jobs = [
        (L, w, n)
        for L in ("L0", "L1", "L2", "L3")
        for w in ("batch", "batch_deskew", "ekf")
    ]
    with Pool(4) as p:
        for lvl, w, rm, mx, ms in p.imap(case, jobs):
            print(
                f"{lvl} {w:13s} RMSE {rm * 100:6.2f} cm  max {mx * 100:6.1f} cm  {ms:6.1f} ms/scan",
                flush=True,
            )
