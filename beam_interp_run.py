"""Scan-level local matching first, per-beam poses by interpolation afterwards.

1. Match scan i against the online map as a rigid-with-known-motion scan: beam j is cast from
   p_i + (j/N) * Delta_i, where Delta_i is the odometry motion over the sweep (zero for a static
   scan, so no deskew there). Only the scan pose p_i is estimated (Gauss-Newton, weak prior).
2. When p_{i+1} is known, the pose at which each beam of scan i fired is interpolated between p_i and
   p_{i+1}; the beams are written into the map at those poses (smoothed, not filtered).
"""

import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates

sys.path.insert(0, str(Path(__file__).parent / "beam_ekf"))
sys.path.insert(0, str(Path(__file__).parent))
import beam_slam
from beam_ekf_test import vel
from evaluate import load_tum
from map_metrics import evaluate_map

RES = 0.03


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def run(
    sim,
    out_tum,
    key="odom_imu",
    chunk=5,
    boot=3,
    minhits=2,
    ratio=0.3,
    sig=0.05,
    iters=6,
    mode="interp",
    static_v=0.02,
    static_w=0.02,
):
    d = dict(np.load(Path(sim) / "data.npz"))
    segs = d["segs"]
    x0, y0 = segs[:, [0, 2]].min() - 4.0, segs[:, [1, 3]].min() - 4.0
    nx = int((segs[:, [0, 2]].max() + 4.0 - x0) / RES)
    ny = int((segs[:, [1, 3]].max() + 4.0 - y0) / RES)
    hits = np.zeros((ny, nx), np.float32)
    miss = np.zeros((ny, nx), np.float32)
    n = len(d["t"])
    dt = float(d["scan_period"])
    v, w = vel(d[key], dt)
    scans = d["scans"].astype(np.float32)
    ang = d["angles"]
    N = len(ang)
    frac = np.arange(N) / N
    est = np.zeros((n, 3))
    est[0] = d["gt"][0]
    dist = gx = gy = None
    t0 = time.perf_counter()
    nstatic = 0

    def delta(i, th):
        """Odometry motion over the sweep of scan i, in the world frame (heading th)."""
        thm = th + 0.5 * w[i] * dt
        return np.array([v[i] * dt * np.cos(thm), v[i] * dt * np.sin(thm), w[i] * dt])

    def insert(i, pose_a, pose_b):
        bp = np.zeros((1, N, 3))
        dlt = np.r_[pose_b[:2] - pose_a[:2], wrap(pose_b[2] - pose_a[2])]
        bp[0] = pose_a + frac[:, None] * dlt
        beam_slam.insert(scans, ang, bp, i, i + 1, hits, miss, x0, y0, RES)

    for i in range(1, n):
        p = est[i - 1] + delta(
            i - 1, est[i - 1][2]
        )  # odometry prediction of the scan start
        static = abs(v[i]) < static_v and abs(w[i]) < static_w
        nstatic += static
        if dist is not None:
            r = scans[i].astype(float)
            ok = np.isfinite(r) & (r > 0.15) & (r < 20)
            dl = np.zeros(3) if static else delta(i, p[2])
            p0 = p.copy()
            for _ in range(iters):
                ps = p + frac[ok][:, None] * dl
                th = ps[:, 2] + ang[ok]
                px = ps[:, 0] + r[ok] * np.cos(th)
                py = ps[:, 1] + r[ok] * np.sin(th)
                c = np.vstack([(py - y0) / RES - 0.5, (px - x0) / RES - 0.5])
                dd = map_coordinates(dist, c, order=1, mode="nearest")
                g1 = map_coordinates(gx, c, order=1, mode="nearest")
                g2 = map_coordinates(gy, c, order=1, mode="nearest")
                wt = 1.0 / np.maximum(1.0, np.abs(dd) / (2 * sig))
                wt[dd > 0.5] = 0.0
                J = np.c_[g1, g2, -(py - ps[:, 1]) * g1 + (px - ps[:, 0]) * g2]
                A = (J * wt[:, None]).T @ J + np.diag(
                    [1 / 0.1**2, 1 / 0.1**2, 1 / 0.05**2]
                ) * 1e-2
                b = (J * wt[:, None]).T @ dd + np.diag(
                    [1 / 0.1**2, 1 / 0.1**2, 1 / 0.05**2]
                ) * 1e-2 @ (p - p0)
                step = -np.linalg.solve(A, b)
                p = p + step
                if np.abs(step).max() < 1e-5:
                    break
        est[i] = p
        q = est[i - 1]
        if mode == "interp":  # end pose known now: interpolate the beams of the previous scan
            insert(i - 1, q, est[i])
        elif mode == "odom":  # beams spread with the odometry motion only
            insert(i - 1, q, q + delta(i - 1, q[2]))
        else:  # rigid: every beam at the scan pose
            insert(i - 1, q, q)
        if i % chunk == 0 and i >= boot:
            occ = (hits >= minhits) & (hits / (hits + miss + 1e-9) > ratio)
            if occ.sum() > 300:
                dist = distance_transform_edt(~occ) * RES
                gy, gx = np.gradient(dist, RES)
    el = time.perf_counter() - t0
    with open(out_tum, "w") as f:
        for t, p in zip(d["t"], est, strict=True):
            f.write(
                f"{t:.6f} {p[0]} {p[1]} 0 0 0 {np.sin(p[2] / 2)} {np.cos(p[2] / 2)}\n"
            )
    return est, el / n * 1e3, nstatic


if __name__ == "__main__":
    S = Path("/tmp/claude-0/s/840028564401/scratchpad/dx")
    for L in sys.argv[1:] or ["L1", "L2", "L3"]:
        sim = S / f"nz_{L}"
        out = S / f"bs_interp_{L}.tum"
        mode = "interp"
        est, ms, ns = run(sim, out, mode=mode)
        gt = load_tum(sim / "gt.tum")
        ate = np.sqrt(np.mean(np.sum((est[:, :2] - gt[:, 1:3]) ** 2, 1)))
        m = evaluate_map(sim, out, deskew=True, stride=5)
        print(
            L,
            f"interp ATE {ate * 100:.2f} cm | {ms:.1f} ms/scan | static {ns}",
            json.dumps(
                {
                    k: round(float(x), 3)
                    for k, x in m.items()
                    if k in ("thickness_med", "ghost_frac")
                }
            ),
            flush=True,
        )
