"""Chapter 13: a small 3-D lidar-inertial odometry on real data (Newer College 2021, Ouster OS0-128 with its IMU).
Gyro deskew -> constant-velocity prediction -> point-to-plane matching against a voxel map.

    python ch13_lio3d.py REC.lid [--gt GT.csv] [--sweeps N] [--no-gyro] [--no-deskew]

REC.lid is slam-dev's recording format (lio/tools/lid.py convert BAG OUT). Not real time: it is written to be read."""
import argparse
import json
import struct
import time

import numpy as np
from scipy.spatial import cKDTree

from ch07_icp import voxel, weakest
from lie import Exp, Exp6, Log, apply, inv, pose, umeyama

POINT = np.dtype([("xyz", "<f4", 3), ("t", "<f4"), ("i", "<u2"), ("ring", "<u2")])


def recording(path):
    """Yields ("imu", t, gyro, acc) and ("lidar", t0, points, point times) in time order. Header: magic, version, metadata."""
    b = np.memmap(path, np.uint8, "r")
    n = struct.unpack_from("<I", b, 8)[0]
    end, off = struct.unpack_from("<Q", b, len(b) - 12)[0], (12 + n + 7) // 8 * 8
    yield "meta", json.loads(bytes(b[12:12 + n])), None, None
    while off + 16 <= end:
        kind, _, _, size, _ = struct.unpack_from("<BBHId", b, off)
        p = off + 16
        if kind == 2:
            v = struct.unpack_from("<7d", b, p)
            yield "imu", v[0], np.array(v[1:4]), np.array(v[4:7])
        elif kind == 1:
            m, t0 = struct.unpack_from("<I", b, p + 8)[0], struct.unpack_from("<d", b, p + 16)[0]
            q = np.frombuffer(b, POINT, m, p + 32)
            yield "lidar", t0, q["xyz"].astype(float), q["t"].astype(float)
        off = p + (size + 7) // 8 * 8


class VoxelMap:
    """All points, at least one cell apart. Array based: insertion and cropping are vectorised."""

    def __init__(self, cell=0.15):
        self.cell, self.P = cell, np.zeros((0, 3))

    def insert(self, P):
        if len(self.P):  # keep a point only if the map has none within one cell
            near = self.P[np.abs(self.P - P.mean(0)).max(1) < np.abs(P - P.mean(0)).max() + 1]
            if len(near):
                P = P[~np.isfinite(cKDTree(near).query(P, distance_upper_bound=self.cell, workers=8)[0])]
        c = np.floor(P / self.cell).astype(np.int64) + (1 << 20)
        _, i = np.unique(c[:, 0] << 42 | c[:, 1] << 21 | c[:, 2], return_index=True)
        self.P = np.r_[self.P, P[i]]

    def around(self, x, r):
        P = self.P[((self.P - x) ** 2).sum(1) < r * r]
        return cKDTree(P, balanced_tree=False, compact_nodes=False), P


def planes(tree, M, q, k=8, gate=1.0):
    """Normal and centre of the k nearest map points of each query; only flat patches."""
    d, i = tree.query(q, k=k, distance_upper_bound=gate, workers=8)
    ok = np.isfinite(d[:, -1])
    A = M[i[ok]]
    c = A.mean(1)
    l, V = np.linalg.eigh(np.einsum("nki,nkj->nij", A - c[:, None], A - c[:, None]) / k)
    flat = l[:, 0] < 0.1 * l[:, 1]  # stricter (0.01) keeps the ground and rejects every wall: range noise is 1-2 cm
    ok[ok] = flat
    return ok, V[flat, :, 0], c[flat]


def register(T0, P, vmap, iters=(1.0, .7, .5, .3, .3, .3), kernel=0.1):
    T, (tree, M) = T0, vmap.around(T0[:3, 3], 50)
    H = np.eye(6)
    for g in iters:
        ok, n, c = planes(tree, M, apply(T, P), gate=g)
        if ok.sum() < 30:
            return T0, H, 0.0
        s = P[ok]
        r = ((apply(T, s) - c) * n).sum(1)
        nb = n @ T[:3, :3]
        J, w = np.c_[nb, np.cross(s, nb)], 1 / (1 + (r / kernel) ** 2) ** 2
        H = J.T @ (w[:, None] * J)
        T = T @ Exp6(-np.linalg.solve(H + 1e-6 * np.eye(6), J.T @ (w * r)))
    return T, H, float(np.sqrt(np.average(r**2, weights=w)))


def odometry(path, sweeps=0, gyro=True, deskew=True, adaptive=0, rmin=.8):
    """Poses of the lidar at the middle of each sweep: stamps, 4x4 (the first is the identity), diagnostics."""
    vmap, imu, T, stamps, Ts, info, pending = VoxelMap(), [], np.eye(4), [], [], [], None
    vel, last, R_il = np.zeros(3), None, np.eye(3)

    def process(t0, P, tp):
        nonlocal T, vel, last
        if not imu or imu[-1][0] < t0:
            return  # the IMU has not started yet
        span, tm = tp.max(), t0 + tp.max() / 2
        r = np.linalg.norm(P, axis=1)
        ok = (r > rmin) & (r < 50)
        P, tp = P[ok][::4], tp[ok][::4]
        ti = np.array([s[0] for s in imu])
        w = np.array([s[1] for s in imu])

        def turn(a, b):
            """Rotation from time a to time b, by integrating the gyro."""
            k = np.where((ti >= a) & (ti < b))[0]
            e = np.r_[a, ti[k], b]
            o = np.array([np.interp((e[:-1] + e[1:]) / 2, ti, w[:, c]) for c in range(3)]).T
            R = np.eye(3)
            for x, d in zip(o, np.diff(e)):
                R = R @ Exp(x * d)
            return R
        dt = tm - last if last else span
        dR = turn(last, tm) if gyro and last else np.eye(3)
        if deskew:  # every point moves to the middle of the sweep: rotation from the gyro, translation at constant velocity
            g = np.linspace(0, span, 11)
            Rg = [turn(t0 + a, tm).T if a < span / 2 else turn(tm, t0 + a) for a in g] if gyro else [np.eye(3)] * 11
            k = np.minimum((tp / span * 10).astype(int), 9)
            ph = np.array([Log(Rg[i].T @ Rg[i + 1]) for i in range(10)])
            f = (tp - g[k]) / (g[1] - g[0])
            Rb = np.array(Rg)[k]
            x = f[:, None] * ph[k]
            P = P + np.cross(x, P) + .5 * np.cross(x, np.cross(x, P))  # small angle inside a tenth of a sweep
            P = np.einsum("nij,nj->ni", Rb, P) + (t0 + tp - tm)[:, None] * (T[:3, :3] @ dR).T.dot(vel)
        size = .3
        S = voxel(P, size)
        while len(S) < adaptive and size > .1:  # a narrow place: refine the filter, and with it the map
            size *= .75
            S = voxel(P, size)
        vmap.cell = size / 2
        guess = pose(T[:3, :3] @ dR, T[:3, 3] + vel * dt)
        if Ts:
            Tn, H, rms = register(guess, S, vmap)
            if rms == 0 or np.linalg.norm(inv(guess)[:3, :3] @ (Tn[:3, 3] - guess[:3, 3])) > .5:
                Tn = pose(guess[:3, :3], T[:3, 3])  # no match, or a wild one: turn with the gyro and stay; coasting runs away
            vel = (Tn[:3, 3] - T[:3, 3]) / dt
            T = Tn
            info.append((rms, weakest(H)[0], len(S)))
        vmap.insert(apply(T, S))
        stamps.append(tm), Ts.append(T), imu.__delitem__(slice(0, max(0, len(imu) - 40)))
        last = tm

    for kind, t, a, b in recording(path):
        if sweeps and len(Ts) >= sweeps:
            break
        if kind == "imu":
            imu.append((t, R_il.T @ a))
            if pending and t > pending[0] + .11:
                process(*pending)
                pending = None
        elif kind == "lidar":
            if pending:
                process(*pending)
            pending = (t, a, b)
        elif t["extrinsics"].get("T_imu_lidar"):
            R_il = np.array(t["extrinsics"]["T_imu_lidar"]).reshape(4, 4)[:3, :3]
    return np.array(stamps), np.array(Ts), np.array(info), vmap.P


def ate(t, Ts, gt):
    """Position error after the best rigid alignment, at the ground truth's stamps. The sensor offset (under 2 cm) is ignored."""
    raw = [ln.replace(",", " ").split() for ln in open(gt) if ln[0] not in "#\n"]
    G = np.array(raw, float)
    tg, pg = (G[:, 0] + 1e-9 * G[:, 1], G[:, 2:5]) if G.shape[1] == 9 else (G[:, 0], G[:, 1:4])
    k = (tg > t[0]) & (tg < t[-1])
    p = np.array([np.interp(tg[k], t, Ts[:, c, 3]) for c in range(3)]).T
    R, s, _ = umeyama(p, pg[k])
    return np.sqrt(((p @ R.T + s - pg[k]) ** 2).sum(1).mean())


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("rec"), ap.add_argument("--gt"), ap.add_argument("--sweeps", type=int, default=0)
    ap.add_argument("--no-gyro", action="store_true"), ap.add_argument("--no-deskew", action="store_true"), ap.add_argument("--adaptive", type=int, default=0, help="refine the filter until this many points remain"), ap.add_argument("--rmin", type=float, default=.8), ap.add_argument("--fig")
    a = ap.parse_args()
    t0 = time.time()
    t, Ts, info, M = odometry(a.rec, a.sweeps, not a.no_gyro, not a.no_deskew, a.adaptive, a.rmin)
    L = np.linalg.norm(np.diff(Ts[:, :3, 3], axis=0), axis=1).sum()
    print(f"{len(t)} sweeps, {L:.0f} m, {(time.time() - t0) / len(t) * 1e3:.0f} ms per sweep, residual {info[:, 0].mean() * 100:.1f} cm, weakest share: median {np.median(info[:, 1]):.2f}, lowest {info[:, 1].min():.3f}"
          + (f", ATE {ate(t, Ts, a.gt) * 100:.1f} cm" if a.gt else ""))
    if a.fig:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(13, 6))
        c = Ts[:, :3, 3]
        near = np.linalg.norm(M - np.median(c, 0), axis=1) < np.ptp(c, 0).max() + 8
        for q, (i, j) in zip(ax, ((0, 1), (0, 2))):
            q.scatter(M[near, i], M[near, j], s=.05, c=M[near, 2], cmap="viridis", rasterized=True)
            q.plot(c[:, i], c[:, j], "r-", lw=1.2)
            q.set_aspect("equal"), q.set_xlabel("xyz"[i] + " (m)"), q.set_ylabel("xyz"[j] + " (m)")
        ax[0].set_title("map from above, path in red"), ax[1].set_title("from the side")
        fig.tight_layout(), fig.savefig(a.fig, dpi=80)
