#!/usr/bin/env python3
"""Camera calibration: check it, refine it from an ordinary recording, or make it with a board. (../README.md; theory: cookbook chapters 4, 15, 31, 32)

    calib.py check  REC.cam [--lidar REC.lid|BAG] [--json OTHER.json]        is NAME.json right for this recording? no target needed
    calib.py refine REC.cam [REC2.cam ...] [--lidar ...] [--write NEW.json]  corners followed through time, stereo, gyro, lidar depth
    calib.py board  REC.cam --rows 6 --cols 6 --size 0.088 --spacing 0.3 [--write NEW.json] [--compare KALIBR.yaml]   an AprilGrid

One solver for all (class Problem): least squares over the two fisheye cameras (Kannala-Brandt, 8 numbers each), the rotation and translation
between them, the rotation and clock between camera and IMU, and the gyro's bias; the poses and points of each group are eliminated.
What a kind of data cannot see is held by a prior, and the report says which: precision near the prior means "not measured".

--plant ANGLE_X ANGLE_Y ANGLE_Z FOCAL_PERCENT CLOCK_MS: spoil the calibration first, to see whether it is noticed and repaired."""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[1] / "lio" / "tools")]
from cam_file import CamFile  # noqa: E402

Exp = lambda w: Rot.from_rotvec(w).as_matrix()  # noqa: E731
Log = lambda R: Rot.from_matrix(R).as_rotvec()  # noqa: E731
C0, C1, R10, T10, RCI, TD, BG, GS = slice(0, 8), slice(8, 16), slice(16, 19), slice(19, 22), slice(22, 25), slice(25, 26), slice(26, 29), slice(29, 30)
NG = 30
NAMES = [f"cam{c}.{n}" for c in (0, 1) for n in ("fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4")] + [f"rot10.{a}" for a in "xyz"] + [f"t10.{a}" for a in "xyz"] + \
        [f"rot_cam_imu.{a}" for a in "xyz"] + ["clock"] + [f"gyro_bias.{a}" for a in "xyz"] + ["gyro_scale"]


# ---- the camera ----------------------------------------------------------------------------------------------------------
def project(q, c, jac=False):
    """Directions q (n, 3) -> pixels; with jac also d/dq (n, 2, 3) and d/dc (n, 2, 8)."""
    x, y, z = q.T
    r = np.maximum(np.hypot(x, y), 1e-12)
    th = np.arctan2(r, z)
    t2 = th * th
    P = np.stack([th * t2, th * t2**2, th * t2**3, th * t2**4], 1)
    d = th + P @ c[4:]
    ux, uy = x / r, y / r
    uv = np.stack([c[0] * d * ux + c[2], c[1] * d * uy + c[3]], 1)
    if not jac:
        return uv
    dd = 1 + t2 * (3 * c[4] + t2 * (5 * c[5] + t2 * (7 * c[6] + t2 * 9 * c[7])))
    n2 = r * r + z * z
    dth = np.stack([z * ux / n2, z * uy / n2, -r / n2], 1)
    o = 0 * x
    dux, duy = np.stack([uy * uy / r, -ux * uy / r, o], 1), np.stack([-ux * uy / r, ux * ux / r, o], 1)
    Jq = np.stack([c[0] * (dd[:, None] * ux[:, None] * dth + d[:, None] * dux), c[1] * (dd[:, None] * uy[:, None] * dth + d[:, None] * duy)], 1)
    Jc = np.zeros((len(q), 2, 8))
    Jc[:, 0, 0], Jc[:, 1, 1], Jc[:, 0, 2], Jc[:, 1, 3] = d * ux, d * uy, 1, 1
    Jc[:, 0, 4:], Jc[:, 1, 4:] = c[0] * ux[:, None] * P, c[1] * uy[:, None] * P
    return uv, Jq, Jc


def rays(uv, c):
    """Pixels -> directions (x, y, 1)-like, unit length."""
    a, b = (uv[:, 0] - c[2]) / c[0], (uv[:, 1] - c[3]) / c[1]
    d = np.maximum(np.hypot(a, b), 1e-12)
    th = d.copy()
    for _ in range(12):
        t2 = th * th
        th -= (th * (1 + t2 * (c[4] + t2 * (c[5] + t2 * (c[6] + t2 * c[7])))) - d) / (1 + t2 * (3 * c[4] + t2 * (5 * c[5] + t2 * (7 * c[6] + t2 * 9 * c[7]))))
    return np.stack([np.sin(th) * a / d, np.sin(th) * b / d, np.cos(th)], 1)


def hat(v):
    v = np.atleast_2d(v)
    o = 0 * v[:, 0]
    return np.stack([np.stack([o, -v[:, 2], v[:, 1]], 1), np.stack([v[:, 2], o, -v[:, 0]], 1), np.stack([-v[:, 1], v[:, 0], o], 1)], 1)


class Calib:
    """The numbers that are estimated. Rotations are updated on the left: R <- Exp(d) R."""

    def __init__(self, d=None):
        self.c = [np.array([352, 352, 360, 270, 0, 0, 0, 0], float) for _ in range(2)]
        self.R10, self.t10, self.Rci, self.td, self.bg, self.gs = np.eye(3), np.zeros(3), np.eye(3), 0.0, np.zeros(3), 0.0
        self.d = d or {}
        if d:
            self.c = [np.r_[q["K"], q["D"]].astype(float) for q in d["cams"]]
            T, C = np.reshape(d["T_cam1_cam0"], (4, 4)), np.reshape(d["T_cam0_imu"], (4, 4))
            self.R10, self.t10, self.Rci, self.td = Exp(Log(T[:3, :3])), T[:3, 3].copy(), Exp(Log(C[:3, :3])), float(d.get("t_imu_minus_cam", 0))

    def plus(self, x):
        q = Calib()
        q.d, q.c = self.d, [self.c[0] + x[C0], self.c[1] + x[C1]]
        q.R10, q.t10, q.Rci, q.td, q.bg = Exp(x[R10]) @ self.R10, self.t10 + x[T10], Exp(x[RCI]) @ self.Rci, self.td + x[TD][0], self.bg + x[BG]
        q.gs = self.gs + x[GS][0]
        return q

    def minus(self, o):
        """The step from o to self."""
        return np.r_[self.c[0] - o.c[0], self.c[1] - o.c[1], Log(self.R10 @ o.R10.T), self.t10 - o.t10, Log(self.Rci @ o.Rci.T), self.td - o.td, self.bg - o.bg, self.gs - o.gs]

    def to_json(self):
        d = dict(self.d)
        d["cams"] = [{"K": c[:4].tolist(), "D": c[4:].tolist(), "size": (self.d.get("cams") or [{}, {}])[i].get("size", [720, 540])} for i, c in enumerate(self.c)]
        T, C = np.eye(4), np.reshape(self.d.get("T_cam0_imu", np.eye(4)), (4, 4)).astype(float).copy()
        T[:3, :3], T[:3, 3] = self.R10, self.t10
        C[:3, 3] = self.Rci @ C[:3, :3].T @ C[:3, 3]  # the lever arm in the IMU's axes stays
        C[:3, :3] = self.Rci
        d["T_cam1_cam0"], d["T_cam0_imu"], d["t_imu_minus_cam"] = T.ravel().tolist(), C.ravel().tolist(), self.td
        return d


# ---- groups: residuals with their derivatives by the calibration (NG) and by their own unknowns ---------------------------
class Window:
    """Corners followed through a few stereo pairs. Unknown: the poses of the later pairs, and each corner's (a, b, 1/z) in the first camera."""

    def __init__(self, uv0, uv1, gyro=None, sigma=0.3):
        self.uv = [uv0, uv1]  # (frames, points, 2) with nan where not seen
        self.gyro, self.sigma = gyro, sigma
        self.F, self.N = uv0.shape[:2]
        self.T = None

    def start(self, cal):
        self.P = np.zeros((self.N, 3))
        b = rays(self.uv[0][0], cal.c[0])
        self.P[:, :2] = b[:, :2] / b[:, 2:]
        ok = np.isfinite(self.uv[1][0, :, 0])
        n1 = rays(np.where(ok[:, None], self.uv[1][0], 300.0), cal.c[1])
        x = np.c_[self.P[:, :2], np.ones(self.N)] @ cal.R10.T
        # inverse depth: (x + rho t) parallel to n1
        p, q = np.cross(n1, x), np.cross(n1, np.broadcast_to(cal.t10, n1.shape))
        self.P[:, 2] = np.where(ok, np.clip(-(p * q).sum(1) / (q * q).sum(1), 0.005, 5), 0.1)
        self.R = np.stack([np.eye(3)] * self.F)
        self.t = np.zeros((self.F, 3))
        if self.gyro is not None:
            for f in range(1, self.F):
                self.R[f] = self.rel(cal, f) @ self.R[f - 1]
        # translations: a few steps on the poses alone
        for _ in range(6):
            r, _, Jl, w = self.lin(cal)
            J = Jl[:, : 6 * (self.F - 1)]
            A = J.T @ (J * w[:, None]) + 1e-3 * np.eye(J.shape[1])
            self.move(np.r_[-np.linalg.solve(A, J.T @ (w * r)), np.zeros(3 * self.N)])

    def rel(self, cal, f):
        """The camera's turn from frame f-1 to f by the gyro: x_f = R x_(f-1)."""
        t0, t1, g = self.gyro[f - 1]
        return cal.Rci @ gyro_turn(g, t0 + cal.td, t1 + cal.td, cal.bg, cal.gs).T @ cal.Rci.T

    def lin(self, cal):
        F, N, nl = self.F, self.N, 6 * (self.F - 1) + 3 * self.N
        rs, Gs, Ls, ws = [], [], [], []
        X = np.c_[self.P[:, :2], np.ones(N)]
        for f in range(F):
            Y = X @ self.R[f].T + self.P[:, 2:] * self.t[f]
            for cam in (0, 1):
                ok = np.isfinite(self.uv[cam][f, :, 0])
                if not ok.any():
                    continue
                i = np.where(ok)[0]
                n = len(i)
                y = Y[i] if cam == 0 else Y[i] @ cal.R10.T + self.P[i, 2:] * cal.t10
                uv, Jq, Jc = project(y, cal.c[cam], True)
                M = np.eye(3) if cam == 0 else cal.R10
                G, L = np.zeros((n, 2, NG)), np.zeros((n, 2, nl))
                G[:, :, C0 if cam == 0 else C1] = Jc
                if cam:
                    G[:, :, R10] = np.einsum("nij,njk->nik", Jq, -hat(Y[i] @ cal.R10.T))
                    G[:, :, T10] = Jq * self.P[i, 2][:, None, None]
                JM = Jq @ M
                if f:
                    k = 6 * (f - 1)
                    L[:, :, k:k + 3] = np.einsum("nij,njk->nik", JM, -hat(X[i] @ self.R[f].T))
                    L[:, :, k + 3:k + 6] = JM * self.P[i, 2][:, None, None]
                JR, k = JM @ self.R[f], 6 * (F - 1) + 3 * i
                a = np.arange(n)
                L[a, :, k], L[a, :, k + 1] = JR[:, :, 0], JR[:, :, 1]
                L[a, :, k + 2] = JM @ self.t[f] + (Jq @ cal.t10 if cam else 0)
                e = (uv - self.uv[cam][f, i]) / self.sigma
                m = np.linalg.norm(e, axis=1)
                w = np.repeat(1 / (1 + (m / 3) ** 2), 2)  # Cauchy at 3 sigma: a wrong match has no say
                rs.append(e.ravel()), Gs.append(G.reshape(-1, NG) / self.sigma), Ls.append(L.reshape(-1, nl) / self.sigma), ws.append(w)
        if self.gyro is not None:
            for f in range(1, F):
                s = np.radians(0.03)
                E = lambda c, Ra, Rb: Log(self.rel(c, f).T @ Rb @ Ra.T) / s  # noqa: E731,B023
                Ra, Rb = self.R[f - 1], self.R[f]
                r0, G, L, h = E(cal, Ra, Rb), np.zeros((3, NG)), np.zeros((3, nl)), 1e-6
                for j in range(22, 30):
                    x = np.zeros(NG)
                    x[j] = h if j != 25 else 1e-4
                    G[:, j] = (E(cal.plus(x), Ra, Rb) - r0) / x[j]
                for j in range(3):
                    D = Exp(h * np.eye(3)[j])
                    L[:, 6 * (f - 1) + j] = (E(cal, Ra, D @ Rb) - r0) / h
                    if f > 1:
                        L[:, 6 * (f - 2) + j] = (E(cal, D @ Ra, Rb) - r0) / h
                rs.append(r0), Gs.append(G), Ls.append(L), ws.append(np.ones(3))
        return np.concatenate(rs), np.concatenate(Gs), np.concatenate(Ls), np.concatenate(ws)

    def move(self, x):
        self.old = self.R.copy(), self.t.copy(), self.P.copy()
        for f in range(1, self.F):
            k = 6 * (f - 1)
            self.R[f], self.t[f] = Exp(x[k:k + 3]) @ self.R[f], self.t[f] + x[k + 3:k + 6]
        self.P = self.P + x[6 * (self.F - 1):].reshape(-1, 3)

    def undo(self):
        self.R, self.t, self.P = self.old


class Depth(Window):
    """Corners of one stereo pair whose depth the lidar knows (z in camera 0)."""

    def __init__(self, uv0, uv1, z, sigma=0.3, sigma_z=0.03):
        super().__init__(uv0[None], uv1[None], None, sigma)
        self.z, self.s = z, sigma_z / z**2 + 0.003 / z

    def start(self, cal):
        super().start(cal)
        self.P[:, 2] = 1 / self.z

    def lin(self, cal):
        r, G, L, w = super().lin(cal)
        n = self.N
        Lz = np.zeros((n, 3 * n))
        e = (self.P[:, 2] - 1 / self.z) / self.s
        Lz[np.arange(n), 3 * np.arange(n) + 2] = 1 / self.s
        return np.r_[r, e], np.r_[G, np.zeros((n, NG))], np.r_[L, Lz], np.r_[w, 1 / (1 + (e / 3) ** 2)]


class Board:
    """One stereo pair of a target with known points; unknown: its pose."""

    def __init__(self, X, uv, sigma=0.15):
        self.X, self.uv, self.sigma = X, uv, sigma  # per camera: points (n, 3) and pixels (n, 2), or None

    def start(self, cal):
        c = 0 if self.uv[0] is not None else 1
        b = rays(self.uv[c], cal.c[c])
        ok = b[:, 2] > 0.2
        _, rv, tv = cv2.solvePnP(self.X[c][ok], b[ok, :2] / b[ok, 2:], np.eye(3), None, flags=cv2.SOLVEPNP_IPPE)
        self.R, self.t = Exp(rv.ravel()), tv.ravel()
        if c:
            self.R, self.t = cal.R10.T @ self.R, cal.R10.T @ (self.t - cal.t10)
        for _ in range(15):
            r, _, J, w = self.lin(cal)
            self.move(-np.linalg.solve(J.T @ (J * w[:, None]) + 1e-6 * np.eye(6), J.T @ (w * r)))

    def lin(self, cal):
        out = []
        for c in (0, 1):
            if self.uv[c] is None:
                continue
            RX = self.X[c] @ self.R.T
            Y = RX + self.t
            y = Y if c == 0 else Y @ cal.R10.T + cal.t10
            uv, Jq, Jc = project(y, cal.c[c], True)
            n, M = len(y), np.eye(3) if c == 0 else cal.R10
            G = np.zeros((n, 2, NG))
            G[:, :, C0 if c == 0 else C1] = Jc
            if c:
                G[:, :, R10], G[:, :, T10] = np.einsum("nij,njk->nik", Jq, -hat(Y @ cal.R10.T)), Jq
            JM = Jq @ M
            L = np.concatenate([np.einsum("nij,njk->nik", JM, -hat(RX)), JM], 2)
            e = (uv - self.uv[c]) / self.sigma
            w = np.repeat(1 / (1 + (np.linalg.norm(e, axis=1) / 3) ** 2), 2)
            out.append((e.ravel(), G.reshape(-1, NG) / self.sigma, L.reshape(-1, 6) / self.sigma, w))
        return tuple(np.concatenate(q) for q in zip(*out))

    def move(self, x):
        self.old = self.R, self.t
        self.R, self.t = Exp(x[:3]) @ self.R, self.t + x[3:]

    def undo(self):
        self.R, self.t = self.old


class Problem:
    def __init__(self, cal, groups, free, prior_sigma):
        """free: which of the NG numbers may change; prior_sigma: how far they are expected to be from their start (inf: no prior)."""
        self.cal0, self.cal, self.groups, self.free = cal, cal, groups, np.asarray(free, bool)
        self.W = np.where(np.isfinite(prior_sigma), 1 / np.asarray(prior_sigma, float) ** 2, 0.0)

    def cost(self, cal):
        c = float(self.W @ cal.minus(self.cal0) ** 2)
        for g in self.groups:
            r = g.lin(cal)[0]
            c += float((9 * np.log1p((r / 3) ** 2)).sum())  # near enough to the kernel's cost to accept or refuse a step
        return c

    def solve(self, iterations=20, verbose=False):
        lam, f = 1e-4, self.free
        cost = self.cost(self.cal)
        for it in range(iterations):
            A, b, keep = np.diag(self.W).copy(), self.W * self.cal.minus(self.cal0), []
            for g in self.groups:
                r, G, L, w = g.lin(self.cal)
                Lw = L * w[:, None]
                U = L.T @ Lw
                U[np.diag_indices(len(U))] += 1e-9 + lam * np.diag(U)
                V, bl = Lw.T @ G, Lw.T @ r
                S = np.linalg.solve(U, np.c_[V, bl])
                A += G.T @ (G * w[:, None]) - V.T @ S[:, :NG]
                b += G.T @ (w * r) - V.T @ S[:, NG]
                keep.append(S)
            H = A[np.ix_(f, f)]
            x = np.zeros(NG)
            x[f] = -np.linalg.solve(H + lam * np.diag(np.diag(H)) + 1e-12 * np.eye(len(H)), b[f])
            for g, S in zip(self.groups, keep):
                g.move(-S[:, NG] - S[:, :NG] @ x)
            new = self.cal.plus(x)
            c = self.cost(new)
            if verbose:
                print(f"  {it}: cost {cost:.1f} -> {c:.1f}, lambda {lam:.0e}")
            if c < cost:
                done = cost - c < 1e-6 * cost
                self.cal, cost, lam = new, c, max(lam / 10, 1e-9)
                self.H = H
                if done:
                    break
            else:
                for g in self.groups:
                    g.undo()
                lam *= 10
                if lam > 1e6:
                    break
        s = np.full(NG, 0.0)
        s[f] = np.sqrt(np.diag(np.linalg.inv(self.H)))
        self.sigma = s
        return self.cal


# ---- data ----------------------------------------------------------------------------------------------------------------
def gyro_turn(g, t0, t1, bias=0.0, scale=0.0):
    """Rotation of the IMU from t0 to t1: x_t0 = R x_t1. g: (n, 4) stamps and rates; true rate = (1 + scale) (rate - bias)."""
    k = np.arange(max(np.searchsorted(g[:, 0], t0) - 1, 0), min(np.searchsorted(g[:, 0], t1) + 1, len(g)))
    R = np.eye(3)
    for i in k[:-1]:
        a, b = max(t0, g[i, 0]), min(t1, g[i + 1, 0])
        if b > a:
            R = R @ Exp((1 + scale) * (0.5 * (g[i, 1:] + g[i + 1, 1:]) - bias) * (b - a))
    return R


LK = dict(winSize=(21, 21), maxLevel=4, criteria=(3, 40, 0.003))


def follow(A, B, p, guess=None):
    q, s, _ = cv2.calcOpticalFlowPyrLK(A, B, p, (p if guess is None else guess).copy(), flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **LK)
    r, s2, _ = cv2.calcOpticalFlowPyrLK(B, A, q, p.copy(), flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **LK)
    h, w = A.shape
    return q, (s.ravel() == 1) & (s2.ravel() == 1) & (np.linalg.norm(p - r, axis=1) < 0.3) & (q > 12).all(1) & (q[:, 0] < w - 12) & (q[:, 1] < h - 12)


def spread_corners(im, per_cell=4, nx=9, ny=7):
    h, w = im.shape[0] // ny, im.shape[1] // nx
    c = [(cv2.goodFeaturesToTrack(im[y * h:(y + 1) * h, x * w:(x + 1) * w], per_cell, 0.05, 12, blockSize=5), x * w, y * h) for y in range(ny) for x in range(nx)]
    p = np.concatenate([q.reshape(-1, 2) + [x, y] for q, x, y in c if q is not None] or [np.zeros((0, 2))]).astype(np.float32)
    ok = (p > 14).all(1) & (p[:, 0] < im.shape[1] - 14) & (p[:, 1] < im.shape[0] - 14)
    return p[ok]


def windows(rec, n=40, frames=6, every=4, seed=0, moving=True):
    """n Windows spread over the recording, at moments when it turns (the gyro decides)."""
    g = rec.imu[:, :4]
    span = frames * every
    k = np.linspace(5, len(rec) - span - 5, 6 * n).astype(int)
    if moving and len(g):
        c = np.r_[0, np.cumsum(np.linalg.norm(g[1:, 1:], axis=1) * np.diff(g[:, 0]))]
        turn = np.interp(rec.t[k + span - 1], g[:, 0], c) - np.interp(rec.t[k], g[:, 0], c)
        pick = []  # of every six neighbours the one that turns most, but not wildly: blur
        for b in range(n):
            j = np.arange(6 * b, 6 * b + 6)
            v = np.where(turn[j] < np.radians(70), turn[j], -1)
            pick.append(j[int(np.argmax(v))])
        k = k[pick]
    else:
        k = k[::6]
    out = []
    for s in k:
        im = rec.image(s, 0)
        p = spread_corners(im)
        if len(p) < 30:
            continue
        U = np.full((2, frames, len(p), 2), np.nan)
        U[0, 0] = p
        q, ok = follow(im, rec.image(s, 1), p)
        U[1, 0, ok] = q[ok]
        cur, live = p.copy(), np.ones(len(p), bool)
        for f in range(1, span - every + 1):
            nxt = rec.image(s + f, 0)
            i = np.where(live)[0]
            if len(i) < 15:
                break
            q, ok = follow(im, nxt, cur[i])
            cur[i] = q
            live[i[~ok]] = False
            im = nxt
            if f % every == 0:
                i = np.where(live)[0]
                U[0, f // every, i] = cur[i]
                q, ok = follow(im, rec.image(s + f, 1), cur[i])
                U[1, f // every, i[ok]] = q[ok]
        good = np.isfinite(U[0, :, :, 0]).sum(0) >= 3
        good &= np.isfinite(U[1, 0, :, 0])
        F = int((np.isfinite(U[0, :, :, 0]).sum(1) >= 12).sum())
        if good.sum() < 20 or F < 3:
            continue
        t = rec.t[s + every * np.arange(F)]
        gy = [(t[f - 1], t[f], g[(g[:, 0] > t[f - 1] - 0.1) & (g[:, 0] < t[f] + 0.1)]) for f in range(1, F)] if len(g) else None
        out.append(Window(U[0, :F][:, good], U[1, :F][:, good], gy))
    return out


def lidar_points(path, times, half=0.012):
    """{time: points (sensor frame) measured within +-half s of it}; a .lid recording, or a bag that lio/tools/lid.py can read"""
    import lid

    out = {}
    if str(path).endswith(".lid"):
        L = lid.LidFile(path)
        st = np.array([lid.LIDAR_HEAD.unpack_from(L.buf, int(o) + 16)[4] for o in L.lidar_offsets])
        for t in times:
            X = []
            for i in range(max(np.searchsorted(st, t) - 2, 0), min(np.searchsorted(st, t) + 2, len(st))):
                s, _, P = L.frame(i)
                m = np.abs(s - t + P["t"].astype(float)) < half
                X.append(np.c_[P["x"], P["y"], P["z"]][m].astype(float))
            out[t] = np.concatenate(X) if X else np.zeros((0, 3))
        return out
    from rosbags.highlevel import AnyReader

    with AnyReader([Path(p) for p in str(path).split(",")]) as r:
        con = [c for c in r.connections if c.msgtype.endswith("PointCloud2")][:1]
        for t in times:
            X = []
            for c, _, raw in r.messages(con, start=int((t - 0.15) * 1e9), stop=int((t + 0.35) * 1e9)):
                m = r.deserialize(raw, c.msgtype)
                P = lid.decode_cloud(m, {})[0]
                k = np.abs(m.header.stamp.sec - t + 1e-9 * m.header.stamp.nanosec + P["t"].astype(float)) < half
                X.append(np.c_[P["x"], P["y"], P["z"]][k].astype(float))
            out[t] = np.concatenate(X) if X else np.zeros((0, 3))
    return out


def depths(rec, cal, lidar, n=60, per_group=80):
    """Corners with a stereo match and a lidar depth: [(uv0, uv1, z)] per image, as groups"""
    from scipy.spatial import cKDTree

    if "T_imu_lidar" not in cal.d:
        raise SystemExit("NAME.json needs T_imu_lidar (camera's IMU <- lidar, 16 numbers) for lidar depth")
    Til = np.reshape(cal.d["T_imu_lidar"], (4, 4)).astype(float)
    Tci = np.reshape(cal.d["T_cam0_imu"], (4, 4)).astype(float)
    T = Tci @ Til
    base = np.linspace(20, len(rec) - 20, n).astype(int)
    ks = [k + d for k in base for d in (0, 1, 2)]  # neighbours: in one of three images the lidar's beam looks where the camera looks
    pts = lidar_points(lidar, [rec.t[k] + cal.td for k in ks])
    out = []
    for k in ks:
        Y = pts[rec.t[k] + cal.td] @ T[:3, :3].T + T[:3, 3]
        Y = Y[(Y[:, 2] > 0.6) & (Y[:, 2] < 25) & (np.hypot(Y[:, 0], Y[:, 1]) < 1.5 * Y[:, 2])]
        if len(Y) < 800:
            continue
        im = rec.image(k, 0)
        p = spread_corners(im, 6)
        q, ok = follow(im, rec.image(k, 1), p)
        d, j = cKDTree(project(Y, cal.c[0])).query(p, 4)
        z = Y[j, 2]
        ok &= (d.max(1) < 5) & (np.ptp(z, axis=1) < 0.04 * z.mean(1))
        # a corner on an edge: the lidar may see the other side. Within 5 pixels all four neighbours agree, that is all that can be asked
        if ok.sum() >= 8:
            i = np.where(ok)[0][:per_group]
            out.append(Depth(p[i].astype(float), q[i].astype(float), z[i].mean(1)))
    return out


# ---- the measures ----------------------------------------------------------------------------------------------------------
def epipolar(uv0, uv1, cal):
    """Distance (pixels) of the right point from the curve of the left one: the best depth's residual, signed by its vertical part."""
    x, n = rays(uv0, cal.c[0]) @ cal.R10.T, rays(uv1, cal.c[1])
    N = np.cross(np.broadcast_to(cal.t10, x.shape), x)
    N /= np.linalg.norm(N, axis=1)[:, None]
    return (n * N).sum(1) * np.mean(cal.c[1][:2]) * np.sign(N[:, 1])


def disparity_error(g, cal):
    """Stereo minus lidar, as pixels of disparity at the image centre."""
    x, n = rays(g.uv[0][0], cal.c[0]), rays(g.uv[1][0], cal.c[1])
    z = x[:, 2]
    y = (x / z[:, None]) @ cal.R10.T
    p, q = np.cross(n, y), np.cross(n, np.broadcast_to(cal.t10, n.shape))
    rho = -(p * q).sum(1) / (q * q).sum(1)
    return (rho - 1 / g.z) * cal.c[0][0] * np.linalg.norm(cal.t10)


def turns(W, cal):
    """(turn of the camera by its images, by the gyro) between a window's frames, both as rotation vectors in the camera's axes; the images only"""
    a, b = [], []
    for w in W:
        v = Window(w.uv[0], w.uv[1], None, w.sigma)
        v.gyro = w.gyro
        v.start(cal)
        v.gyro = None
        for _ in range(8):  # poses and points of this window, the calibration fixed
            r, _, J, k = v.lin(cal)
            A = J.T @ (J * k[:, None])
            v.move(-np.linalg.solve(A + 1e-6 * np.diag(np.diag(A)) + 1e-9 * np.eye(len(A)), J.T @ (k * r)))
        for f in range(1, v.F):
            t0, t1, g = w.gyro[f - 1]
            a.append((Log(v.R[f] @ v.R[f - 1].T), t0, t1, g))
    return a


def imu_fit(a, cal):
    """Rotation and clock between camera and IMU, the gyro's bias, and the ratio of the turns (camera / gyro): 1 when the focal length is right."""
    V = np.array([q[0] for q in a])
    step = np.r_[[1e-5] * 3, 2e-4, [1e-4] * 3, 1e-3]  # rad, s (the stamps are 1e9 s: smaller steps drown in rounding), rad/s, share

    def res(x):
        G = np.array([Log(gyro_turn(g, t0 + cal.td + x[3], t1 + cal.td + x[3], x[4:7]).T) for _, t0, t1, g in a])
        return ((V - (1 + x[7]) * G @ (Exp(x[:3]) @ cal.Rci).T) / np.radians(0.1)).ravel()

    x, far = np.zeros(8), np.diag(1 / np.r_[[0.05] * 3, 0.05, [0.05] * 3, 0.1] ** 2)  # a wide prior: at a constant turn rate the clock does not show
    for _ in range(8):
        r = res(x)
        J = np.stack([(res(x + d) - r) / d.sum() for d in np.diag(step)], 1)
        k = max(1.48 * np.median(np.abs(r)), 1e-3)
        w = 1 / (1 + (r / (3 * k)) ** 2)
        d = np.linalg.solve(J.T @ (J * w[:, None]) / k**2 + far, J.T @ (w * r) / k**2 + far @ x)
        x = x - d
        if np.abs(d / step).max() < 0.01:
            break
    return x, np.sqrt(np.diag(np.linalg.inv(J.T @ (J * w[:, None]) / k**2 + far))), k * 0.1


# ---- commands ----------------------------------------------------------------------------------------------------------------
def load(rec, other=None):
    p = Path(other) if other else Path(rec).with_suffix(".json")
    d = json.loads(p.read_text())
    if "cams" not in d:
        raise SystemExit(f"{p}: no cameras: run tools/make_json.py first")
    return Calib(d)


def spoil(cal, plant):
    if not plant:
        return cal
    x = np.zeros(NG)
    x[R10], x[TD] = np.radians(plant[:3]), 1e-3 * plant[4]
    q = cal.plus(x)
    q.c = [c * np.r_[[1 + plant[3] / 100] * 2, np.ones(6)] for c in q.c]
    return q


def check(cal, W, D):
    """[(name, state, text)]"""
    out = []
    add = lambda n, s, t: out.append((n, s, t))  # noqa: E731
    e = np.concatenate([epipolar(w.uv[0][f][ok], w.uv[1][f][ok], cal) for w in W for f in range(w.F) for ok in [np.isfinite(w.uv[1][f, :, 0]) & np.isfinite(w.uv[0][f, :, 0])]])
    m = float(np.median(np.abs(e)))
    add("stereo: height of matches", "ok" if m < 0.3 else "warn" if m < 0.6 else "FAIL", f"{m:.2f} px from the epipolar line (median of {len(e)}), signed {np.median(e):+.2f}")
    if D:
        d = np.concatenate([disparity_error(g, cal) for g in D])
        z = np.concatenate([g.z for g in D])
        m = float(np.median(d))
        b = cal.c[0][0] * np.linalg.norm(cal.t10)
        add("stereo: depth against the lidar", "ok" if abs(m) < 0.15 else "warn" if abs(m) < 0.3 else "FAIL",
            f"{m:+.2f} px of disparity (median of {len(d)}; near {np.median(d[z < 5]) if (z < 5).any() else np.nan:+.2f}, far {np.median(d[z >= 5]) if (z >= 5).any() else np.nan:+.2f}): depth at 10 m {-100 * m * 10 / b:+.0f} %")
    else:
        add("stereo: depth", "cannot tell", "matches alone hardly show whether the cameras squint: give --lidar, or a measured distance")
    if W and W[0].gyro is not None:
        a = turns(W, cal)
        x, s, k = imu_fit(a, cal)
        r = np.degrees(np.linalg.norm(x[:3]))
        add("camera to IMU: rotation", "ok" if r < 0.5 else "warn" if r < 1.5 else "FAIL", f"{r:.2f} deg off {np.degrees(x[:3]).round(2).tolist()} (precision {np.degrees(2 * s[:3].max()):.2f}; spread per step {k:.2f})")
        add("camera to IMU: clock", "cannot tell" if s[3] > 0.0015 else "ok" if abs(x[3]) < 0.003 else "warn" if abs(x[3]) < 0.008 else "FAIL", f"{1e3 * x[3]:+.1f} ms off (precision {2e3 * s[3]:.1f})")
        f = 100 * x[7]
        add("turn of images / gyro", "ok" if abs(f) < 1 else "warn" if abs(f) < 2 else "FAIL", f"{f:+.2f} % (precision {200 * s[7]:.2f}): the focal length is {-f:+.2f} % off, or the gyro's scale {f:+.2f} % (up to 1 % is usual)")
        add("gyro bias", "ok" if np.abs(x[4:7]).max() < 0.02 else "warn", f"{np.round(np.degrees(x[4:7]), 3).tolist()} deg/s")
    return out


def show(rows, title):
    print(title)
    for n, s, t in rows:
        print(f"  {s:12s}{n:32s}{t}")


def report(P):
    """What changed, how precisely, and what the data did not see."""
    x, W = P.cal.minus(P.cal0), P.W
    scale = np.r_[np.ones(16), np.degrees(np.ones(3)), 1e3 * np.ones(3), np.degrees(np.ones(3)), 1e3, np.degrees(np.ones(3)), 100]
    unit = ["px"] * 4 + [""] * 4 + ["px"] * 4 + [""] * 4 + ["deg"] * 3 + ["mm"] * 3 + ["deg"] * 3 + ["ms"] + ["deg/s"] * 3 + ["%"]
    for i in np.where(P.free)[0]:
        pr = 1 / np.sqrt(W[i]) if W[i] else np.inf
        print(f"  {NAMES[i]:16s}{x[i] * scale[i]:+10.4f} +- {P.sigma[i] * scale[i]:<9.4f}{unit[i]}" + ("   not measured: the prior holds it" if P.sigma[i] > 0.7 * pr else ""))


def prior(k_sigma=0.02, f=10.0, c=5.0, rot=1.0, t=0.0002):
    """How far a rough calibration may be off."""
    k = [k_sigma] * 4
    return np.r_[[f, f, c, c], k, [f, f, c, c], k, np.radians([rot] * 3), [t] * 3, np.radians([3] * 3), 0.05, [0.05] * 3, 0.01]


def cmd_check(a):
    for r in a.rec:
        rec, cal = CamFile(r), spoil(load(r, a.json), a.plant)
        W = windows(rec, a.windows)
        show(check(cal, W, depths(rec, cal, a.lidar) if a.lidar else []), f"{Path(r).stem} with {a.json or Path(r).with_suffix('.json').name}")


def cmd_refine(a):
    cal = spoil(load(a.rec[0], a.json), a.plant)
    G, V = [], []
    for r in a.rec:
        rec = CamFile(r)
        W = windows(rec, a.windows)
        G += W[::2]
        V += W[1::2]  # not used: to judge the result
        print(f"{Path(r).stem}: {len(W)} windows, {sum(w.N for w in W)} corners")
    D = depths(CamFile(a.rec[0]), cal, a.lidar) if a.lidar else []
    print(f"lidar depth at {sum(d.N for d in D)} corners")
    s = prior(t=1e-3 * a.baseline_sigma)
    free = np.ones(NG, bool)
    for n in a.hold:
        i = [k for k, q in enumerate(NAMES) if q == n or q.startswith(n + ".")]
        if not i:
            raise SystemExit(f"--hold {n}: none of {NAMES}")
        free[i] = False
    if not D:
        s[T10] = np.minimum(s[T10], 1e-4)  # nothing here knows a length
    show(check(cal, V, D[1::2]), "before, on data that is not used:")
    for g in G + D[::2]:
        g.start(cal)
    P = Problem(cal, G + D[::2], free, s)
    P.solve(a.iterations, a.verbose)
    print("change:")
    report(P)
    show(check(P.cal, V, D[1::2]), "after, on data that is not used:")
    save(a, P.cal)


def save(a, cal):
    if a.write:
        Path(a.write).write_text(json.dumps(cal.to_json(), indent=1))
        print("written:", a.write)


def april_corners(im, rows, cols, size, spacing, det, turn):
    """AprilGrid (Kalibr's): tag 0 at the lower left, ids along the rows; (points, pixels)"""
    c, ids, _ = det.detectMarkers(im)
    if ids is None or len(ids) < 4:
        return None
    X, U = [], []
    for q, i in zip(c, ids.ravel()):
        if i >= rows * cols:
            continue
        x, y = (i % cols) * size * (1 + spacing), (i // cols) * size * (1 + spacing)
        k = [(x, y + size, 0), (x + size, y + size, 0), (x + size, y, 0), (x, y, 0)]  # clockwise; which one OpenCV starts with: `turn`
        X += k[turn:] + k[:turn]
        U += list(q[0])
    if len(X) < 16:
        return None
    U = np.array(U, np.float32)
    side = np.median([np.linalg.norm(q[0][0] - q[0][1]) for q in c])
    w = int(np.clip(side * spacing * 0.45, 2, 6))
    V = cv2.cornerSubPix(im, U.reshape(-1, 1, 2).copy(), (w, w), (-1, -1), (3, 50, 0.001)).reshape(-1, 2)
    ok = (np.linalg.norm(V - U, axis=1) < 2.5) & (V > 6).all(1) & (V[:, 0] < im.shape[1] - 6) & (V[:, 1] < im.shape[0] - 6)
    return (np.array(X, float)[ok], V[ok].astype(float)) if ok.sum() >= 16 else None


def cmd_board(a):
    rec = CamFile(a.rec[0])
    par = cv2.aruco.DetectorParameters()
    par.markerBorderBits = a.border
    par.adaptiveThreshWinSizeMax = 45
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36H11), par)
    # which corner of a tag comes first: of the four possible answers only one makes the board flat
    fit = np.zeros(4)
    for k in np.linspace(0, len(rec) - 1, 12).astype(int):
        for turn in range(4):
            q = april_corners(rec.image(k, 0), a.rows, a.cols, a.size, a.spacing, det, turn)
            if q is not None:
                b = rays(q[1], np.array([a.focal, a.focal, 360, 270, 0, 0, 0, 0], float))
                H, _ = cv2.findHomography(q[0][:, :2], b[:, :2] / b[:, 2:], 0)
                e = cv2.perspectiveTransform(q[0][None, :, :2], H)[0] - b[:, :2] / b[:, 2:]
                fit[turn] += np.median(np.linalg.norm(e, axis=1))
    turn = int(np.argmin(fit))
    views, last = [], None
    for k in range(0, len(rec), a.every):
        q = [april_corners(rec.image(k, c), a.rows, a.cols, a.size, a.spacing, det, turn) for c in (0, 1)]
        if q[0] is None and q[1] is None:
            continue
        r = q[0] or q[1]
        key = np.r_[r[1].mean(0), np.ptp(r[1], axis=0)]
        if last is not None and np.linalg.norm(key - last) < a.differ:
            continue  # the same view again
        last = key
        views.append((k, q))
    print(f"{len(views)} different views of the board, {sum(q[0] is not None and q[1] is not None for _, q in views)} by both cameras")
    if len(views) < 10:
        raise SystemExit("too few views: is the board's size right (--rows, --cols), are the tags 36h11 with a border of 2 (--border)?")
    size = [int(x) for x in rec.image(0, 0).shape[::-1]]
    d = json.loads(Path(a.rec[0]).with_suffix(".json").read_text()) if Path(a.rec[0]).with_suffix(".json").exists() else {}
    d["cams"] = [{"K": [a.focal, a.focal, size[0] / 2, size[1] / 2], "D": [0, 0, 0, 0], "size": size}] * 2
    d.setdefault("T_cam0_imu", np.eye(4).ravel().tolist())
    d["T_cam1_cam0"] = np.eye(4).ravel().tolist()
    cal = Calib(d)
    G = [Board([None if q is None else q[0] for q in v], [None if q is None else q[1] for q in v]) for _, v in views]
    train, test = [g for i, g in enumerate(G) if i % 4], G[::4]
    # one camera at a time, then the pair: the median of the views' own answers starts the rotation and translation between them
    for c, S in ((0, C0), (1, C1)):
        g = [Board([v.X[c] if c == 0 else None, v.X[c] if c else None], [v.uv[c] if c == 0 else None, v.uv[c] if c else None]) for v in train if v.uv[c] is not None]
        for v in g:
            v.start(cal)
        free = np.zeros(NG, bool)
        free[S] = True
        P = Problem(cal, g, free, np.full(NG, np.inf))
        cal = P.solve(40, a.verbose)
        e = np.concatenate([np.linalg.norm(v.lin(cal)[0].reshape(-1, 2) * v.sigma, axis=1) for v in g])
        print(f"camera {c}: {len(g)} views, error {np.median(e):.3f} px, K {np.round(cal.c[c][:4], 2).tolist()}, D {np.round(cal.c[c][4:], 4).tolist()}")
    rel = []
    for v in train:
        if v.uv[0] is not None and v.uv[1] is not None:
            o = []
            for c in (0, 1):
                b = Board([v.X[0], None], [v.uv[0], None]) if c == 0 else Board([v.X[1], None], [v.uv[1], None])
                k = Calib(cal.d)
                k.c = [cal.c[c], cal.c[c]]
                b.start(k)
                o.append((b.R, b.t))
            R = o[1][0] @ o[0][0].T
            rel.append(np.r_[Log(R), o[1][1] - R @ o[0][1]])
    m = np.median(rel, 0)
    cal.R10, cal.t10 = Exp(m[:3]), m[3:]
    for g in train:
        g.start(cal)
    free = np.zeros(NG, bool)
    free[0:22] = True
    P = Problem(cal, train, free, np.full(NG, np.inf))
    cal = P.solve(40, a.verbose)
    px = lambda c, g: np.concatenate([np.linalg.norm(v.lin(c)[0].reshape(-1, 2) * v.sigma, axis=1) for v in g])  # noqa: E731

    def held_out(c):
        for g in test:
            g.start(c)
        return px(c, test)

    e, h = px(cal, train), held_out(cal)
    print(f"both: error {np.median(e):.3f} px on the {len(train)} views used, {np.median(h):.3f} px on {len(test)} others (95 %: {np.percentile(h, 95):.2f})")
    print(f"  K0 {np.round(cal.c[0][:4], 3).tolist()} D0 {np.round(cal.c[0][4:], 5).tolist()}\n  K1 {np.round(cal.c[1][:4], 3).tolist()} D1 {np.round(cal.c[1][4:], 5).tolist()}")
    print(f"  rotation 1<-0 {np.degrees(Log(cal.R10)).round(4).tolist()} deg +- {np.degrees(P.sigma[R10]).round(4).tolist()}, translation {(1e3 * cal.t10).round(3).tolist()} mm +- {(1e3 * P.sigma[T10]).round(3).tolist()}")
    if a.compare:
        import yaml

        C = yaml.safe_load(Path(a.compare).read_text())
        o = Calib(d)
        o.c = [np.r_[C[f"cam{i}"]["intrinsics"], C[f"cam{i}"]["distortion_coeffs"]].astype(float) for i in (0, 1)]
        T = np.array(C["cam1"]["T_cn_cnm1"], float)
        o.R10, o.t10 = Exp(Log(T[:3, :3])), T[:3, 3]
        h2 = held_out(o)
        yy, xx = np.mgrid[20:size[1] - 20:40, 20:size[0] - 20:40]
        g = np.c_[xx.ravel(), yy.ravel()].astype(float)
        dv = [np.degrees(np.arccos(np.clip((rays(g, cal.c[i]) * rays(g, o.c[i])).sum(1), -1, 1))) * np.pi / 180 * cal.c[i][0] for i in (0, 1)]
        print(f"compared with {Path(a.compare).name}: its error on the same {len(test)} views {np.median(h2):.3f} px; a pixel's ray differs by {np.median(dv[0]):.2f} / {np.median(dv[1]):.2f} px (camera 0 / 1; worst {max(map(np.max, dv)):.2f});"
              f" rotation between the cameras by {np.degrees(Log(cal.R10 @ o.R10.T)).round(3).tolist()} deg, baseline by {1e3 * (np.linalg.norm(cal.t10) - np.linalg.norm(o.t10)):+.2f} mm")
    save(a, cal)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    for n in ("check", "refine", "board"):
        p = sp.add_parser(n)
        p.add_argument("rec", nargs="+"), p.add_argument("--json"), p.add_argument("--lidar"), p.add_argument("--windows", type=int, default=40), p.add_argument("--write")
        p.add_argument("--plant", type=float, nargs=5), p.add_argument("--iterations", type=int, default=25), p.add_argument("--verbose", action="store_true")
        if n == "refine":
            p.add_argument("--hold", nargs="*", default=[], help="numbers that stay, e.g. t10 cam0 cam1.fx gyro_scale")
            p.add_argument("--baseline-sigma", type=float, default=0.05, help="mm: how well the translation between the cameras is known")
        if n == "board":
            p.add_argument("--rows", type=int, default=6), p.add_argument("--cols", type=int, default=6), p.add_argument("--size", type=float, default=0.088)
            p.add_argument("--spacing", type=float, default=0.3, help="gap between tags, as a share of their size"), p.add_argument("--border", type=int, default=2)
            p.add_argument("--every", type=int, default=5), p.add_argument("--differ", type=float, default=25.0, help="pixels a view must differ from the last"), p.add_argument("--focal", type=float, default=300.0)
            p.add_argument("--compare", help="a Kalibr camchain")
    a = ap.parse_args(argv)
    {"check": cmd_check, "refine": cmd_refine, "board": cmd_board}[a.cmd](a)


if __name__ == "__main__":
    main()
