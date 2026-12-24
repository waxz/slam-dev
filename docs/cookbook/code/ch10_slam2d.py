"""Chapter 10: a complete 2-D graph SLAM on a real robot log (Intel Research Lab, 2001). Odometry -> scan-to-map matching ->
loop closure -> sparse pose graph -> occupancy grid.

    python ch10_slam2d.py /mnt/disk-1/datasets/freiburg/intel [--scans N] [--fig out.png]

DATA/data.npz: t (n), scans (n, 180) ranges in metres, angles (180), odom (n, 3) x y yaw. DATA/relations/*.relations: true relative poses
(Kuemmerle et al. 2009), used for scoring only."""
import argparse
import time
from pathlib import Path

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spl
from scipy.spatial import cKDTree


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def mul(a, b):
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([a[..., 0] + c * b[..., 0] - s * b[..., 1], a[..., 1] + s * b[..., 0] + c * b[..., 1], wrap(a[..., 2] + b[..., 2])], -1)


def rel(a, b):
    """a^-1 b"""
    d, c, s = b - a, np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1], wrap(d[..., 2])], -1)


def move(x, P):
    c, s = np.cos(x[2]), np.sin(x[2])
    return P @ np.array([[c, s], [-s, c]]) + x[:2]


def scan_points(r, ang, rmax=20.0):
    """End points and wall normals. A normal needs both neighbours on the same surface."""
    r = np.where(np.isfinite(r), r, 0)
    P = r[:, None] * np.c_[np.cos(ang), np.sin(ang)]
    ok = (r > 0.1) & (r < rmax)
    a, b = np.roll(P, 1, 0), np.roll(P, -1, 0)
    near = 0.1 + 0.08 * r
    good = ok & np.roll(ok, 1) & np.roll(ok, -1) & (np.linalg.norm(P - a, axis=1) < near) & (np.linalg.norm(P - b, axis=1) < near)
    good[[0, -1]] = False
    d = b - a
    N = np.c_[-d[:, 1], d[:, 0]] / np.maximum(np.linalg.norm(d, axis=1), 1e-9)[:, None]
    N *= -np.sign((N * P).sum(1))[:, None]  # towards the sensor: the two sides of a wall do not match
    return P[good], N[good]


def match(x, P, N, M, prior=(0.3, 0.3, 0.2), gates=(0.5, 0.3, 0.15), kernel=0.05):
    """Point-to-line ICP against the map M = (tree, points, normals) from the guess x, with a weak prior on the guess."""
    tree, Q, L = M
    x0, Wp = x.copy(), 1 / np.square(prior)
    for g in np.repeat(gates, 6):
        p, n = move(x, P), move(np.r_[0, 0, x[2]], N)
        d, j = tree.query(p, distance_upper_bound=g)
        ok = np.isfinite(d)
        ok[ok] &= (n[ok] * L[j[ok]]).sum(1) > 0.7
        if ok.sum() < 20:
            return x, 0.0, None
        l, q = L[j[ok]], p[ok] - x[:2]
        r = ((p[ok] - Q[j[ok]]) * l).sum(1)
        J = np.c_[l, l[:, 1] * q[:, 0] - l[:, 0] * q[:, 1]]
        w = 1 / (1 + (r / kernel) ** 2) / 0.03**2
        H, b = J.T @ (w[:, None] * J) + np.diag(Wp), J.T @ (w * r) + Wp * np.r_[x[:2] - x0[:2], wrap(x[2] - x0[2])]
        dx = -np.linalg.solve(H, b)
        x = np.r_[x[:2] + dx[:2], wrap(x[2] + dx[2])]
        if np.abs(dx).max() < 1e-5 and g == gates[-1]:
            break
    return x, (np.abs(r) < 0.1).sum() / len(P), H


def local_map(X, clouds, ks, cell=0.04):
    Q, L = np.concatenate([move(X[k], clouds[k][0]) for k in ks]), np.concatenate([move(np.r_[0, 0, X[k][2]], clouds[k][1]) for k in ks])
    _, i = np.unique(np.floor(Q / cell).astype(int), axis=0, return_index=True)
    return cKDTree(Q[i]), Q[i], L[i]


def pose_graph(X, E, kernel=9.0, iters=20):
    """E: (i, j, z, information, is_loop). Right-hand frame of i; the first pose is fixed; Cauchy weights on loops."""
    X, n = X.copy(), len(X)
    I, J, Z = np.array([e[0] for e in E]), np.array([e[1] for e in E]), np.array([e[2] for e in E])
    W, loop = np.array([e[3] for e in E]), np.array([e[4] for e in E])
    for _ in range(iters):
        r = rel(X[I], X[J]) - Z
        r[:, 2] = wrap(r[:, 2])
        c, s, d = np.cos(X[I, 2]), np.sin(X[I, 2]), X[J] - X[I]
        A, B, o, m = np.zeros((len(E), 3, 3)), np.zeros((len(E), 3, 3)), np.ones(len(E)), len(E)
        B[:, 0, 0], B[:, 0, 1], B[:, 1, 0], B[:, 1, 1], B[:, 2, 2] = c, s, -s, c, o
        A[:, :2, :2], A[:, 2, 2] = -B[:, :2, :2], -o
        A[:, 0, 2], A[:, 1, 2] = -s * d[:, 0] + c * d[:, 1], -c * d[:, 0] - s * d[:, 1]
        w = np.where(loop, 1 / (1 + np.einsum("ni,nij,nj->n", r, W, r) / kernel), 1)[:, None, None] * W
        rows, cols, vals, g = [], [], [], np.zeros(3 * n)
        for a, Ja in ((I, A), (J, B)):
            np.add.at(g, (3 * a[:, None] + np.arange(3)), np.einsum("nki,nkl,nl->ni", Ja, w, r))
            for b, Jb in ((I, A), (J, B)):
                rows.append(np.repeat(3 * a[:, None] + np.arange(3), 3, 1).ravel()), cols.append(np.tile(3 * b[:, None] + np.arange(3), 3).ravel())
                vals.append(np.einsum("nki,nkl,nlj->nij", Ja, w, Jb).ravel())
        H = sp.csc_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(3 * n, 3 * n))[3:, 3:]
        dx = np.r_[np.zeros(3), spl.spsolve(H, -g[3:])].reshape(n, 3)
        X += dx
        X[:, 2] = wrap(X[:, 2])
        if np.abs(dx).max() < 1e-5:
            break
    return X


def slam(scans, ang, odom, step=(0.3, 0.2), window=30, loops=True, log=print):
    """Returns the keyframes' scan numbers and poses, before and after loop closure, and the number of loops."""
    X, F, clouds, E, kf, path, n_loops, since, last = [], [], [], [], [], [0.0], 0, 0, None
    for i in range(len(scans)):
        if kf:
            u = rel(odom[kf[-1]], odom[i])
            if np.hypot(*u[:2]) < step[0] and abs(u[2]) < step[1]:
                continue
            guess = mul(X[-1], u)
        P, N = scan_points(scans[i], ang)
        if not kf:
            X.append(np.zeros(3)), F.append(np.zeros(3))
        else:
            x, fit, H = match(guess, P, N, local_map(X, clouds, range(max(0, len(X) - window), len(X))))
            if fit < 0.4:
                x, H = guess, None  # nothing to hold on to: trust the wheels
            z = rel(X[-1], x)
            E.append((len(X) - 1, len(X), z, np.diag(1 / np.square([0.02, 0.02, 0.005] if H is not None else [0.1, 0.1, 0.05])), False))
            F.append(mul(F[-1], z)), X.append(x), path.append(path[-1] + np.hypot(*z[:2]))
        kf.append(i), clouds.append((P, N))
        k, since = len(X) - 1, since + 1
        if not loops or k % 3:
            continue
        A = np.array(X)
        c = np.where((np.hypot(*(A[:, :2] - A[k, :2]).T) < 4) & (path[-1] - np.array(path) > 15))[0]
        if not len(c):
            continue
        j = c[np.argmin(np.hypot(*(A[c, :2] - A[k, :2]).T))]
        M = local_map(X, clouds, range(max(0, j - 8), min(j + 9, k - window)))
        if len(M[1]) < 50:
            continue
        x, fit, H = match(X[k], P, N, M, prior=(2, 2, .5), gates=(1.5, .8, .4, .2))
        if fit < 0.6 or H is None:
            continue
        lam = np.linalg.eigvalsh(H[:2, :2])
        if lam[0] < 0.05 * lam[1]:  # a corridor: the match can slide
            continue
        E.append((j, k, rel(X[j], x), np.diag(1 / np.square([0.05, 0.05, 0.01])), True))
        n_loops += 1
        if since > 20:
            X, since = list(pose_graph(np.array(X), E)), 0
    return np.array(kf), np.array(F), pose_graph(np.array(X), E) if loops else np.array(X), n_loops, clouds


def dense(kf, X, odom):
    """Every scan's pose: odometry from the keyframe before it."""
    k = np.searchsorted(kf, np.arange(len(odom)), side="right") - 1
    return mul(X[k], rel(odom[kf[k]], odom))


def score(t, X, data, tol=0.02):
    f = sorted(Path(data).glob("relations/*.relations")) if (Path(data) / "relations").is_dir() else [Path(data) / "relations"]
    R = np.loadtxt(f[0])
    i, j = (np.clip(np.searchsorted(t, R[:, c]), 1, len(t) - 1) for c in (0, 1))
    i, j = i - (R[:, 0] - t[i - 1] < t[i] - R[:, 0]), j - (R[:, 1] - t[j - 1] < t[j] - R[:, 1])
    ok = (np.abs(t[i] - R[:, 0]) < tol) & (np.abs(t[j] - R[:, 1]) < tol)
    d = rel(X[i[ok]], X[j[ok]]) - R[ok][:, [2, 3, 7]]
    return np.hypot(d[:, 0], d[:, 1]).mean(), np.rad2deg(np.abs(wrap(d[:, 2]))).mean(), ok.sum()


def grid(X, scans, ang, res=0.05, rmax=20.0):
    """Occupancy grid: log odds, -0.4 along each beam, +0.85 at its end."""
    lo = X[:, :2].min(0) - rmax * .6
    G = np.zeros(np.ceil((X[:, :2].max(0) + rmax * .6 - lo) / res).astype(int))
    for x, r in zip(X, scans):
        ok = (r > .1) & (r < rmax)
        u = np.c_[np.cos(ang[ok] + x[2]), np.sin(ang[ok] + x[2])]
        s = np.arange(0, rmax, res)
        f = s[None] < r[ok][:, None] - res
        c = ((x[:2] - lo + s[:, None] * u[:, None])[f] / res).astype(int)
        e = ((x[:2] - lo + r[ok][:, None] * u) / res).astype(int)
        for q, v in ((c, -.4), (e, .85)):
            q = np.unique(q[((q >= 0) & (q < G.shape)).all(1)], axis=0)
            G[q[:, 0], q[:, 1]] = np.clip(G[q[:, 0], q[:, 1]] + v, -5, 5)
    return 1 - 1 / (1 + np.exp(G))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("data"), ap.add_argument("--scans", type=int, default=0), ap.add_argument("--fig")
    a = ap.parse_args()
    d = np.load(Path(a.data) / "data.npz")
    n = a.scans or len(d["t"])
    t, scans, ang, odom = d["t"][:n], d["scans"][:n].astype(float), d["angles"], d["odom"][:n]
    t0 = time.time()
    kf, F, X, nl, _ = slam(scans, ang, odom)
    print(f"{n} scans, {len(kf)} keyframes, {nl} loops, {time.time() - t0:.0f} s for {t[-1] - t[0]:.0f} s of data")
    R = {"wheel odometry": odom, "scan matching": dense(kf, F, odom), "with loop closure": dense(kf, X, odom)}
    for k, x in R.items():
        e = score(t, x, a.data)
        print(f"  {k:18s} {e[0] * 100:7.1f} cm  {e[1]:6.2f} deg   ({e[2]} relations)")
    if a.fig:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 3, figsize=(15, 5.4))
        for q, (k, x) in zip(ax, R.items()):
            q.imshow(1 - grid(x[kf], scans[kf], ang, .1).T, cmap="gray", origin="lower", vmin=0, vmax=1)
            q.set_title(k), q.axis("off")
        fig.tight_layout(), fig.savefig(a.fig, dpi=90)
