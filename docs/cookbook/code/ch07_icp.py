"""Chapters 7 and 11: ICP, point to point and point to plane, 3-D, with robust weights, a degeneracy measure, and a local map."""
import numpy as np
from scipy.spatial import cKDTree

from lie import Exp, Exp6, Log, apply, hat, inv, pose, umeyama


def voxel(P, s):
    """Centroid of the points of each voxel."""
    _, k = np.unique(np.floor(P / s).astype(np.int64), axis=0, return_inverse=True)
    k = k.ravel()
    n = np.bincount(k)
    return np.stack([np.bincount(k, P[:, c]) / n for c in range(3)], 1)


def normals(P, k=10):
    """Smallest eigenvector of each point's neighbourhood, and planarity 1 - l0 / l1 (l0 <= l1 <= l2)."""
    _, i = cKDTree(P).query(P, k=k)
    Q = P[i] - P[i].mean(1, keepdims=True)
    l, V = np.linalg.eigh(np.einsum("nki,nkj->nij", Q, Q) / k)
    return V[:, :, 0], 1 - l[:, 0] / np.maximum(l[:, 1], 1e-12)


def icp(src, tgt, T0=np.eye(4), nrm=None, gate=1.0, iters=50, kernel=0.1, tol=1e-6):
    """Point to plane when `nrm` (target normals) is given, else point to point. Returns T, the information matrix, steps."""
    T, tree = T0.copy(), cKDTree(tgt)
    H = np.zeros((6, 6))
    for it in range(1, iters + 1):
        p = apply(T, src)
        d, j = tree.query(p, distance_upper_bound=gate)
        ok = np.isfinite(d)
        p, s, q = p[ok], src[ok], tgt[j[ok]]
        if nrm is None:
            R, t, _ = umeyama(s, q)
            Tn = pose(R, t)
            step = np.linalg.norm(Tn[:3, 3] - T[:3, 3]) + np.linalg.norm(Log(T[:3, :3].T @ Tn[:3, :3]))
            T = Tn
        else:
            n = nrm[j[ok]]
            r = ((p - q) * n).sum(1)
            nb = n @ T[:3, :3]  # normal in the source frame; T <- T Exp(xi): dr = n^T R (rho - s x phi)
            J = np.c_[nb, np.cross(s, nb)]
            w = 1 / (1 + (r / kernel) ** 2) ** 2  # Geman-McClure
            H = J.T @ (w[:, None] * J)
            xi = -np.linalg.solve(H + 1e-9 * np.eye(6), J.T @ (w * r))
            T, step = T @ Exp6(xi), np.linalg.norm(xi)
        if step < tol:
            break
    return T, H, it


def weakest(H):
    """Share of the translation information along the weakest direction (1/3: isotropic, 0: the pose can slide), and it."""
    l, V = np.linalg.eigh(H[:3, :3])
    return l[0] / l.sum(), V[:, 0]


def room(rng, n=6000, size=(10, 6, 3), end_walls=True):
    """Points on the walls, the floor and the ceiling of a box; without end walls it is a corridor."""
    a, b, c = size
    F = [((0, 1), 2, 0, a * b), ((0, 1), 2, c, a * b), ((0, 2), 1, 0, a * c), ((0, 2), 1, b, a * c)]
    F += [((1, 2), 0, 0, b * c), ((1, 2), 0, a, b * c)] if end_walls else []
    A = sum(f[3] for f in F)
    P = []
    for ax, fix, val, area in F:
        q = np.zeros((int(n * area / A), 3))
        q[:, ax[0]], q[:, ax[1]], q[:, fix] = rng.uniform(0, size[ax[0]], len(q)), rng.uniform(0, size[ax[1]], len(q)), val
        P.append(q)
    return np.concatenate(P) - np.array(size) / 2 + rng.normal(0, 0.01, (sum(map(len, P)), 3))


if __name__ == "__main__":
    rng = np.random.default_rng(0)
    Tt = pose(Exp(np.array([.02, -.03, .12])), [.3, -.2, .1])
    tgt = room(rng)
    N, _ = normals(tgt)
    src = apply(inv(Tt), room(rng, 3000))
    for name, n in (("point to point", None), ("point to plane", N)):
        T, H, it = icp(src, tgt, nrm=n)
        e = inv(Tt) @ T
        print(f"{name}: {np.linalg.norm(e[:3, 3]) * 1e3:6.2f} mm, {np.rad2deg(np.linalg.norm(Log(e[:3, :3]))):.3f} deg after {it} iterations")
    assert np.linalg.norm(e[:3, 3]) < 0.005
    for ends in (True, False):
        tgt = room(rng, size=(40, 3, 3), end_walls=ends)
        T, H, _ = icp(apply(inv(Tt), room(rng, 3000, (40, 3, 3), ends)), tgt, nrm=normals(tgt)[0], gate=.6)
        e = inv(Tt) @ T
        s, v = weakest(H)
        print(f"40 m corridor, end walls {'seen' if ends else 'out of range'}: weakest share {s:.4f} along {np.round(np.abs(v), 2)}, error {np.abs(e[:3, 3]).round(3)} m")
