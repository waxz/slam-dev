"""Chapters 15 and 16: two views (8-point, RANSAC, triangulation), PnP, and bundle adjustment with the Schur complement."""
import numpy as np

from lie import Exp, Exp6, Log, apply, hat, inv, numeric_jacobian, pose, umeyama

K = np.array([[500, 0, 320], [0, 500, 240], [0, 0, 1.0]])


def project(T_cw, X):
    """Pinhole: world points -> pixels, depth."""
    p = apply(T_cw, X)
    return p[:, :2] / p[:, 2:] * [K[0, 0], K[1, 1]] + K[:2, 2], p[:, 2]


def rays(u):
    return np.c_[(u - K[:2, 2]) / [K[0, 0], K[1, 1]], np.ones(len(u))]


def essential(x1, x2):
    """Eight-point: x2^T E x1 = 0 on normalised coordinates, projected on the essential manifold."""
    A = np.einsum("ni,nj->nij", x2, x1).reshape(-1, 9)
    U, _, Vt = np.linalg.svd(np.linalg.svd(A)[2][-1].reshape(3, 3))
    return U @ np.diag([1, 1, 0]) @ Vt


def sampson(E, x1, x2):
    a, b = x1 @ E.T, x2 @ E
    return (x2 * a).sum(1) ** 2 / (a[:, 0] ** 2 + a[:, 1] ** 2 + b[:, 0] ** 2 + b[:, 1] ** 2)


def triangulate(P1, P2, x1, x2):
    """Linear (DLT), one point per row."""
    X = []
    for a, b in zip(x1, x2):
        A = np.stack([a[0] * P1[2] - P1[0], a[1] * P1[2] - P1[1], b[0] * P2[2] - P2[0], b[1] * P2[2] - P2[1]])
        h = np.linalg.svd(A)[2][-1]
        X.append(h[:3] / h[3])
    return np.array(X)


def two_view(u1, u2, rng, iters=4000, px=1.5):
    """RANSAC on the 8-point algorithm; the pose with the most points in front of both cameras. t has length 1."""
    x1, x2, th = rays(u1), rays(u2), (px / K[0, 0]) ** 2
    x1, x2, th = rays(u1), rays(u2), (px / K[0, 0]) ** 2
    i = np.argsort(rng.random((iters, len(u1))), 1)[:, :8]
    V = np.linalg.svd(np.einsum("sni,snj->snij", x2[i], x1[i]).reshape(iters, 8, 9))[2][:, -1].reshape(iters, 3, 3)
    count = np.array([(sampson(E, x1, x2) < th).sum() for E in V])
    best = np.zeros(len(u1), bool)
    for s in np.argsort(-count)[:10]:  # local optimisation: refit the best few on all their inliers
        ok = sampson(V[s], x1, x2) < th
        for _ in range(5):
            if ok.sum() >= 8:
                ok = sampson(essential(x1[ok], x2[ok]), x1, x2) < th
        best = ok if ok.sum() > best.sum() else best
    U, _, Vt = np.linalg.svd(essential(x1[best], x2[best]))
    U, Vt = U * np.sign(np.linalg.det(U)), Vt * np.sign(np.linalg.det(Vt))
    W = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
    out = []
    for R in (U @ W @ Vt, U @ W.T @ Vt):
        for t in (U[:, 2], -U[:, 2]):
            X = triangulate(np.eye(4)[:3], pose(R, t)[:3], x1[best], x2[best])
            out.append(((X[:, 2] > 0) & (apply(pose(R, t), X)[:, 2] > 0)).sum())
            if out[-1] == max(out):
                T, Xb = pose(R, t), X
    return T, best, Xb


def reproj(T, X, u):
    """Residual and Jacobians for T <- T Exp(xi) (T = T_cw) and for the point."""
    p = apply(T, X)
    f, z = K[0, 0], p[:, 2]
    r = np.c_[p[:, 0] / z, p[:, 1] / z] * f + K[:2, 2] - u
    D = np.zeros((len(X), 2, 3))
    D[:, 0, 0] = D[:, 1, 1] = f / z
    D[:, 0, 2], D[:, 1, 2] = -f * p[:, 0] / z**2, -f * p[:, 1] / z**2
    JX = D @ T[:3, :3]
    S = np.stack([hat(x) for x in X])
    return r, np.concatenate([JX, -JX @ S], 2), JX


def bundle(Ts, X, obs, iters=15, lam=1e-4, huber=2.0):
    """obs: list of (camera, point indices, pixels). Cameras 0 and 1 are fixed (gauge and scale). Points are eliminated."""
    Ts, X, n, m = [T.copy() for T in Ts], X.copy(), len(Ts), len(X)
    hist = []
    for _ in range(iters):
        Hcc, bc = np.zeros((6 * n, 6 * n)), np.zeros(6 * n)
        Hpp, bp, Hcp, cost = np.tile(1e-9 * np.eye(3), (m, 1, 1)), np.zeros((m, 3)), np.zeros((6 * n, m, 3)), 0
        for c, i, u in obs:
            r, Jc, Jp = reproj(Ts[c], X[i], u)
            e = np.linalg.norm(r, axis=1)
            w = np.where(e < huber, 1, huber / np.maximum(e, 1e-9))[:, None, None]
            cost += (w[:, 0] * r**2).sum()
            s = slice(6 * c, 6 * c + 6)
            Hcc[s, s] += (np.swapaxes(Jc, 1, 2) @ (w * Jc)).sum(0)
            bc[s] += np.einsum("nji,nj->i", w * Jc, r)
            np.add.at(Hpp, i, np.swapaxes(Jp, 1, 2) @ (w * Jp))
            np.add.at(bp, i, np.einsum("nji,nj->ni", w * Jp, r))
            Hcp[s, i] += np.swapaxes(np.swapaxes(Jc, 1, 2) @ (w * Jp), 0, 1)
        hist.append(cost)
        Hpi = np.linalg.inv(Hpp * (1 + lam * np.eye(3)))
        Y = np.einsum("aij,ijk->aik", Hcp, Hpi)
        S = Hcc - np.einsum("aik,bik->ab", Y, Hcp) + lam * np.diag(np.diag(Hcc))  # the Schur complement
        g = bc - np.einsum("aik,ik->a", Y, bp)
        dc = np.zeros(6 * n)
        dc[12:] = -np.linalg.solve(S[12:, 12:], g[12:])
        dp = -np.einsum("nij,nj->ni", Hpi, bp + np.einsum("aik,a->ik", Hcp, dc))
        Ts, X = [T @ Exp6(dc[6 * k:6 * k + 6]) for k, T in enumerate(Ts)], X + dp
    return Ts, X, hist


def pnp(X, u, T, iters=10):
    """Pose from known points: motion-only bundle adjustment with a Huber weight."""
    for _ in range(iters):
        r, J, _ = reproj(T, X, u)
        w = np.minimum(1, 2 / np.maximum(np.linalg.norm(r, axis=1), 1e-9))[:, None, None]
        T = T @ Exp6(-np.linalg.solve((np.swapaxes(J, 1, 2) @ (w * J)).sum(0), np.einsum("nji,nj->i", w * J, r)))
    return T


if __name__ == "__main__":
    rng = np.random.default_rng(0)
    X = np.c_[rng.uniform(-6, 14, 400), rng.uniform(-3, 3, 400), rng.uniform(4, 12, 400)]
    cams = [pose(Exp(np.array([0, .03 * k, 0])), [.5 * k, .05 * np.sin(k), 0]) for k in range(16)]
    Tcw = [inv(T) for T in cams]
    J = reproj(Tcw[3], X[:1], np.zeros((1, 2)))[1][0]
    assert np.allclose(J, numeric_jacobian(lambda T: reproj(T, X[:1], np.zeros((1, 2)))[0][0], Tcw[3], lambda T, d: T @ Exp6(d), 6), atol=1e-3)
    obs = []
    for c, T in enumerate(Tcw):
        u, z = project(T, X)
        i = np.where((z > .5) & (u[:, 0] > 0) & (u[:, 0] < 640) & (u[:, 1] > 0) & (u[:, 1] < 480))[0]
        obs.append((c, i, u[i] + rng.normal(0, .5, (len(i), 2))))
    # two views with 25 % wrong matches
    com, a, b = np.intersect1d(obs[0][1], obs[2][1], return_indices=True)
    u1, u2 = obs[0][2][a].copy(), obs[2][2][b].copy()
    bad = rng.random(len(com)) < .25
    u2[bad] = rng.uniform([0, 0], [640, 480], (bad.sum(), 2))
    T, inl, _ = two_view(u1, u2, rng)
    tt = Tcw[2][:3, 3] / np.linalg.norm(Tcw[2][:3, 3])
    ang = np.rad2deg(np.arccos(np.clip(T[:3, 3] @ tt, -1, 1)))
    print(f"two views: {len(com)} matches, {bad.sum()} wrong; inliers {inl.sum()}, wrong ones kept {(inl & bad).sum()}; "
          f"rotation off by {np.rad2deg(np.linalg.norm(Log(T[:3, :3].T @ Tcw[2][:3, :3]))):.2f} deg, direction by {ang:.1f} deg; the length is unknown")
    # bundle adjustment from a disturbed start
    T0 = [T if k < 2 else T @ Exp6(rng.normal(size=6) * [.08, .08, .08, .01, .01, .01]) for k, T in enumerate(Tcw)]
    X0 = X + rng.normal(0, .15, X.shape)
    Tb, Xb, h = bundle(T0, X0, obs)
    seen = np.unique(np.concatenate([o[1] for o in obs]))
    pos = lambda Ts: np.sqrt(np.mean([np.sum((inv(A)[:3, 3] - B[:3, 3]) ** 2) for A, B in zip(Ts, cams)]))
    N = sum(len(o[1]) for o in obs)
    print(f"bundle adjustment: {len(Tb)} cameras, {len(seen)} points, {N} observations; rms residual {np.sqrt(h[0] / N):.1f} -> {np.sqrt(h[-1] / N):.2f} px, "
          f"camera error {pos(T0) * 100:.1f} -> {pos(Tb) * 100:.1f} cm")
    c, i, u = obs[9]
    P = pnp(X[i], u, Tcw[9] @ Exp6(np.array([.2, -.1, .2, .05, -.04, .03])))
    print(f"PnP on {len(i)} known points: {np.linalg.norm(inv(P)[:3, 3] - cams[9][:3, 3]) * 1e3:.1f} mm")
    assert pos(Tb) < .3 * pos(T0) and ang < 3
