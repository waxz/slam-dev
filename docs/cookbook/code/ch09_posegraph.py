"""Chapter 9: a sparse SE(3) pose graph with robust loops, on a simulated building with drift and a false loop closure."""
import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spl

from lie import Ad, Exp6, Jr_inv, Log6, hat, inv, pose, Exp


def edge(Ti, Tj, Z):
    """r = Log(Z^-1 Ti^-1 Tj) (rho, phi) and its Jacobians for right perturbations of Ti and Tj."""
    r = Log6(inv(Z) @ inv(Ti) @ Tj)
    J = jr6_inv(r)
    return r, -J @ Ad(inv(Tj) @ Ti), J


def jr6_inv(xi):
    """Inverse right Jacobian of SE(3), to second order in xi: enough near a solution (residuals are small)."""
    a = np.zeros((6, 6))
    a[:3, :3] = a[3:, 3:] = hat(xi[3:])
    a[:3, 3:] = hat(xi[:3])
    return np.eye(6) + 0.5 * a + a @ a / 12


def optimise(X, edges, iters=30, kernel=None, robust=()):
    """edges: (i, j, Z, sigma6). Pose 0 is fixed. robust: indices of the edges that get the kernel's weight."""
    X, n = [x.copy() for x in X], len(X)
    robust, lam, last = set(robust), 1e-6, np.inf
    for _ in range(iters):
        R, C, V, b, cost = [], [], [], np.zeros(6 * n), 0.0
        for k, (i, j, Z, s) in enumerate(edges):
            r, Ji, Jj = edge(X[i], X[j], Z)
            r, Ji, Jj = r / s, Ji / s[:, None], Jj / s[:, None]
            w = kernel(r @ r) if kernel and k in robust else 1.0
            cost += w * (r @ r)
            for a, A in ((i, Ji), (j, Jj)):
                b[6 * a:6 * a + 6] += w * A.T @ r
                for c, B in ((i, Ji), (j, Jj)):
                    rr, cc = np.meshgrid(np.arange(6 * a, 6 * a + 6), np.arange(6 * c, 6 * c + 6), indexing="ij")
                    R.append(rr.ravel()), C.append(cc.ravel()), V.append((w * A.T @ B).ravel())
        H = sp.csc_matrix((np.concatenate(V), (np.concatenate(R), np.concatenate(C))), shape=(6 * n, 6 * n))[6:, 6:]
        d = np.r_[np.zeros(6), spl.spsolve(H + lam * sp.eye(6 * n - 6), -b[6:])].reshape(n, 6)
        X = [x @ Exp6(e) for x, e in zip(X, d)]
        if np.abs(d).max() < 1e-7 or abs(last - cost) < 1e-9 * cost:
            break
        last = cost
    return X, H


def building(seed=0, laps=2, n=60):
    """Two laps of a 20 x 10 m corridor with a slow climb; odometry with a small heading bias."""
    rng = np.random.default_rng(seed)
    s = np.linspace(0, laps, laps * n, endpoint=False) % 1.0 * 60
    T = []
    for d in s:
        if d < 20: p, y = (d, 0), 0
        elif d < 30: p, y = (20, d - 20), np.pi / 2
        elif d < 50: p, y = (50 - d, 10), np.pi
        else: p, y = (0, 60 - d), -np.pi / 2
        T.append(pose(Exp(np.array([0, 0, y])), (*p, 0.0)))
    so, sl = np.array([.03, .03, .03, .002, .002, .004]), np.array([.05, .05, .05, .01, .01, .01])
    E = [(k, k + 1, inv(T[k]) @ T[k + 1] @ Exp6(rng.normal(size=6) * so + [0, 0, 0, 0, 0, .002]), so) for k in range(len(T) - 1)]
    loops = [(k, k + n, inv(T[k]) @ T[k + n] @ Exp6(rng.normal(size=6) * sl), sl) for k in range(0, n, 6)]
    X = [T[0]]
    for e in E:
        X.append(X[-1] @ e[2])
    return T, X, E, loops


def ate(X, T):
    return np.sqrt(np.mean([np.sum((x[:3, 3] - t[:3, 3]) ** 2) for x, t in zip(X, T)]))


if __name__ == "__main__":
    from lie import numeric_jacobian
    rng = np.random.default_rng(3)
    A, B, Z = Exp6(rng.normal(size=6)), Exp6(rng.normal(size=6)), None
    Z = inv(A) @ B @ Exp6(0.02 * rng.normal(size=6))
    r, Ja, Jb = edge(A, B, Z)
    ret = lambda x, d: x @ Exp6(d)
    assert np.allclose(Ja, numeric_jacobian(lambda x: edge(x, B, Z)[0], A, ret, 6), atol=1e-4)
    assert np.allclose(Jb, numeric_jacobian(lambda x: edge(A, x, Z)[0], B, ret, 6), atol=1e-4)
    T, X, E, L = building()
    print(f"odometry {ate(X, T):.2f} m, end drift {np.linalg.norm(X[-1][:3, 3] - T[-1][:3, 3]):.2f} m")
    G, H = optimise(X, E + L)
    print(f"with {len(L)} loops {ate(G, T):.3f} m; the information matrix is {100 * H.nnz / np.prod(H.shape):.1f} % filled")
    bad = [(5, 95, pose(t=(0.0, 0, 0)), L[0][3])]  # perceptual aliasing: two corridors that look the same
    F, _ = optimise(X, E + L + bad)
    k = range(len(E), len(E) + len(L) + 1)
    R, _ = optimise(G, E + L + bad, kernel=lambda e2: 1 / (1 + e2 / 22.5) ** 2, robust=k)  # chi2(6) at 99.9 %
    print(f"one false loop: least squares {ate(F, T):.3f} m, robust kernel (from the verified solution) {ate(R, T):.3f} m")
    assert ate(G, T) < 0.3 * ate(X, T) and ate(R, T) < 1.2 * ate(G, T) < ate(F, T)
