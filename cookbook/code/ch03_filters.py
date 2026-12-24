"""Chapters 3 and 6: Bayes filter on a corridor, a Kalman filter, a particle filter, and EKF-SLAM with a consistency test."""
import numpy as np


def corridor():
    """Discrete Bayes filter: a robot in a 10-cell ring with doors at 0, 1 and 4."""
    door = np.zeros(10)
    door[[0, 1, 4]] = 1
    b = np.full(10, 0.1)
    out = []
    for move, z in ((0, 1), (1, 1), (3, 1)):  # sees a door; moves 1, sees a door; moves 3, sees a door
        b = 0.8 * np.roll(b, move) + 0.1 * np.roll(b, move - 1) + 0.1 * np.roll(b, move + 1)  # predict
        b *= np.where(door == z, 0.9, 0.1)  # correct
        b /= b.sum()
        out.append(b.copy())
    return out


def kalman(n=200, seed=0):
    """Constant velocity, position measured. Returns rmse of the measurements and of the filter, and the mean NEES."""
    rng = np.random.default_rng(seed)
    dt, q, r = 0.1, 0.5, 0.3
    F, H = np.array([[1, dt], [0, 1]]), np.array([[1.0, 0]])
    Q = q**2 * np.array([[dt**4 / 4, dt**3 / 2], [dt**3 / 2, dt**2]])
    x, xh, P = np.array([0, 1.0]), np.zeros(2), np.diag([1.0, 4.0])
    em, ef, nees = [], [], []
    for _ in range(n):
        x = F @ x + np.array([dt**2 / 2, dt]) * rng.normal(0, q)
        z = x[0] + rng.normal(0, r)
        xh, P = F @ xh, F @ P @ F.T + Q
        S = H @ P @ H.T + r**2
        K = P @ H.T / S
        xh = xh + (K * (z - H @ xh)).ravel()
        P = (np.eye(2) - K @ H) @ P
        em.append(z - x[0]), ef.append(xh[0] - x[0])
        nees.append((xh - x) @ np.linalg.solve(P, xh - x))
    return np.std(em), np.sqrt(np.mean(np.square(ef))), np.mean(nees)


def particle(n=2000, seed=0):
    """Global localization by range to three beacons: starts with no idea where it is."""
    rng = np.random.default_rng(seed)
    B = np.array([[0, 0], [10, 0], [3, 8.0]])
    x = np.array([2.0, 2.0, 0.3])
    p = np.c_[rng.uniform(0, 10, (n, 2)), rng.uniform(-np.pi, np.pi, n)]
    err = []
    for _ in range(40):
        v, w = 0.2, 0.05
        x = x + [v * np.cos(x[2]), v * np.sin(x[2]), w]
        pv, pw = v + rng.normal(0, 0.03, n), w + rng.normal(0, 0.02, n)
        p += np.c_[pv * np.cos(p[:, 2]), pv * np.sin(p[:, 2]), pw]
        z = np.linalg.norm(B - x[:2], axis=1) + rng.normal(0, 0.1, 3)
        d = np.linalg.norm(p[:, None, :2] - B, axis=2)
        logw = -0.5 * (((d - z) / 0.2) ** 2).sum(1)
        w_ = np.exp(logw - logw.max())
        w_ /= w_.sum()
        err.append(np.linalg.norm(w_ @ p[:, :2] - x[:2]))
        if 1 / (w_**2).sum() < n / 2:  # effective sample size
            u = (rng.random() + np.arange(n)) / n  # systematic resampling
            p = p[np.minimum(np.searchsorted(np.cumsum(w_), u), n - 1)]
    return err


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def ekf_slam(seed=0, steps=600, n_lm=12, true_jacobians=False):
    """EKF-SLAM with range-bearing landmarks on a circle. Returns the NEES of the robot pose over time (3 = consistent).
    true_jacobians: linearise at the true state (impossible in practice, shows the cause of the overconfidence)."""
    rng = np.random.default_rng(seed)
    ang = np.linspace(0, 2 * np.pi, n_lm, endpoint=False)
    L = np.c_[12 * np.cos(ang), 12 * np.sin(ang) + 8]
    sv, sw, sr, sb = 0.05, 0.02, 0.2, 0.03
    x, mu, P = np.zeros(3), np.zeros(3 + 2 * n_lm), np.zeros((3 + 2 * n_lm,) * 2)
    P[:3, :3] = 1e-6 * np.eye(3)  # the map's frame is where the robot starts
    seen, nees = np.zeros(n_lm, bool), []
    v, w = 0.25, 0.25 / 8
    for _ in range(steps):
        x = x + [v * np.cos(x[2]), v * np.sin(x[2]), w]
        vm, wm = v + rng.normal(0, sv), w + rng.normal(0, sw)
        th = mu[2]
        mu[:3] += [vm * np.cos(th), vm * np.sin(th), wm]
        tj = x[2] - w if true_jacobians else th
        F = np.eye(len(mu))
        F[0, 2], F[1, 2] = -vm * np.sin(tj), vm * np.cos(tj)
        G = np.zeros((len(mu), 2))
        G[0, 0], G[1, 0], G[2, 1] = np.cos(tj), np.sin(tj), 1
        P = F @ P @ F.T + G @ np.diag([sv**2, sw**2]) @ G.T
        for j in range(n_lm):
            d = L[j] - x[:2]
            if np.linalg.norm(d) > 8:
                continue
            z = np.array([np.linalg.norm(d) + rng.normal(0, sr), np.arctan2(d[1], d[0]) - x[2] + rng.normal(0, sb)])
            k = 3 + 2 * j
            if not seen[j]:
                seen[j] = True
                a = mu[2] + z[1]
                mu[k:k + 2] = mu[:2] + z[0] * np.array([np.cos(a), np.sin(a)])
                aj = x[2] + z[1] if true_jacobians else a
                Gx = np.array([[1, 0, -z[0] * np.sin(aj)], [0, 1, z[0] * np.cos(aj)]])
                Gz = np.array([[np.cos(aj), -z[0] * np.sin(aj)], [np.sin(aj), z[0] * np.cos(aj)]])
                P[k:k + 2] = Gx @ P[:3]
                P[:, k:k + 2] = P[k:k + 2].T
                P[k:k + 2, k:k + 2] = Gx @ P[:3, :3] @ Gx.T + Gz @ np.diag([sr**2, sb**2]) @ Gz.T
                continue
            dh = mu[k:k + 2] - mu[:2]
            dj = d if true_jacobians else dh
            q = dj @ dj
            r = np.sqrt(q)
            H = np.zeros((2, len(mu)))
            H[:, :3] = [[-dj[0] / r, -dj[1] / r, 0], [dj[1] / q, -dj[0] / q, -1]]
            H[:, k:k + 2] = [[dj[0] / r, dj[1] / r], [-dj[1] / q, dj[0] / q]]
            nu = np.array([z[0] - np.linalg.norm(dh), wrap(z[1] - np.arctan2(dh[1], dh[0]) + mu[2])])
            K = np.linalg.solve(H @ P @ H.T + np.diag([sr**2, sb**2]), H @ P).T
            mu += K @ nu
            P = (np.eye(len(mu)) - K @ H) @ P
            P = 0.5 * (P + P.T)
        e = mu[:3] - x
        e[2] = wrap(e[2])
        nees.append(e @ np.linalg.solve(P[:3, :3], e))
    return np.array(nees)


if __name__ == "__main__":
    b = corridor()
    print("corridor: belief in the right cell after 3 looks: %.2f (cell %d)" % (b[-1].max(), b[-1].argmax()))
    assert b[-1].argmax() == 4
    m, f, n = np.mean([kalman(seed=s) for s in range(50)], 0)
    print(f"kalman: measurement sigma {m:.3f} m, filter rmse {f:.3f} m, mean NEES {n:.2f} (2 expected)")
    assert f < 0.6 * m
    e = particle()
    print(f"particle filter: error {e[0]:.2f} m at first, {np.mean(e[-10:]):.2f} m at the end")
    assert np.mean(e[-10:]) < 0.15
    A = np.mean([ekf_slam(s) for s in range(30)], 0)
    B = np.mean([ekf_slam(s, true_jacobians=True) for s in range(30)], 0)
    print(f"EKF-SLAM pose NEES over the last 100 steps, 30 runs: {A[-100:].mean():.1f}; Jacobians at the true state: {B[-100:].mean():.1f} (3 expected)")
