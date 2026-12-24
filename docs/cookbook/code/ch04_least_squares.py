"""Chapter 4: Gauss-Newton, Levenberg-Marquardt and robust kernels, written once and used by the later chapters."""
import numpy as np


def huber(e2, k):
    """weight w(e) = rho'(e^2) for the whitened squared error e2"""
    return np.where(e2 <= k * k, 1.0, k / np.sqrt(np.maximum(e2, 1e-12)))


def cauchy(e2, k):
    return 1 / (1 + e2 / k**2)


def geman_mcclure(e2, k):
    return (k**2 / (k**2 + e2)) ** 2


def lm(f, x, retract=lambda x, d: x + d, iters=50, lam=1e-3, weight=None, tol=1e-10):
    """f(x) -> (r, J): whitened residuals and their Jacobian w.r.t. the local step. Returns x, cost history, H."""
    def cost(r):
        return float(r @ r) if weight is None else float((weight(r**2) * r**2).sum())
    r, J = f(x)
    hist = [cost(r)]
    for _ in range(iters):
        w = np.ones(len(r)) if weight is None else weight(r**2)
        H, g = J.T @ (w[:, None] * J), J.T @ (w * r)
        d = -np.linalg.solve(H + lam * np.diag(np.diag(H) + 1e-12), g)
        r2, J2 = f(retract(x, d))
        w2 = np.ones(len(r2)) if weight is None else w
        if (w2 * r2**2).sum() <= (w * r**2).sum():  # accept: trust the model more
            x, r, J, lam = retract(x, d), r2, J2, lam / 5
            hist.append(cost(r))
            if np.linalg.norm(d) < tol:
                break
        else:
            lam *= 5
            if lam > 1e12:
                break
    return x, hist, J.T @ J


if __name__ == "__main__":
    rng = np.random.default_rng(1)
    # a circle fitted to points, 30 % of them wrong
    c, R = np.array([2.0, -1.0]), 3.0
    a = rng.uniform(0, 2 * np.pi, 100)
    P = c + R * np.c_[np.cos(a), np.sin(a)] + rng.normal(0, 0.05, (100, 2))
    P[:30] = rng.uniform(-2, 8, (30, 2))

    def f(x, s=0.05):
        d = P - x[:2]
        n = np.linalg.norm(d, axis=1)
        return (n - x[2]) / s, np.c_[-d / n[:, None], -np.ones(len(P))] / s

    x0 = np.array([1.0, 0.0, 2.0])
    for name, w in (("least squares", None), ("huber", lambda e: huber(e, 1.345)), ("cauchy", lambda e: cauchy(e, 2.385))):
        x, h, _ = lm(f, x0, weight=w)
        print(f"{name:14s} centre error {np.linalg.norm(x[:2] - c) * 100:6.2f} cm, radius error {abs(x[2] - R) * 100:6.2f} cm, {len(h)} steps")
    assert np.linalg.norm(x[:2] - c) < 0.05
