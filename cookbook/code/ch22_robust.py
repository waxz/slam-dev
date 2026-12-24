"""Chapter 22: registration with 90 % wrong correspondences: least squares, iteratively reweighted Huber, graduated non-convexity."""
import numpy as np

from lie import Exp, Log, umeyama


def wahba(A, B, w):
    """Weighted Umeyama: the non-minimal solver inside GNC."""
    w = w / w.sum()
    a, b = w @ A, w @ B
    U, _, Vt = np.linalg.svd((w[:, None] * (B - b)).T @ (A - a))
    R = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    return R, b - R @ a


def gnc_tls(A, B, c, step=1.4, iters=200):
    """Truncated least squares by graduated non-convexity: mu from almost convex to the true cost."""
    R, t = wahba(A, B, np.ones(len(A)))
    r2 = ((B - A @ R.T - t) ** 2).sum(1)
    mu = c**2 / max(2 * r2.max() - c**2, 1e-12)
    for _ in range(iters):
        lo, hi = mu / (mu + 1) * c**2, (mu + 1) / mu * c**2
        w = np.where(r2 <= lo, 1, np.where(r2 >= hi, 0, c / np.sqrt(np.maximum(r2, 1e-12)) * np.sqrt(mu * (mu + 1)) - mu))
        if (w > 0).sum() < 3:
            break
        R, t = wahba(A, B, w)
        r2 = ((B - A @ R.T - t) ** 2).sum(1)
        mu *= step
        if ((w < 1e-6) | (w > 1 - 1e-6)).all():
            break
    return R, t, w


def huber(A, B, c, iters=50):
    w = np.ones(len(A))
    for _ in range(iters):
        R, t = wahba(A, B, w)
        w = np.minimum(1, c / np.maximum(np.linalg.norm(B - A @ R.T - t, axis=1), 1e-12))
    return R, t


if __name__ == "__main__":
    print("median rotation error (deg) and success rate (< 2 deg) over 50 problems, 200 points, 1 cm noise")
    for out in (0, .3, .5, .7, .8, .9):
        E = []
        for s in range(50):
            rng = np.random.default_rng(s)
            A = rng.uniform(-1, 1, (200, 3))
            R = Exp(rng.normal(size=3))
            B = A @ R.T + rng.normal(size=3) + rng.normal(0, .01, A.shape)
            k = rng.random(200) < out
            B[k] = rng.uniform(-3, 3, (k.sum(), 3))
            e = lambda Q: np.rad2deg(np.linalg.norm(Log(R.T @ Q)))
            E.append([e(umeyama(A, B)[0]), e(huber(A, B, .03)[0]), e(gnc_tls(A, B, .04)[0])])
        E = np.array(E)
        print(f"  {out * 100:3.0f} % outliers | " + " | ".join(f"{n} {np.median(E[:, i]):6.2f} {100 * (E[:, i] < 2).mean():4.0f} %" for i, n in enumerate(("least squares", "Huber", "GNC-TLS"))))
        assert out > .5 or (E[:, 2] < 2).all()
