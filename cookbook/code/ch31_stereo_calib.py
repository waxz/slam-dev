"""Chapter 31: which errors of a stereo calibration can you see? A pair 11 cm apart, one of its three angles wrong.

The epipolar error (how far a match lies from its line) shows two of the angles. The third, the turn about the vertical axis, hardly
shows, and is the one that bends every depth. An independent depth (lidar, a measured wall) finds it."""
import numpy as np
from lie import Exp, hat

F, B = 353.0, 0.11  # pixels, metres
W, H = 720, 540


def scene(rng, n=4000):
    """Points seen by both cameras, 1.5 to 25 m away."""
    z = rng.uniform(1.5, 25, n)
    u, v = rng.uniform(-W / 2, W / 2, n), rng.uniform(-H / 2, H / 2, n)
    return np.c_[u * z / F, v * z / F, z]


def observe(X, rng, noise=0.2):
    """Left and right pixels, relative to the image centre. The right camera sits at +B on the x axis."""
    Y = X - [B, 0, 0]
    return X[:, :2] / X[:, 2:] * F + rng.normal(0, noise, (len(X), 2)), Y[:, :2] / Y[:, 2:] * F + rng.normal(0, noise, (len(X), 2))


def epipolar(a, b, R, t):
    """Signed distance (pixels) of the right point from the line of the left one. X_right = R X_left + t."""
    x, y = np.c_[a / F, np.ones(len(a))], np.c_[b / F, np.ones(len(b))]
    l = x @ (hat(t) @ R).T
    return (y * l).sum(1) / np.linalg.norm(l[:, :2], axis=1) * F * np.sign(l[:, 1])


def depth(a, b, R, t):
    """Least-squares depth in the left camera: z R x + t is parallel to y."""
    x, y = np.c_[a / F, np.ones(len(a))] @ R.T, np.c_[b / F, np.ones(len(b))]
    p, q = np.cross(y, x), np.cross(y, np.broadcast_to(t, y.shape))
    return -(p * q).sum(1) / (p * p).sum(1)


def fit(residual, x0, sweeps=20):
    """Robust Gauss-Newton with numerical derivatives (Huber at 1 pixel)."""
    x = np.array(x0, float)
    for _ in range(sweeps):
        r = residual(x)
        J = np.stack([(residual(x + d) - r) / 1e-6 for d in 1e-6 * np.eye(len(x))], 1)
        w = np.minimum(1, 1 / np.maximum(np.abs(r), 1e-9))
        x -= np.linalg.solve(J.T @ (J * w[:, None]), J.T @ (w * r))
    s = np.median(np.abs(residual(x))) * 1.48
    return x, s * np.sqrt(np.diag(np.linalg.inv(J.T @ (J * w[:, None]))))


if __name__ == "__main__":
    rng = np.random.default_rng(0)
    X = scene(rng)
    a, b = observe(X, rng)
    t = np.array([-B, 0, 0])
    m10 = np.abs(X[:, 2] - 10) < 1
    print("wrong angle             epipolar error (median)   depth at 10 m")
    seen = {}
    for k, name in enumerate(("x: one looks higher", "y: they squint", "z: one is rolled")):
        for deg in (0.06, 0.30):
            R = Exp(np.radians(deg) * np.eye(3)[k])
            e, z = np.median(np.abs(epipolar(a, b, R, t))), depth(a, b, R, t)
            seen[k, deg] = e, np.median(z[m10] / X[m10, 2]) - 1
            print(f"{name:20s} {deg:.2f} deg {e:12.2f} px {100 * seen[k, deg][1]:+16.1f} %")
    print(f"no error                   {np.median(np.abs(epipolar(a, b, np.eye(3), t))):.2f} px")

    # repair: all three angles from the matches alone, then the squint from 200 known depths
    wrong = np.radians([-0.302, 0.076, 0.009])
    R0 = Exp(wrong)
    x, s = fit(lambda q: epipolar(a, b, Exp(q) @ R0, t), np.zeros(3))
    left = np.degrees(np.linalg.norm((Exp(x) @ R0 - np.eye(3)) / np.sqrt(2)))
    print(f"\nfrom matches alone: precision {np.degrees(s).round(4)} deg about x, y, z; angle left {left:.4f} deg")
    # the same with a lens model that is wrong by 0.3 pixel at the image corner, in one camera
    r2 = (b**2).sum(1, keepdims=True) / (W**2 / 4 + H**2 / 4)
    n = b / np.sqrt((b**2).sum(1, keepdims=True))
    for name, d in (("grows with r^3", r2**1.5 * n), ("shift along y with x*y", np.c_[0 * b[:, 0], b[:, 0] * b[:, 1] / (W * H / 4)])):
        q, _ = fit(lambda q: epipolar(a, b + 0.3 * d, Exp(q) @ R0, t), np.zeros(3))
        seen[name] = np.degrees(q - x)
        print(f"lens wrong by 0.3 px, {name:24s}: the angles move by {seen[name].round(3)} deg")
    i = rng.choice(len(X), 200, replace=False)
    zl = X[i, 2] + rng.normal(0, 0.03, 200)  # a lidar's depth at 200 corners
    y, _ = fit(lambda q: F * B * (1 / depth(a[i], b[i], Exp([x[0], q[0], x[2]]) @ R0, t) - 1 / zl), [0.0])
    z = depth(a, b, Exp([x[0], y[0], x[2]]) @ R0, t)
    print(f"with 200 lidar depths: depth at 10 m off by {100 * (np.median(z[m10] / X[m10, 2]) - 1):+.1f} %")
    assert seen[0, 0.30][0] > 1.5 and seen[1, 0.06][0] < 0.25 and abs(seen[1, 0.06][1]) > 0.08
    assert s[1] > 4 * s[0] and abs(np.median(z[m10] / X[m10, 2]) - 1) < 0.02
