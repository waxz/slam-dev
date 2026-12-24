"""Chapter 17: direct image alignment (dense, coarse to fine) with depth, on rendered images: the core of DSO-like tracking."""
import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

from lie import Exp, Exp6, Log, inv, pose

F, W, H = 200.0, 320, 240


def texture(seed=0):
    rng = np.random.default_rng(seed)
    T = sum(gaussian_filter(rng.normal(size=(1200, 1200)), s, mode="wrap") * s for s in (2, 5, 12))
    return (T - T.min()) / (T.max() - T.min())


def render(T_wc, tex, res=0.01):
    """A textured wall z = 5 m + 0.15 x seen by a pinhole camera: image and depth, by intersecting every pixel's ray."""
    v, u = np.mgrid[0:H, 0:W]
    d = np.stack([(u - W / 2) / F, (v - H / 2) / F, np.ones((H, W))], -1) @ T_wc[:3, :3].T
    n, o = np.array([-0.15, 0, 1.0]), T_wc[:3, 3]
    s = (5 - n @ o) / (d @ n)
    X = o + s[..., None] * d
    return map_coordinates(tex, [X[..., 1] / res + 600, X[..., 0] / res + 600], order=1, mode="wrap"), s  # s is the depth: d_z = 1


def align(I0, D0, I1, T=np.eye(4), levels=(8, 4, 2, 1), iters=30, k=0.02, ab="prior"):
    """T maps points of camera 0 into camera 1. Minimises I1(proj(T X)) - (a I0 + b) with a Huber weight.
    ab: None (a = 1, b = 0), "free", or "prior" (a, b start at the images' own contrast and brightness and are held near them)."""
    a, b, log = 1.0, 0.0, []
    if ab == "prior":
        a = I1.std() / I0.std()
        b = I1.mean() - a * I0.mean()
    a0, b0 = a, b
    for lv in levels:
        A0, A1 = gaussian_filter(I0, lv / 2) if lv > 1 else I0, gaussian_filter(I1, lv / 2) if lv > 1 else I1
        gy, gx = np.gradient(A1)
        v, u = [q.ravel() for q in np.mgrid[2:H - 2:lv * 2, 2:W - 2:lv * 2]]
        z, i0 = D0[v, u], A0[v, u]
        X = np.stack([(u - W / 2) / F * z, (v - H / 2) / F * z, z], 1)
        for _ in range(iters):
            p = X @ T[:3, :3].T + T[:3, 3]
            x, y = F * p[:, 0] / p[:, 2] + W / 2, F * p[:, 1] / p[:, 2] + H / 2
            ok = (x > 1) & (x < W - 2) & (y > 1) & (y < H - 2) & (p[:, 2] > .1)
            s = lambda M: map_coordinates(M, [y[ok], x[ok]], order=1)
            r = s(A1) - a * i0[ok] - b
            q, g = p[ok], np.c_[s(gx), s(gy)]
            Jp = np.c_[g[:, 0] * F / q[:, 2], g[:, 1] * F / q[:, 2], -F * (g[:, 0] * q[:, 0] + g[:, 1] * q[:, 1]) / q[:, 2] ** 2]
            JR = Jp @ T[:3, :3]  # T <- T Exp(xi)
            J = np.c_[JR, np.cross(X[ok], JR)]
            if ab:
                J = np.c_[J, -i0[ok], -np.ones(ok.sum())]
            w = np.minimum(1, k / np.maximum(np.abs(r), 1e-9))
            Hs, g_ = J.T @ (w[:, None] * J) + 1e-9 * np.eye(J.shape[1]), J.T @ (w * r)
            if ab == "prior":  # as strong as the image itself: without it a -> 0, b -> mean, and the pose is lost
                lam = len(r) * i0.var()
                Hs[6, 6] += lam
                Hs[7, 7] += len(r)
                g_[6:] += [lam * (a - a0), len(r) * (b - b0)]
            d = -np.linalg.solve(Hs, g_)
            T = T @ Exp6(d[:6])
            if ab:
                a, b = a + d[6], b + d[7]
            if np.linalg.norm(d[:6]) < 1e-6:
                break
        log.append(np.sqrt(np.mean(r**2)))
    return T, a, b, log


def errors(T, Tt):
    e = inv(Tt) @ T
    return np.linalg.norm(e[:3, 3]) * 1e3, np.rad2deg(np.linalg.norm(Log(e[:3, :3])))


if __name__ == "__main__":
    tex = texture()
    I0, D0 = render(np.eye(4), tex)
    T1 = pose(Exp(np.array([.01, .03, .02])), [.25, -.1, .15])
    I1, _ = render(T1, tex)
    rng = np.random.default_rng(0)
    I1 = 0.8 * I1 + 0.1 + rng.normal(0, .005, I1.shape)  # another exposure, and noise
    for name, kw in (("coarse to fine", {}), ("full resolution only", dict(levels=(1,))), ("gain and offset free", dict(ab="free")), ("no brightness model", dict(ab=None))):
        T, a, b, log = align(I0, D0, I1, **kw)
        print(f"{name:21s} translation off by {errors(T, inv(T1))[0]:7.2f} mm, rotation {errors(T, inv(T1))[1]:.3f} deg, a {a:.3f} b {b:.3f}")
    assert errors(align(I0, D0, I1)[0], inv(T1))[0] < 5
    print("basin of attraction (sideways motion, coarse to fine | full resolution only):")
    for t in (.05, .1, .2, .4, .8):
        Tt = pose(t=[t, 0, 0])
        I, _ = render(Tt, tex)
        print(f"  {t * F / 5:5.1f} px: {errors(align(I0, D0, I)[0], inv(Tt))[0]:7.1f} mm | {errors(align(I0, D0, I, levels=(1,))[0], inv(Tt))[0]:7.1f} mm")
