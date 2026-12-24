"""Chapter 21: Gaussian splatting in 2-D, with hand-derived gradients: fit an image, then localise a camera (a shift) in the map."""
import numpy as np

H = W = 64
YX = np.stack(np.mgrid[0:H, 0:W], -1).reshape(-1, 2).astype(float)[:, ::-1]  # pixel (x, y)


def render(mu, ls, op, col):
    """Front-to-back compositing (order = index = depth). mu (n, 2), ls log sigma (n), op opacity logit (n), col (n, 3)."""
    s2, o = np.exp(2 * ls), 1 / (1 + np.exp(-op))
    d = YX[:, None] - mu[None]
    a = o * np.exp(-.5 * (d**2).sum(2) / s2)  # alpha of each Gaussian at each pixel
    T = np.cumprod(np.c_[np.ones(len(YX)), 1 - a[:, :-1]], 1)  # transmittance in front of it
    return (T * a) @ col, (d, s2, o, a, T)


def backward(G, cache, col):
    """dL/d(parameters) from G = dL/dC (pixels, 3)."""
    d, s2, o, a, T = cache
    w = T * a
    c = w[:, :, None] * col
    behind = c.sum(1, keepdims=True) - np.cumsum(c, 1)  # colour of everything behind i
    dCda = T[:, :, None] * col - behind / np.maximum(1 - a, 1e-6)[:, :, None]  # alpha_i adds its colour and hides what is behind
    g = np.einsum("pc,pnc->pn", G, dCda)
    ga = g * a
    return np.einsum("pn,pnk->nk", ga, d) / s2[:, None], (ga * (d**2).sum(2)).sum(0) / s2, (ga * (1 - o)).sum(0), w.T @ G


def fit(I, n=120, steps=400, seed=0):
    rng = np.random.default_rng(seed)
    P = [rng.uniform(4, W - 4, (n, 2)), np.full(n, 1.2), np.zeros(n), rng.uniform(.2, .8, (n, 3))]
    lr, m, v, loss = [.3, .03, .05, .02], [0] * 4, [0] * 4, []
    for k in range(1, steps + 1):
        C, cache = render(*P)
        E = C - I
        loss.append((E**2).mean())
        g = backward(2 * E / E.size, cache, P[3])
        for i in range(4):  # Adam
            m[i], v[i] = .9 * m[i] + .1 * g[i], .999 * v[i] + .001 * g[i] ** 2
            P[i] = P[i] - lr[i] * (m[i] / (1 - .9**k)) / (np.sqrt(v[i] / (1 - .999**k)) + 1e-12)
    return P, loss


def localise(P, I, shift, steps=150):
    """The map is fixed; the camera's offset is found by gradient descent on the rendered image."""
    v, hist = np.zeros(2), []
    for _ in range(steps):
        C, cache = render(P[0] + shift, *P[1:])
        g = backward(2 * (C - I) / I.size, cache, P[3])[0].sum(0)
        v = .9 * v - .1 * g / (np.linalg.norm(g) + 1e-4)
        shift = shift + v
        hist.append(shift)
    return np.mean(hist[-20:], 0)


if __name__ == "__main__":
    x, y = YX.T
    I = np.stack([.5 + .4 * np.sin(x / 6), .5 + .4 * np.cos(y / 8), ((x - 32) ** 2 + (y - 30) ** 2 < 200) * .8 + .1], 1)
    rng = np.random.default_rng(1)
    P = [rng.uniform(0, 64, (5, 2)), rng.uniform(1, 2.5, 5), rng.normal(size=5), rng.random((5, 3))]
    C, cache = render(*P)
    G = backward(2 * (C - I), cache, P[3])
    for i in range(4):  # gradient check
        Q = [p.copy() for p in P]
        k = (2,) + (0,) * (P[i].ndim - 1)
        Q[i][k] += 1e-5
        up = ((render(*Q)[0] - I) ** 2).sum()
        Q[i][k] -= 2e-5
        num = (up - ((render(*Q)[0] - I) ** 2).sum()) / 2e-5
        assert abs(num - G[i][k]) < 1e-4 * max(1, abs(num)), (i, num, G[i][k])
    P, loss = fit(I)
    print(f"120 Gaussians: PSNR {-10 * np.log10(loss[0]):.1f} -> {-10 * np.log10(loss[-1]):.1f} dB in {len(loss)} steps")
    true = np.array([2.5, -1.5])
    J, _ = render(P[0] + true, *P[1:])
    s = localise(P, J, np.zeros(2))
    print(f"camera offset found by differentiable rendering: {np.round(s, 2)} px (true {true})")
    assert np.linalg.norm(s - true) < .3 and loss[-1] < .1 * loss[0]
