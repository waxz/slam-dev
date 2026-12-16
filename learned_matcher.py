"""Learned scan-to-submap matcher with uncertainty (a learned residual on the motion prior).

Generic by construction: the input is a pair of *rasterised local grids* in the frame of
the predicted pose (recent-scan submap, current scan), at a fine and a coarse scale, so
the model sees geometry, not a world or a scan layout. It predicts the residual
correction to the motion-prior pose (dx, dy, dtheta) and a per-axis log-variance, which is
what a pose-graph or Cartographer's Ceres weights actually need.

Trained on procedural worlds (random rectangles, rack arrays, corridors) with random
motion, skew, noise, outliers and dropout; tested closed-loop on unseen layouts (rooms,
full warehouse).

  data:   learned_matcher.py data OUT.npz --n 12000
  train:  learned_matcher.py train DATA.npz MODEL.pt
  run:    learned_matcher.py run MODEL.pt SIM_DIR OUT.tum [--no-net]
"""

import argparse
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import torch
from scipy.ndimage import gaussian_filter
from torch import nn

sys.path.insert(0, str(Path(__file__).parent))
import sim_generate as sg

G = 96
RES = (0.1, 0.4)  # fine / coarse cell (m): patch +-4.8 m and +-19 m
SCALE = np.array([0.3, 0.3, np.radians(10)])  # residual normalisation
K = 15  # scans in the local submap
DT = 0.05
ANG = np.linspace(-np.pi, np.pi, 1440, endpoint=False)


# ---------------------------------------------------------------- worlds
def box(cx, cy, w, h, a):
    c = np.array([[-w, -h], [w, -h], [w, h], [-w, h]]) / 2
    r = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    c = c @ r.T + [cx, cy]
    return [[*c[i], *c[(i + 1) % 4]] for i in range(4)]


def outer(w, h):
    return [[0, 0, w, 0], [w, 0, w, h], [w, h, 0, h], [0, h, 0, 0]]


def world(rng):
    kind = rng.integers(3)
    w, h = rng.uniform(20, 45), rng.uniform(12, 25)
    segs = outer(w, h)
    if kind == 0:  # random rectangles
        for _ in range(rng.integers(6, 22)):
            segs += box(
                rng.uniform(2, w - 2),
                rng.uniform(2, h - 2),
                rng.uniform(0.5, 6),
                rng.uniform(0.5, 3),
                rng.uniform(0, np.pi),
            )
    elif kind == 1:  # rack arrays (repetitive aisles)
        gap, rl = rng.uniform(2.5, 5), rng.uniform(4, 8)
        y = gap
        while y < h - gap + 0.1:
            x = rng.uniform(2, 5)
            while x + rl < w - 2:
                segs += box(x + rl / 2, y, rl, 1.0, 0)
                x += rl + rng.uniform(1.5, 3)
            y += gap + 1
    else:  # long parallel walls with gaps (degenerate corridors) and a few boxes
        for yy in np.linspace(h / 4, 3 * h / 4, rng.integers(1, 4)):
            x0 = 0.0
            while x0 < w - 3:
                seg = rng.uniform(5, 15)
                segs.append([x0, yy, min(x0 + seg, w), yy])
                x0 += seg + rng.uniform(1.5, 3)
        for _ in range(rng.integers(0, 5)):
            segs += box(
                rng.uniform(2, w - 2),
                rng.uniform(2, h - 2),
                rng.uniform(0.5, 2),
                rng.uniform(0.5, 2),
                rng.uniform(0, np.pi),
            )
    return np.array(segs, float), w, h


# ---------------------------------------------------------------- geometry
def compose(a, b):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array(
        [a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]]
    )


def inv_compose(a, b):
    """a^-1 * b."""
    c, s = np.cos(a[2]), np.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    dth = (b[2] - a[2] + np.pi) % (2 * np.pi) - np.pi
    return np.array([c * dx + s * dy, -s * dx + c * dy, dth])


def to_frame(pts, pose):
    c, s = np.cos(pose[2]), np.sin(pose[2])
    d = pts - pose[:2]
    return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]


def scan_points(r, pose, max_r=15.0, ang=None):
    ang = ANG if ang is None else ang
    ok = np.isfinite(r) & (r > 0.15) & (r < max_r)
    th = pose[2] + ang[ok]
    return np.c_[pose[0] + r[ok] * np.cos(th), pose[1] + r[ok] * np.sin(th)]


def raster(pts_local):
    out = []
    for res in RES:
        ix = np.floor(pts_local[:, 0] / res + G / 2).astype(int)
        iy = np.floor(pts_local[:, 1] / res + G / 2).astype(int)
        m = (ix >= 0) & (ix < G) & (iy >= 0) & (iy < G)
        img = (
            np.bincount(iy[m] * G + ix[m], minlength=G * G)
            .reshape(G, G)
            .astype(np.float32)
        )
        out.append(np.log1p(gaussian_filter(img, 1.0)) * 3)
    return out  # [fine, coarse]


def make_input(sub_world, scan_world, prior):
    sf, sc = raster(to_frame(sub_world, prior))
    cf, cc = raster(to_frame(scan_world, prior))
    return np.stack([sf, cf, sc, cc]).astype(np.float16)


# ---------------------------------------------------------------- data
def noisy(clean, rng, level):
    sigma, out_f, drop_f = level
    n = len(clean)
    r = np.where(np.isfinite(clean), clean + rng.normal(0, sigma, n), np.inf)
    r = np.where(rng.random(n) < out_f, rng.uniform(0.3, 20, n), r)
    return np.where(rng.random(n) < drop_f, np.inf, r)


def swept(pose, nxt, segs, rng, level):
    frac = (np.arange(len(ANG)) / len(ANG))[:, None]
    p = pose + frac * (nxt - pose)
    clean = sg.raycast(p, segs, ANG, rng, sigma=0.0)
    return noisy(clean, rng, level)


def sample(seed):
    rng = np.random.default_rng(seed)
    while True:
        segs, w, h = world(rng)
        level = (rng.uniform(0.01, 0.12), rng.uniform(0, 0.08), rng.uniform(0, 0.15))
        v, om = rng.uniform(0.2, 1.5), rng.uniform(-1.5, 1.5) * rng.integers(0, 2)
        p = np.r_[
            rng.uniform(1, w - 1), rng.uniform(1, h - 1), rng.uniform(-np.pi, np.pi)
        ]
        poses = [p]
        for _ in range(K + 1):
            p = p + DT * np.array([v * np.cos(p[2]), v * np.sin(p[2]), om])
            poses.append(p)
        poses = np.array(poses)
        ok = all(
            np.nanmin(sg.raycast(q, segs, ANG[::8], rng, sigma=0.0)) > 0.35
            for q in poses
        )
        if ok:
            break
    sub = []
    for k in range(K):
        r = swept(poses[k], poses[k + 1], segs, rng, level)
        q = poses[k] + np.r_[rng.normal(0, 0.01, 2), np.radians(rng.normal(0, 0.1))]
        sub.append(scan_points(r, q))
    cur_true = poses[K]
    r = swept(cur_true, poses[K + 1], segs, rng, level)
    err = np.clip(
        rng.normal(0, [0.12, 0.12, np.radians(2.5)]),
        [-0.35, -0.35, -0.105],
        [0.35, 0.35, 0.105],
    )
    prior = compose(cur_true, err)  # prior = true (+) err  =>  target = prior^-1 true
    scan_w = scan_points(r, prior)
    x = make_input(np.vstack(sub), scan_w, prior)
    y = inv_compose(prior, cur_true) / SCALE
    return x, y.astype(np.float32)


def make_data(out, n):
    with Pool(4) as pool:
        res = pool.map(sample, range(1000, 1000 + n), chunksize=50)
    np.savez_compressed(
        out, x=np.stack([r[0] for r in res]), y=np.stack([r[1] for r in res])
    )


# ---------------------------------------------------------------- model
class Net(nn.Module):
    def __init__(self):
        super().__init__()
        c = [4, 32, 64, 96, 128]
        layers = []
        for i in range(4):
            layers += [
                nn.Conv2d(c[i], c[i + 1], 5, 2, 2),
                nn.GroupNorm(8, c[i + 1]),
                nn.GELU(),
                nn.Conv2d(c[i + 1], c[i + 1], 3, 1, 1),
                nn.GELU(),
            ]
        self.body = nn.Sequential(*layers)
        self.fc = nn.Sequential(
            nn.Flatten(), nn.Linear(128 * 36, 256), nn.GELU(), nn.Linear(256, 6)
        )

    def forward(self, x):
        o = self.fc(self.body(x))
        return o[:, :3], o[:, 3:].clamp(-4, 2)


def train(data, path, epochs=25):
    torch.manual_seed(0)
    torch.set_num_threads(4)
    d = np.load(data)
    X, Y = torch.tensor(d["x"]), torch.tensor(d["y"])
    n = len(X)
    ntr = int(0.92 * n)
    net = Net()
    opt = torch.optim.AdamW(net.parameters(), 1e-3, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.OneCycleLR(
        opt, 2e-3, total_steps=epochs * ((ntr + 63) // 64)
    )
    for ep in range(epochs):
        net.train()
        perm = torch.randperm(ntr)
        tot = 0.0
        for i in range(0, ntr, 64):
            b = perm[i : i + 64]
            mu, ls = net(X[b].float())
            y = Y[b]
            loss = (0.5 * ((y - mu) / ls.exp()) ** 2 + ls).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
            tot += loss.item()
        net.eval()
        with torch.no_grad():
            mu, ls = net(X[ntr:].float())
            e = (mu - Y[ntr:]).abs() * torch.tensor(SCALE, dtype=torch.float32)
            e0 = Y[ntr:].abs() * torch.tensor(SCALE, dtype=torch.float32)
        print(
            f"ep {ep} loss {tot / (ntr / 64):.3f} | held-out |err| prior->learned: "
            f"xy {e0[:, :2].mean():.3f}->{e[:, :2].mean():.3f} m, "
            f"yaw {np.degrees(e0[:, 2].mean()):.2f}->{np.degrees(e[:, 2].mean()):.2f} deg",
            flush=True,
        )
    torch.save(net.state_dict(), path)


# ---------------------------------------------------------------- closed loop
def run(model, sim, out, use_net=True, iters=2, real=None, stride=1):
    """Closed-loop front end. ``real``: npz of real scans (t, scans, angles),
    started at the origin; any beam layout works because only (range, angle) is used."""
    from evaluate import load_tum

    if real is not None:
        d = np.load(real)
        t, scans, ang = d["t"][::stride], d["scans"][::stride], d["angles"]
        gt = np.array([[0, 0, 0, 0, 0, 0, 0, 1.0]])
    else:
        d = np.load(Path(sim) / "data.npz")
        gt = load_tum(Path(sim) / "gt.tum")
        t, scans, ang = d["t"], d["scans"], None
    net = None
    if use_net:
        net = Net()
        net.load_state_dict(torch.load(model))
        net.eval()
    est = [np.array([gt[0, 1], gt[0, 2], 2 * np.arctan2(gt[0, 6], gt[0, 7])])]
    hist = []  # world points of the last K scans
    for i in range(len(t)):
        if i == 0:
            hist.append(scan_points(scans[i].astype(float), est[0], ang=ang))
            continue
        prior = (
            compose(est[-1], inv_compose(est[-2], est[-1])) if len(est) > 1 else est[-1]
        )
        pose = prior
        if net is not None and i >= 3:
            scan_r = scans[i].astype(float)
            sub = np.vstack(hist[-K:])
            for _ in range(iters):
                x = make_input(sub, scan_points(scan_r, pose, ang=ang), pose)
                with torch.no_grad():
                    mu, _ = net(torch.tensor(x[None]).float())
                pose = compose(pose, mu[0].numpy() * SCALE)
        est.append(pose)
        hist.append(scan_points(scans[i].astype(float), pose, ang=ang))
    with open(out, "w") as f:
        for ti, p in zip(t, est, strict=True):
            f.write(
                f"{ti:.6f} {p[0]} {p[1]} 0 0 0 {np.sin(p[2] / 2)} {np.cos(p[2] / 2)}\n"
            )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["data", "train", "run"])
    ap.add_argument("a")
    ap.add_argument("b", nargs="?")
    ap.add_argument("c", nargs="?")
    ap.add_argument("--n", type=int, default=12000)
    ap.add_argument("--epochs", type=int, default=25)
    ap.add_argument("--no-net", action="store_true")
    ap.add_argument("--real", default=None)
    ap.add_argument("--stride", type=int, default=1)
    a = ap.parse_args()
    if a.cmd == "data":
        make_data(a.a, a.n)
    elif a.cmd == "train":
        train(a.a, a.b, a.epochs)
    else:
        run(a.a, a.b, a.c, not a.no_net, real=a.real, stride=a.stride)
