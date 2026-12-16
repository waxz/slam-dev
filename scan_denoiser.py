"""Learned residual scan denoiser: a small circular 1-D CNN in front of Cartographer.

Per beam it predicts (a) a range residual dr (clean - measured) and (b) whether the
return is a valid one (not a spurious outlier). Trained on synthetic scans of
*other* worlds (warehouse racks and random rectangles) with random Gaussian noise,
outliers and dropout, and tested on the rooms world.

  train:  scan_denoiser.py train model.pt [--n 30000]
  apply:  scan_denoiser.py apply model.pt SIM_DIR OUT_DIR   (writes a copy of the
          sim dir whose data.npz has denoised scans, ready for run_offline.sh)
"""

import argparse
import shutil
import sys
from pathlib import Path

import numpy as np
import torch
from torch import nn

sys.path.insert(0, str(Path(__file__).parent))
import sim_generate as sg

MAXR = 20.0


def random_world(rng):
    segs = [[0, 0, 40, 0], [40, 0, 40, 20], [40, 20, 0, 20], [0, 20, 0, 0]]
    for _ in range(rng.integers(6, 20)):
        cx, cy = rng.uniform(2, 38), rng.uniform(2, 18)
        w, h, a = rng.uniform(0.5, 6), rng.uniform(0.5, 3), rng.uniform(0, np.pi)
        c = np.array([[-w, -h], [w, -h], [w, h], [-w, h]]) / 2
        rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        c = c @ rot.T + [cx, cy]
        segs += [[*c[i], *c[(i + 1) % 4]] for i in range(4)]
    return np.array(segs, float)


def corrupt(clean, rng):
    sigma = rng.uniform(0.01, 0.12)
    out_f, drop_f = rng.uniform(0, 0.06), rng.uniform(0, 0.12)
    n = len(clean)
    r = np.where(np.isfinite(clean), clean + rng.normal(0, sigma, n), np.inf)
    bad = rng.random(n) < out_f
    r = np.where(bad, rng.uniform(0.3, MAXR, n), r)
    return np.where(rng.random(n) < drop_f, np.inf, r)


def make_data(n, seed):
    rng = np.random.default_rng(seed)
    angles = np.linspace(-np.pi, np.pi, sg.LIDAR_N, endpoint=False)
    X, Y = [], []
    for k in range(n):
        segs = sg.segments() if k % 3 == 0 else random_world(rng)
        for _ in range(20):
            pose = np.r_[
                rng.uniform(1, 39), rng.uniform(1, 19), rng.uniform(-np.pi, np.pi)
            ]
            clean = sg.raycast(pose, segs, angles, rng, sigma=0.0)
            if np.nanmin(np.where(np.isfinite(clean), clean, 99)) > 0.4:
                break
        X.append(corrupt(clean, rng).astype(np.float32))
        Y.append(clean.astype(np.float32))
    return np.array(X), np.array(Y)


class Net(nn.Module):
    def __init__(self, ch=32):
        super().__init__()
        layers, cin = [], 3
        for d in (1, 2, 4, 8, 1, 2, 4):
            layers += [
                nn.Conv1d(
                    cin, ch, 5, padding=2 * d, dilation=d, padding_mode="circular"
                ),
                nn.GELU(),
            ]
            cin = ch
        self.body = nn.Sequential(*layers)
        self.head = nn.Conv1d(ch, 2, 1)

    @staticmethod
    def features(r):
        fin = torch.isfinite(r)
        x = torch.where(fin, r, torch.zeros_like(r)) / 10.0
        # deviation from the 5-beam neighbourhood median is the key outlier cue
        pad = torch.cat([x[:, -2:], x, x[:, :2]], 1)
        win = torch.stack([pad[:, i : i + x.shape[1]] for i in range(5)], 0)
        med = win.median(0).values
        return torch.stack([x, fin.float(), (x - med) * 5], 1)

    def forward(self, r):
        o = self.head(self.body(self.features(r)))
        return o[:, 0] * 0.1, o[:, 1]  # dr (m), validity logit


def train(path, n):
    torch.manual_seed(0)
    X, Y = make_data(n, 1)
    Xt, Yt = torch.tensor(X), torch.tensor(Y)
    net = Net()
    opt = torch.optim.Adam(net.parameters(), 2e-3)
    ntr = int(0.9 * n)
    for ep in range(12):
        perm = torch.randperm(ntr)
        tot = 0.0
        for i in range(0, ntr, 64):
            b = perm[i : i + 64]
            x, y = Xt[b], Yt[b]
            dr, lg = net(x)
            valid_in = torch.isfinite(x)
            good = valid_in & torch.isfinite(y) & ((x - y).abs() < 0.3)
            reg = nn.functional.huber_loss(dr[good], (y - x)[good], delta=0.05)
            cls = nn.functional.binary_cross_entropy_with_logits(
                lg[valid_in], good[valid_in].float()
            )
            loss = reg * 20 + cls
            opt.zero_grad()
            loss.backward()
            opt.step()
            tot += loss.item()
        print(f"epoch {ep} loss {tot / (ntr / 64):.4f}", flush=True)
    torch.save(net.state_dict(), path)
    # held-out report
    net.eval()
    with torch.no_grad():
        x, y = Xt[ntr:], Yt[ntr:]
        out = denoise(net, x.numpy())
    fin = np.isfinite(y.numpy())
    for name, r in (("raw", x.numpy()), ("denoised", out)):
        both = fin & np.isfinite(r)
        e = np.abs(r - y.numpy())[both]
        print(
            f"{name}: valid-return error median {np.median(e):.3f} m, "
            f"p95 {np.percentile(e, 95):.3f} m, outliers>0.3m {np.mean(e > 0.3) * 100:.2f}%"
        )


def denoise(net, scans):
    x = torch.tensor(scans.astype(np.float32))
    res = []
    with torch.no_grad():
        for i in range(0, len(x), 256):
            dr, lg = net(x[i : i + 256])
            r = x[i : i + 256] + dr
            res.append(
                torch.where(
                    torch.isfinite(x[i : i + 256]) & (lg > 0),
                    r,
                    torch.full_like(r, float("inf")),
                )
            )
    return torch.cat(res).numpy()


def apply(model, sim, out):
    net = Net()
    net.load_state_dict(torch.load(model))
    net.eval()
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    for f in Path(sim).glob("*.tum"):
        shutil.copy(f, out / f.name)
    d = dict(np.load(Path(sim) / "data.npz"))
    d["scans"] = denoise(net, d["scans"]).astype(np.float32)
    np.savez_compressed(out / "data.npz", **d)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["train", "apply"])
    ap.add_argument("model")
    ap.add_argument("sim", nargs="?")
    ap.add_argument("out", nargs="?")
    ap.add_argument("--n", type=int, default=30000)
    a = ap.parse_args()
    if a.cmd == "train":
        train(a.model, a.n)
    else:
        apply(a.model, a.sim, a.out)
