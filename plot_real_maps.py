"""Maps and trajectories on a real sequence: an occupancy map built from each estimate over the whole run, with its
trajectory and the ground-truth segments.

    python3 plot_real_maps.py <seq_dir> est.tum:label [...] --out map.png [--res 0.05] [--stride 2]

Each estimate is aligned to the ground truth at the first ground-truth pose only (rigid, one pose), so drift stays
visible: a blurred or doubled wall is the estimate's error. Ground truth is used for that alignment and the dashed
reference path only (evaluation side).
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#6a4ce2"]
INK, INK2 = "#191919", "#666666"


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return np.c_[a[:, 0], a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def at(T, tq):
    return np.c_[
        np.interp(tq, T[:, 0], T[:, 1]),
        np.interp(tq, T[:, 0], T[:, 2]),
        np.interp(tq, T[:, 0], T[:, 3]),
    ]


def align_first(T, gt):
    """Rigid transform moving T so that its pose at gt's first time equals gt's first pose."""
    t0 = gt[0, 0]
    e0, g0 = at(T, np.r_[t0])[0], gt[0, 1:4]
    d = g0[2] - e0[2]
    c, s = np.cos(d), np.sin(d)
    xy = (T[:, 1:3] - e0[:2]) @ np.array([[c, -s], [s, c]]).T + g0[:2]
    return np.c_[T[:, 0], xy, T[:, 3] + d]


def grid(d, T, res, stride, bounds):
    x0, y0, x1, y1 = bounds
    nx, ny = int((x1 - x0) / res) + 1, int((y1 - y0) / res) + 1
    H = np.zeros((ny, nx), np.float32)
    t, ang, bt, R = d["t"], d["angles"], d["beam_time"], d["scans"]
    for i in range(0, len(t), stride):
        if t[i] < T[0, 0] or t[i] > T[-1, 0]:
            continue
        r = R[i].astype(float)
        ok = np.isfinite(r) & (r > 0.2) & (r < 20)
        p = at(T, t[i] + bt[ok])
        th = p[:, 2] + ang[ok]
        X, Y = p[:, 0] + r[ok] * np.cos(th), p[:, 1] + r[ok] * np.sin(th)
        ix, iy = ((X - x0) / res).astype(int), ((Y - y0) / res).astype(int)
        m = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        np.add.at(H, (iy[m], ix[m]), 1)
    return H


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("seq")
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--out", required=True)
    ap.add_argument("--res", type=float, default=0.05)
    ap.add_argument("--stride", type=int, default=2)
    a = ap.parse_args()
    seq = Path(a.seq)
    d = np.load(seq / "data.npz")
    gt = load_tum(seq / "gt.tum")
    segs = np.split(np.arange(len(gt)), np.flatnonzero(np.diff(gt[:, 0]) > 1.0) + 1)
    runs = []
    for r in a.runs:
        f, lab = ([*r.split(":", 1), Path(r).stem])[:2]
        runs.append((lab, align_first(load_tum(f), gt)))
    allxy = np.vstack([T[:, 1:3] for _, T in runs] + [gt[:, 1:3]])
    lo, hi = allxy.min(0) - 12, allxy.max(0) + 12
    bounds = (lo[0], lo[1], hi[0], hi[1])
    n = len(runs)
    cols = min(n, 2)
    rows = int(np.ceil(n / cols)) + 1
    W = 8.0 * cols
    fig = plt.figure(figsize=(W, 7.2 * rows), dpi=110)
    gs = fig.add_gridspec(rows, cols)
    for k, (lab, T) in enumerate(runs):
        H = grid(d, T, a.res, a.stride, bounds)
        ax = fig.add_subplot(gs[k // cols, k % cols])
        img = np.log1p(H)
        ax.imshow(
            img,
            origin="lower",
            cmap="Greys",
            extent=(bounds[0], bounds[2], bounds[1], bounds[3]),
            vmin=0,
            vmax=np.percentile(img[img > 0], 99) if (img > 0).any() else 1,
            interpolation="nearest",
        )
        ax.plot(
            T[:, 1],
            T[:, 2],
            color=SERIES[k % len(SERIES)],
            lw=1.2,
            label=f"{lab} trajectory",
        )
        for j, s in enumerate(segs):
            ax.plot(
                gt[s, 1],
                gt[s, 2],
                "--",
                color=INK,
                lw=1.0,
                label="ground truth" if j == 0 else None,
            )
        ax.plot(T[0, 1], T[0, 2], "o", color=SERIES[k % len(SERIES)], ms=5)
        ax.set_title(
            f"{lab}: map from its own trajectory (whole run)",
            fontsize=10,
            color=INK,
            loc="left",
        )
        ax.set_aspect("equal")
        ax.set_xlim(bounds[0], bounds[2])
        ax.set_ylim(bounds[1], bounds[3])
        ax.tick_params(colors=INK2, labelsize=7)
        ax.legend(fontsize=8, frameon=False, loc="lower right")
    ax = fig.add_subplot(gs[rows - 1, :])
    for j, s in enumerate(segs):
        ax.plot(
            gt[s, 1],
            gt[s, 2],
            "--",
            color=INK,
            lw=1.6,
            label="ground truth" if j == 0 else None,
        )
    for k, (lab, T) in enumerate(runs):
        ax.plot(T[:, 1], T[:, 2], color=SERIES[k % len(SERIES)], lw=1.1, label=lab)
    ax.set_aspect("equal")
    ax.set_title(
        "Trajectories (aligned at the first ground-truth pose; dashed: ground-truth segments)",
        fontsize=10,
        color=INK,
        loc="left",
    )
    ax.tick_params(colors=INK2, labelsize=7)
    ax.legend(fontsize=8, frameon=False)
    ax.grid(True, color="#e6e6e6", lw=0.6)
    fig.tight_layout()
    fig.savefig(a.out)
    print(a.out)


if __name__ == "__main__":
    main()
