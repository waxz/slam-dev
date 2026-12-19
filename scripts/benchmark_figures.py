"""Benchmark figures and metrics: for each dataset, the map (the scans placed along the SLAM trajectory) with the
trajectory on top and, where the dataset has one, the ground truth; and the error with the definitions of the README.

    python3 benchmark_figures.py <out_dir> name=<data_dir>:<est.tum> [...] [--title-note "..."]

data_dir holds scans_odom_imu_bt.bin and either a ground truth (gt.tum) or, for the Freiburg logs, the relations
(<freiburg>/raw/<name>.relations, found next to the data). Writes <out_dir>/<name>.png, <out_dir>/all.png (a grid) and
<out_dir>/metrics.json.

Metrics (README, "Error metrics"):
  relations (Freiburg): e_ij = delta*_ij^-1 delta_ij, delta_ij = x_i^-1 x_j (Kuemmerle et al. 2009, Eq. 4);
                        translation |e_xy| and rotation |e_theta|, mean +- std, max, mean of the square
  ATE (ground truth):   position RMSE after the best rigid 2-D fit (Horn / Umeyama, no scale), the estimate
                        interpolated at the ground truth's stamps
  RPE (ground truth):   for every pair (i, j) whose ground-truth path between them is d metres (d = 1, 10):
                        |(x_i^-1 x_j)_xy - (g_i^-1 g_j)_xy|, mean (also as % of d), and the rotation error
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import eval_relations as ER

TRAJ, GT, MAP, INK, INK2 = "#f47230", "#15803d", "#8a8f98", "#191919", "#666666"


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def read_bin(p):
    """The SLAM input: stamps, beam angles, ranges (cpp_frontend/scan_file.hpp)."""
    with open(p, "rb") as f:
        n, nb = np.fromfile(f, "<i4", 2)
        np.fromfile(f, "<f8", 1)
        t = np.fromfile(f, "<f8", n)
        ang = np.fromfile(f, "<f8", nb)
        np.fromfile(f, "<f8", nb)
        scans = np.fromfile(f, "<f4", n * nb).reshape(n, nb)
    return t, ang, scans


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def map_points(t, ang, scans, te, E, every=3, max_pts=400_000, rmax=25.0):
    bstride = max(1, len(ang) // 180)
    out = []
    for i in range(0, len(t), every):
        k = np.searchsorted(te, t[i])
        if k >= len(te) or abs(te[k] - t[i]) > 1e-3:
            continue
        r = scans[i, ::bstride].astype(float)
        a = ang[::bstride]
        ok = np.isfinite(r) & (r < rmax) & (r > 0.05)
        x, y, th = E[k]
        out.append(np.c_[x + r[ok] * np.cos(th + a[ok]), y + r[ok] * np.sin(th + a[ok])])
    P = np.vstack(out) if out else np.zeros((0, 2))
    if len(P) > max_pts:
        P = P[np.random.default_rng(0).choice(len(P), max_pts, replace=False)]
    return P


def rigid_fit(A, B):
    """R, t minimising |R A + t - B| (2-D, no scale)."""
    ma, mb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb))
    R = Vt.T @ np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    return R, mb - R @ ma


def gt_metrics(gt_path, te, E):
    """ATE (RMSE after the best rigid fit) and RPE over 1 m and 10 m of ground-truth path; also the fit, to draw the
    ground truth in the estimate's frame."""
    tg, G = load_tum(gt_path)
    m = (tg >= te[0]) & (tg <= te[-1])
    tq, Gq = tg[m], G[m]
    Eq = np.c_[[np.interp(tq, te, E[:, k]) for k in range(3)]].T
    R, tr = rigid_fit(Eq[:, :2], Gq[:, :2])
    ate = np.hypot(*((Eq[:, :2] @ R.T + tr) - Gq[:, :2]).T)
    out = {"poses": int(len(tq)), "ate_rmse_m": float(np.sqrt((ate**2).mean())), "ate_max_m": float(ate.max())}
    path = np.r_[0, np.cumsum(np.hypot(*np.diff(Gq[:, :2], axis=0).T))]
    for d in (1.0, 10.0):
        j = np.searchsorted(path, path + d)
        ok = j < len(path)
        i, j = np.flatnonzero(ok), j[ok]
        if len(i) < 5:
            continue
        i = i[:: max(1, len(i) // 5000)]
        j = np.searchsorted(path, path[i] + d)

        def rel(P):
            c, s = np.cos(P[i, 2]), np.sin(P[i, 2])
            dx, dy = P[j, 0] - P[i, 0], P[j, 1] - P[i, 1]
            return np.c_[c * dx + s * dy, -s * dx + c * dy], wrap(P[j, 2] - P[i, 2])

        (re, rre), (rg, rrg) = rel(Eq), rel(Gq)
        et = np.hypot(*(re - rg).T)
        out[f"rpe_{d:g}m"] = {"trans_m": float(et.mean()), "pct": float(100 * et.mean() / d),
                              "rot_deg": float(np.degrees(np.abs(wrap(rre - rrg))).mean()), "pairs": int(len(i))}
    # the ground truth in the estimate's frame (the inverse of the fit), for the figure
    Ginv = (G[:, :2] - tr) @ R
    return out, Ginv


def panel(ax, name, P, E, Gplot, label):
    ax.scatter(P[:, 0], P[:, 1], s=0.08, c=MAP, linewidths=0, rasterized=True)
    ax.plot(E[:, 0], E[:, 1], color=TRAJ, lw=1.1, label="SLAM trajectory")
    if Gplot is not None:
        ax.plot(Gplot[:, 0], Gplot[:, 1], color=GT, lw=0.6, label="ground truth (best rigid fit)")
    ax.set_aspect("equal")
    ax.set_xticks([]), ax.set_yticks([])
    for s in ax.spines.values():
        s.set_color("#dddddd")
    ax.set_title(name, fontsize=10, color=INK, loc="left", pad=3)
    ax.text(0.0, -0.02, label, transform=ax.transAxes, fontsize=7.5, color=INK2, va="top")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("runs", nargs="+", help="name=<data_dir>:<est.tum>")
    ap.add_argument("--freiburg-raw", default="/mnt/disk-1/datasets/freiburg/raw")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rows, panels = {}, []
    for spec in a.runs:
        name, rest = spec.split("=", 1)
        data, est = rest.split(":", 1)
        data = Path(data)
        t, ang, scans = read_bin(data / "scans_odom_imu_bt.bin")
        te, E = load_tum(est)
        P = map_points(t, ang, scans, te, E)
        Gplot, m = None, {"dataset": name}
        rel = Path(a.freiburg_raw) / f"{name}.relations"
        if (data / "gt.tum").exists():
            g, Gplot = gt_metrics(data / "gt.tum", te, E)
            m.update(reference="ground truth", **g)
            label = f"ATE {100 * g['ate_rmse_m']:.1f} cm · RPE 1 m {100 * g['rpe_1m']['trans_m']:.1f} cm"
            if "rpe_10m" in g:
                label += f" · RPE 10 m {100 * g['rpe_10m']['trans_m']:.1f} cm"
        elif rel.exists():
            s = ER.score(str(rel), est)
            m.update(reference="relations", **s)
            label = f"relations: {100 * s['trans_m_mean_std'][0]:.2f} cm / {s['rot_deg_mean_std'][0]:.2f}°"
        else:
            m["reference"] = None
            label = "no reference"
        rows[name] = m
        fig, ax = plt.subplots(figsize=(6.4, 5.2))
        panel(ax, name, P, E, Gplot, label)
        if Gplot is not None:
            ax.legend(loc="upper right", fontsize=7, frameon=False)
        fig.savefig(out / f"{name}.png", dpi=150, bbox_inches="tight")
        plt.close(fig)
        panels.append((name, P, E, Gplot, label))
        print(name, label, flush=True)
    cols = 4
    nrow = (len(panels) + cols - 1) // cols
    fig, axs = plt.subplots(nrow, cols, figsize=(4.2 * cols, 3.7 * nrow))
    for ax in np.ravel(axs):
        ax.axis("off")
    for ax, p in zip(np.ravel(axs), panels):
        ax.axis("on")
        panel(ax, *p)
    h = [plt.Line2D([], [], color=TRAJ, lw=1.4), plt.Line2D([], [], color=GT, lw=1.0)]
    fig.legend(h, ["SLAM trajectory (map: the scans placed along it)", "ground truth, best rigid fit (where the dataset has one)"],
               loc="lower center", ncol=2, frameon=False, fontsize=9)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(out / "all.png", dpi=110, bbox_inches="tight")
    (out / "metrics.json").write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()
