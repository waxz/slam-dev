"""Sanity checks for a converted Stata sequence (stata_reader.py output), before any SLAM number is trusted.

    python3 stata_check.py <seq_dir>

1. time offset between ground truth and odometry: cross-correlation of their yaw rates (+-1 s);
2. scans drawn at the ground-truth poses (per-beam times) and at first-pose-aligned odometry poses: walls must be
   crisp with ground truth if it is the laser pose and the timing is right;
3. odometry drift against ground truth (first-pose aligned, per ground-truth segment).
Writes check.png and check.json into seq_dir.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SERIES = ["#257de0", "#f47230", "#00b894"]
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def interp(tq, t, P):
    yaw = np.unwrap(P[:, 2])
    return np.c_[
        np.interp(tq, t, P[:, 0]), np.interp(tq, t, P[:, 1]), np.interp(tq, t, yaw)
    ]


def align_first(P, Q):
    """Move trajectory P so its first pose equals Q's first pose."""
    d = Q[0, 2] - P[0, 2]
    c, s = np.cos(d), np.sin(d)
    xy = (P[:, :2] - P[0, :2]) @ np.array([[c, -s], [s, c]]).T + Q[0, :2]
    return np.c_[xy, P[:, 2] + d]


def points(d, idx, poses_at):
    """World points of scans idx, each beam at its own time; poses_at(times) -> (m, 3)."""
    ang, bt = d["angles"], d["beam_time"]
    out = []
    for i in idx:
        r = d["scans"][i].astype(float)
        ok = np.isfinite(r)
        p = poses_at(d["t"][i] + bt[ok])
        th = p[:, 2] + ang[ok]
        out.append(np.c_[p[:, 0] + r[ok] * np.cos(th), p[:, 1] + r[ok] * np.sin(th)])
    return np.vstack(out)


def sharpness(pts, res=0.05):
    """Fraction of points in the most occupied 10 % of cells (higher = crisper walls)."""
    k = np.floor(pts / res).astype(np.int64)
    _, cnt = np.unique(k[:, 0] * 1000003 + k[:, 1], return_counts=True)
    cnt = np.sort(cnt)[::-1]
    return float(cnt[: max(1, len(cnt) // 10)].sum() / cnt.sum())


def main():
    seq = Path(sys.argv[1])
    d = dict(np.load(seq / "data.npz"))
    g = np.loadtxt(seq / "gt.tum", ndmin=2)
    gt = np.c_[g[:, 0], g[:, 1], g[:, 2], 2 * np.arctan2(g[:, 6], g[:, 7])]
    gaps = np.flatnonzero(np.diff(gt[:, 0]) > 1.0)
    segs = np.split(np.arange(len(gt)), gaps + 1)
    t = d["t"]
    rep = {"segments": []}

    # 1. time offset: yaw rate of ground truth against odometry (laser frame), on a 20 Hz grid
    lags = np.arange(-1.0, 1.0001, 0.01)
    best_all = []
    for s in segs:
        tt = np.arange(gt[s[0], 0] + 1.5, gt[s[-1], 0] - 1.5, 0.05)
        wg = np.gradient(np.unwrap(interp(tt, gt[s, 0], gt[s, 1:])[:, 2]), tt)
        cc = []
        for L in lags:
            wo = np.gradient(np.unwrap(interp(tt + L, t, d["odom"])[:, 2]), tt)
            cc.append(np.corrcoef(wg, wo)[0, 1])
        best_all.append((float(lags[int(np.argmax(cc))]), float(np.max(cc))))
    rep["odom_minus_gt_lag_s"] = best_all

    fig, axes = plt.subplots(1, 3, figsize=(17, 6), dpi=110)
    for k, s in enumerate(segs):
        g0, g1 = gt[s[0], 0], gt[s[-1], 0]
        idx = np.flatnonzero((t >= g0) & (t + d["beam_time"][-1] <= g1))[::4]
        gpose = lambda q, s=s: interp(q, gt[s, 0], gt[s, 1:])  # noqa: E731
        p_gt = points(d, idx, gpose)
        # odometry, aligned to the ground truth at the segment start (evaluation only)
        i0 = np.searchsorted(t, g0)
        res = {
            "t0_rel_s": float(g0 - t[0]),
            "t1_rel_s": float(g1 - t[0]),
            "scans": int(len(idx) * 4),
        }
        for key in ("odom", "odom_imu"):
            sl = slice(i0, np.searchsorted(t, g1))
            Q = gpose(t[sl])
            P = align_first(d[key][sl], Q)
            e = np.hypot(*(P[:, :2] - Q[:, :2]).T)
            res[f"{key}_ate_m"] = float(np.sqrt(np.mean(e**2)))
            res[f"{key}_final_m"] = float(e[-1])
            res[f"{key}_yaw_final_deg"] = float(np.degrees(wrap(P[-1, 2] - Q[-1, 2])))
            if key == "odom":
                opose = lambda q, sl=sl, P=P: interp(q, t[sl], P)  # noqa: E731
                p_od = points(d, idx, opose)
        res["sharpness_gt"] = sharpness(p_gt)
        res["sharpness_odom"] = sharpness(p_od)
        rep["segments"].append(res)
        ax = axes[k] if k < 2 else axes[1]
        ax.scatter(
            p_od[:, 0],
            p_od[:, 1],
            s=0.05,
            color=SERIES[1],
            alpha=0.25,
            lw=0,
            label="scans at odometry poses",
        )
        ax.scatter(
            p_gt[:, 0],
            p_gt[:, 1],
            s=0.05,
            color=INK,
            alpha=0.4,
            lw=0,
            label="scans at ground-truth poses",
        )
        ax.plot(
            gt[s, 1], gt[s, 2], color=SERIES[0], lw=1, label="ground-truth laser path"
        )
        ax.set_aspect("equal")
        ax.set_title(
            f"segment {k + 1}: {res['t0_rel_s']:.0f}-{res['t1_rel_s']:.0f} s",
            fontsize=9,
            color=INK,
            loc="left",
        )
        ax.legend(fontsize=7, frameon=False, markerscale=40, loc="lower left")
        ax.tick_params(colors=INK2, labelsize=7)
    ax = axes[2]
    for k, (lag, _c) in enumerate(best_all):
        ax.axvline(lag, color=SERIES[k], lw=0.8, ls="--")
    for k, s in enumerate(segs):
        tt = np.arange(gt[s[0], 0] + 1.5, gt[s[-1], 0] - 1.5, 0.05)
        wg = np.gradient(np.unwrap(interp(tt, gt[s, 0], gt[s, 1:])[:, 2]), tt)
        cc = [
            np.corrcoef(
                wg, np.gradient(np.unwrap(interp(tt + L, t, d["odom"])[:, 2]), tt)
            )[0, 1]
            for L in lags
        ]
        ax.plot(lags, cc, color=SERIES[k], lw=1.2, label=f"segment {k + 1}")
    ax.set_xlabel("odometry time shift (s)", fontsize=8, color=INK2)
    ax.set_ylabel("yaw-rate correlation with ground truth", fontsize=8, color=INK2)
    ax.set_title(
        "Time offset between odometry and ground truth",
        fontsize=9,
        color=INK,
        loc="left",
    )
    ax.legend(fontsize=7, frameon=False)
    ax.grid(True, color=GRID, lw=0.6)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    fig.tight_layout()
    fig.savefig(seq / "check.png")
    (seq / "check.json").write_text(json.dumps(rep, indent=2))
    print(json.dumps(rep, indent=2))


if __name__ == "__main__":
    main()
