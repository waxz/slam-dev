"""Score trajectories on a real sequence whose ground truth covers only parts of the run (Stata Center data).

    python3 eval_real.py <seq_dir> est.tum:label [est.tum:label ...] --out <dir> [--name eval]

For each ground-truth segment (gaps > 1 s split them), every estimate is interpolated at the ground-truth times and
aligned at the segment's first pose (first-pose ATE: the start pose is known, nothing else), then scored:
ATE first-pose and best-rigid, error p50 / p95 / end, heading RMS, 1 s relative error. Long-term drift: the
alignment from the start of the first segment is kept and the later segments are scored with it ("carried"), which
measures what accumulated while there was no ground truth. Writes <name>.json and <name>.png (maps built from each
estimate on a ground-truth reference map, trajectories, error over time).

Ground truth is used here only (evaluation side).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"]
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return np.c_[a[:, 0], a[:, 1], a[:, 2], 2 * np.arctan2(a[:, 6], a[:, 7])]


def interp(T, tq):
    yaw = np.unwrap(T[:, 3])
    return np.c_[
        np.interp(tq, T[:, 0], T[:, 1]),
        np.interp(tq, T[:, 0], T[:, 2]),
        np.interp(tq, T[:, 0], yaw),
    ]


def se2_align(P, at, Q, aq):
    """Transform P so that its pose at index `at` equals Q's pose at index `aq`."""
    d = Q[aq, 2] - P[at, 2]
    c, s = np.cos(d), np.sin(d)
    xy = (P[:, :2] - P[at, :2]) @ np.array([[c, -s], [s, c]]).T + Q[aq, :2]
    return np.c_[xy, P[:, 2] + d]


def rigid_rmse(a, b):
    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    r = vt.T @ u.T
    if np.linalg.det(r) < 0:
        vt[-1] *= -1
        r = vt.T @ u.T
    return float(np.sqrt(np.mean(np.sum(((a - ca) @ r.T + cb - b) ** 2, 1))))


def rpe(E, G, t, delta=1.0):
    m = np.searchsorted(t, t + delta)
    ok = m < len(t)
    i, j = np.flatnonzero(ok), m[ok]

    def rel(P):
        c, s = np.cos(P[i, 2]), np.sin(P[i, 2])
        dx, dy = P[j, 0] - P[i, 0], P[j, 1] - P[i, 1]
        return np.c_[c * dx + s * dy, -s * dx + c * dy, wrap(P[j, 2] - P[i, 2])]

    re, rg = rel(E), rel(G)
    return np.hypot(*(re[:, :2] - rg[:, :2]).T), np.abs(wrap(re[:, 2] - rg[:, 2]))


def segments(gt):
    gaps = np.flatnonzero(np.diff(gt[:, 0]) > 1.0)
    return np.split(np.arange(len(gt)), gaps + 1)


def score(est, gt):
    segs = segments(gt)
    out, curves = [], []
    first = None
    for k, s in enumerate(segs):
        G = gt[s]
        t = G[:, 0]
        inside = (t >= est[0, 0]) & (t <= est[-1, 0])
        t, G = t[inside], G[inside]
        E0 = interp(est, t)
        Gp = np.c_[G[:, 1:3], np.unwrap(G[:, 3])]
        E = se2_align(E0, 0, Gp, 0)
        e = np.hypot(*(E[:, :2] - Gp[:, :2]).T)
        yaw = wrap(E[:, 2] - Gp[:, 2])
        rt, rr = rpe(E, Gp, t)
        r = {
            "segment": k + 1,
            "t0_s": float(t[0] - gt[0, 0]),
            "t1_s": float(t[-1] - gt[0, 0]),
            "ate_first_cm": float(np.sqrt(np.mean(e**2)) * 100),
            "ate_rigid_cm": rigid_rmse(E[:, :2], Gp[:, :2]) * 100,
            "err_p50_p95_end_cm": [
                float(np.percentile(e, 50) * 100),
                float(np.percentile(e, 95) * 100),
                float(e[-1] * 100),
            ],
            "yaw_rms_deg": float(np.degrees(np.sqrt(np.mean(yaw**2)))),
            "rpe1s_cm_deg": [float(rt.mean() * 100), float(np.degrees(rr.mean()))],
        }
        if (
            first is None
        ):  # the transform aligning the estimate at the first ground-truth pose of the run
            first = (E0[0].copy(), Gp[0].copy())
        else:  # carried alignment: drift accumulated since the first segment
            A = se2_align(np.vstack([first[0], E0]), 0, first[1][None], 0)[1:]
            ec = np.hypot(*(A[:, :2] - Gp[:, :2]).T)
            r["carried_ate_cm"] = float(np.sqrt(np.mean(ec**2)) * 100)
            r["carried_yaw_deg"] = float(
                np.degrees(np.mean(np.abs(wrap(A[:, 2] - Gp[:, 2]))))
            )
        out.append(r)
        curves.append((t - gt[0, 0], e, yaw))
    return out, curves


def scan_points(d, P_at, stride=4, rmax=20.0):
    pts = []
    t, ang, bt = d["t"], d["angles"], d["beam_time"]
    for i in range(0, len(t), stride):
        r = d["scans"][i].astype(float)
        ok = np.isfinite(r) & (r < rmax)
        p = P_at(t[i] + bt[ok])
        if p is None:
            continue
        th = p[:, 2] + ang[ok]
        pts.append(np.c_[p[:, 0] + r[ok] * np.cos(th), p[:, 1] + r[ok] * np.sin(th)])
    return np.vstack(pts)


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("seq")
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--out", required=True)
    ap.add_argument("--name", default="eval")
    a = ap.parse_args()
    seq, out = Path(a.seq), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    d = dict(np.load(seq / "data.npz"))
    gt = load_tum(seq / "gt.tum")
    runs = [
        (r.split(":")[0], r.split(":")[1] if ":" in r else Path(r).stem) for r in a.runs
    ]
    res = {}
    for f, lab in runs:
        est = load_tum(f)
        sc, curves = score(est, gt)
        res[lab] = {"segments": sc, "curves": curves, "est": est}
    (out / f"{a.name}.json").write_text(
        json.dumps({k: v["segments"] for k, v in res.items()}, indent=2)
    )

    # figure: one map per estimate (whole run, aligned at the first ground-truth pose) on the ground-truth map
    s0 = segments(gt)[0]

    def gt_at(tq):
        ok = (tq >= gt[s0[0], 0]) & (tq <= gt[s0[-1], 0])
        return interp(gt[s0], tq) if ok.all() else None

    ref = scan_points(d, gt_at, stride=8)
    n = len(res)
    fig = plt.figure(
        figsize=(5.2 * min(n, 3), 4.6 * (int(np.ceil(n / 3)) + 1)), dpi=110
    )
    rows = int(np.ceil(n / 3)) + 1
    gs = fig.add_gridspec(rows, 3)
    Gp0 = np.c_[gt[:, 1:3], np.unwrap(gt[:, 3])]
    for k, (lab, r) in enumerate(res.items()):
        est = r["est"]
        E0 = interp(est, np.r_[gt[0, 0]])[0]
        A = np.c_[est[:, 1:3], np.unwrap(est[:, 3])]
        A = se2_align(np.vstack([E0, A]), 0, Gp0[:1], 0)[1:]
        At = np.c_[est[:, 0], A]

        def at(tq, At=At):
            yaw = At[:, 3]
            return np.c_[
                np.interp(tq, At[:, 0], At[:, 1]),
                np.interp(tq, At[:, 0], At[:, 2]),
                np.interp(tq, At[:, 0], yaw),
            ]

        pts = scan_points(d, at, stride=8)
        ax = fig.add_subplot(gs[k // 3, k % 3])
        ax.scatter(pts[:, 0], pts[:, 1], s=0.05, color=INK, alpha=0.35, lw=0)
        ax.scatter(ref[:, 0], ref[:, 1], s=0.05, color=SERIES[1], alpha=0.25, lw=0)
        ax.plot(A[:, 0], A[:, 1], color=SERIES[k % len(SERIES)], lw=0.8)
        ax.plot(gt[:, 1], gt[:, 2], ".", color=INK2, ms=0.5)
        segtxt = "; ".join(
            f"seg {s['segment']}: {s['ate_first_cm']:.1f} cm"
            + (
                f" (carried {s['carried_ate_cm']:.0f} cm)"
                if "carried_ate_cm" in s
                else ""
            )
            for s in r["segments"]
        )
        ax.set_title(f"{lab}\n{segtxt}", fontsize=8, color=INK, loc="left")
        ax.set_aspect("equal")
        ax.tick_params(colors=INK2, labelsize=7)
    ax = fig.add_subplot(gs[rows - 1, 0:2])
    for k, (lab, r) in enumerate(res.items()):
        for j, (t, e, _y) in enumerate(r["curves"]):
            ax.plot(
                t,
                e * 100,
                color=SERIES[k % len(SERIES)],
                lw=1.0,
                label=lab if j == 0 else None,
            )
    ax.set_yscale("log")
    ax.set_xlabel("time since the first ground-truth pose (s)", fontsize=8, color=INK2)
    ax.set_ylabel(
        "position error (cm, log; each segment aligned at its start)",
        fontsize=8,
        color=INK2,
    )
    ax.legend(fontsize=7, frameon=False)
    ax.grid(True, color=GRID, lw=0.6)
    ax = fig.add_subplot(gs[rows - 1, 2])
    for k, (_lab, r) in enumerate(res.items()):
        for t, _e, y in r["curves"]:
            ax.plot(t, np.degrees(y), color=SERIES[k % len(SERIES)], lw=0.9)
    ax.axhline(0, color=INK2, lw=0.6)
    ax.set_xlabel("time (s)", fontsize=8, color=INK2)
    ax.set_ylabel("heading error (deg)", fontsize=8, color=INK2)
    ax.grid(True, color=GRID, lw=0.6)
    fig.suptitle(
        "Black: map from the estimate (aligned at the first ground-truth pose); orange: scans at "
        "ground-truth poses (segment 1); grey dots: ground truth",
        fontsize=8,
        color=INK2,
    )
    fig.tight_layout()
    fig.savefig(out / f"{a.name}.png")
    for lab, r in res.items():
        print(lab, json.dumps(r["segments"]))


if __name__ == "__main__":
    main()
