"""Maps and trajectories of the runs map_verify.py checked (verify_all.sh): per dataset, one panel per method with the
map built by placing every scan along that method's trajectory (map_quality.build_map: each beam at its own time) and
the trajectory on top; the title gives the ground-truth error and the tier-1 verdict from <verify>/<label>.json.

With a ground-truth trajectory (Stata, the simulated recording) every method is first aligned rigidly to it (as
map_verify's tier 2: Umeyama, no scale), so all panels share the ground truth's frame: the ground-truth map is the
reference panel, the ground truth is drawn dashed on each panel, and a second figure overlays every trajectory with
its position error over time. Without one (the Freiburg logs: relations only) each panel stays in its own frame.

    python3 plot_verify_maps.py [--verify /mnt/disk-1/datasets/verify] [--only stata sim intel ...]

Writes <verify>/maps_<dataset>.png and, with ground truth, <verify>/traj_<dataset>.png.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import map_quality as MQ
import matplotlib.pyplot as plt
import numpy as np
from map_verify import load_tum, pose_at

D = Path("/mnt/disk-1/datasets/freiburg")
Q = Path("/mnt/disk-1/datasets/stata/seq/2012-01-27-07-37-01")
M = Path("/mnt/disk-1/datasets/stata/mapsim")

# the runs, as verify_all.sh checks them: dataset -> (sequence dir, ground truth or None, [(label suffix, trajectory)])
FREIBURG_RUNS = [("odometry", "odom"), ("front_end", "front"), ("ours_slam", "lc_fixed"), ("cartographer", "cartocsm_global")]
SETS = {n: (D / n, None, [(lab, D / n / f"{stem}.tum") for lab, stem in FREIBURG_RUNS])
        for n in ("intel", "fr079", "aces", "mit-killian", "mit-csail")}
SETS["stata"] = (Q, Q / "gt.tum", [("ours_slam", Q / "runs/ct_slam_g.tum"),
                                   ("ours_kfmap_noloop", Q / "runs/k_kfmap.tum"),
                                   ("cartographer_tuned", Q / "runs/carto_tuned_global.tum"),
                                   ("cartographer_default", Q / "runs/carto_default_global.tum")])
SETS["sim"] = (M / "rec1", M / "rec1/gt.tum", [("front_end", M / "A_front.tum"), ("ours_slam", M / "A_slam.tum")])

# a method keeps its colour in every figure
COLOR = {"odometry": "#8c8c8c", "front_end": "#257de0", "ours_slam": "#f47230", "ours_kfmap_noloop": "#9b59b6",
         "cartographer": "#00a884", "cartographer_tuned": "#00a884", "cartographer_default": "#d4a000"}
INK, INK2, GT = "#191919", "#666666", "#191919"
MAX_POINTS = 600_000  # drawn per panel (a random subset of the map's points)


def align_rigid(T, G):
    """T (t, x, y, yaw) moved into G's frame by the rigid fit over their common times (as map_verify's tier 2)."""
    t = G[:, 0]
    tq = t[(t >= T[0, 0]) & (t <= T[-1, 0])]
    E, Gq = pose_at(T, tq), pose_at(G, tq)
    ma, mb = E[:, :2].mean(0), Gq[:, :2].mean(0)
    U, _, Vt = np.linalg.svd((E[:, :2] - ma).T @ (Gq[:, :2] - mb))
    R = Vt.T @ np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    dth = np.arctan2(R[1, 0], R[0, 0])
    out = T.copy()
    out[:, 1:3] = (T[:, 1:3] - ma) @ R.T + mb
    out[:, 3] = T[:, 3] + dth
    return out


def windows_of(G, gap=1.0):
    """The ground truth's stretches without a gap longer than `gap` s: (start, end) times."""
    t = G[:, 0]
    cut = np.flatnonzero(np.diff(t) > gap)
    starts, ends = np.r_[t[0], t[cut + 1]], np.r_[t[cut], t[-1]]
    return list(zip(starts, ends, strict=True))


def broken(x, y, t, gap=1.0):
    """x, y with NaN where t jumps by more than `gap` s: a line drawn from them breaks at the gaps."""
    k = np.flatnonzero(np.diff(t) > gap) + 1
    return np.insert(np.asarray(x, float), k, np.nan), np.insert(np.asarray(y, float), k, np.nan)


def error_over_time(T, G):
    t = G[:, 0]
    tq = t[(t >= T[0, 0]) & (t <= T[-1, 0])]
    return tq - G[0, 0], np.hypot(*(pose_at(T, tq)[:, :2] - pose_at(G, tq)[:, :2]).T)


def subset(P, rng):
    return P if len(P) <= MAX_POINTS else P[rng.choice(len(P), MAX_POINTS, replace=False)]


def report(verify, label):
    f = verify / f"{label}.json"
    if not f.exists():
        return None, "not verified"
    r = json.loads(f.read_text())
    t2 = r.get("tier2", {})
    if "relations_trans_m" in t2:
        err = f"relations {t2['relations_trans_m'] * 100:.1f} cm"
    elif "ate_rigid_cm_rmse" in t2:
        err = f"ATE {t2['ate_rigid_cm_rmse']:.1f} cm (rigid)"
    else:
        err = "no ground truth"
    return r, f"{err} · tier 1: {r['verdict']}"


def frame(ax, P):
    lo, hi = np.percentile(P, 0.5, axis=0), np.percentile(P, 99.5, axis=0)
    pad = 0.04 * (hi - lo).max()
    ax.set_xlim(lo[0] - pad, hi[0] + pad)
    ax.set_ylim(lo[1] - pad, hi[1] + pad)
    ax.set_aspect("equal")
    ax.tick_params(colors=INK2, labelsize=6)
    for s in ax.spines.values():
        s.set_color("#cccccc")


def plot_set(name, verify, rng):
    seq, gt, runs = SETS[name]
    runs = [(lab, f) for lab, f in runs if f.exists()]
    with np.load(seq / "data.npz") as z:
        d = {k: z[k] for k in ("t", "scans", "angles", "beam_time") if k in z.files}
    if "beam_time" not in d:
        d["beam_time"] = np.zeros(len(d["angles"]))
    G = load_tum(gt) if gt is not None else None
    stride = 2 if len(d["t"]) < 20000 else 4
    panels = []  # (title, colour, trajectory, points)
    if G is not None:
        win = windows_of(G)  # scans only where the ground truth is (not along the straight line across a gap)
        gap_s = sum(b - a for a, b in zip([w[1] for w in win[:-1]], [w[0] for w in win[1:]], strict=True))
        title = "ground truth: the reference map" + (f"\n(no ground truth for {gap_s:.0f} s: those scans left out)"
                                                     if gap_s > 1 else "")
        panels.append((title, GT, G, MQ.build_map(d, G, stride, 20.0, win)))
    trajs = {}
    for lab, f in runs:
        T = load_tum(f)
        if G is not None:
            T = align_rigid(T, G)
        trajs[lab] = T
        _, sub = report(verify, f"{name}_{lab}")
        panels.append((f"{lab}\n{sub}", COLOR.get(lab, "#257de0"), T, MQ.build_map(d, T, stride, 20.0, None)))
        print(f"  {name}_{lab}: {len(panels[-1][3])} map points")

    n = len(panels)
    cols = min(n, 3)
    rows = (n + cols - 1) // cols
    fig, axs = plt.subplots(rows, cols, figsize=(6.0 * cols, 5.4 * rows), squeeze=False)
    ref = panels[0][3]
    every = np.vstack([subset(P, rng)[:100_000] for *_, P in panels])  # with ground truth: one view for all panels
    for k, (title, col, T, P) in enumerate(panels):
        ax = axs[k // cols, k % cols]
        Ps = subset(P, rng)
        ax.scatter(Ps[:, 0], Ps[:, 1], s=0.04, color=INK, alpha=0.45, lw=0, rasterized=True)
        if G is not None and T is not G:
            ax.plot(*broken(G[:, 1], G[:, 2], G[:, 0]), color=GT, lw=0.8, ls=(0, (4, 3)), alpha=0.7, label="ground truth")
        ax.plot(*broken(T[:, 1], T[:, 2], T[:, 0]), color=col, lw=1.1, label="trajectory" if T is not G else "ground truth")
        ax.plot(T[0, 1], T[0, 2], "o", color=col, ms=4)
        frame(ax, every if G is not None else P)
        ax.set_title(f"{name}: {title}", fontsize=8.5, loc="left", color=INK)
        if k == 1 and G is not None:
            ax.legend(fontsize=7, loc="lower right", frameon=False)
    for k in range(n, rows * cols):
        axs[k // cols, k % cols].set_axis_off()
    head = ("aligned rigidly to the ground truth; dashed: the ground truth" if G is not None
            else "each in its own frame: no ground-truth trajectory, relations only")
    fig.suptitle(f"{name}: the map built along each method's trajectory ({head})", fontsize=10, color=INK, x=0.01,
                 ha="left")
    fig.tight_layout()
    out = verify / f"maps_{name}.png"
    fig.savefig(out, dpi=130)
    plt.close(fig)
    print(f"wrote {out}")

    if G is None:
        return
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(15, 6), gridspec_kw={"width_ratios": [1.15, 1]})
    Ps = subset(ref, rng)
    a1.scatter(Ps[:, 0], Ps[:, 1], s=0.03, color="#b0b0b0", alpha=0.5, lw=0, rasterized=True)
    a1.plot(*broken(G[:, 1], G[:, 2], G[:, 0]), color=GT, lw=1.2, ls=(0, (4, 3)), label="ground truth")
    for lab, T in trajs.items():
        rr, _ = report(verify, f"{name}_{lab}")
        ate = rr["tier2"].get("ate_rigid_cm_rmse") if rr else None
        a1.plot(T[:, 1], T[:, 2], color=COLOR.get(lab, "#257de0"), lw=1.0,
                label=lab + ("" if ate is None else f" (ATE {ate:.1f} cm)"))
        te, e = error_over_time(T, G)
        a2.plot(*broken(te, e * 100, te), color=COLOR.get(lab, "#257de0"), lw=1.0, label=lab)
    frame(a1, every)
    a1.legend(fontsize=7.5, loc="best", frameon=False)
    a1.set_title(f"{name}: trajectories, aligned rigidly to the ground truth (over its map)", fontsize=9, loc="left",
                 color=INK)
    a2.set_xlabel("time (s)", fontsize=8, color=INK2)
    a2.set_ylabel("position error (cm)", fontsize=8, color=INK2)
    a2.set_ylim(bottom=0)
    a2.grid(color="#eeeeee", lw=0.6)
    a2.tick_params(colors=INK2, labelsize=7)
    for s in ("top", "right"):
        a2.spines[s].set_visible(False)
    a2.legend(fontsize=7.5, frameon=False)
    a2.set_title(f"{name}: position error against the ground truth over time (breaks: no ground truth)", fontsize=9,
                 loc="left", color=INK)
    fig.tight_layout()
    out = verify / f"traj_{name}.png"
    fig.savefig(out, dpi=130)
    plt.close(fig)
    print(f"wrote {out}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--verify", default="/mnt/disk-1/datasets/verify")
    ap.add_argument("--only", nargs="+", choices=list(SETS))
    a = ap.parse_args()
    rng = np.random.default_rng(0)
    for name in a.only or list(SETS):
        print(name)
        plot_set(name, Path(a.verify), rng)


if __name__ == "__main__":
    main()
