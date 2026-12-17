"""Plot a simulated lifelong session: stored map, true changes, and the decisions coloured by the truth.

    python3 plot_lifelong_sim.py <mapsim_dir> <out.png>

Uses lifelong_experiment.sh's outputs in <mapsim_dir>/ll (perfect stored map and SLAM map A, changed session B').
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree

INK, INK2 = "#191919", "#666666"
GONE, WRONG, ADDED, TRAJ = "#d03b3b", "#7d3ac1", "#00b894", "#257de0"


def load_log(p):
    rows = [ln.split() for ln in Path(p).read_text().splitlines() if ln]
    R = np.array([[float(r[1]), float(r[2])] for r in rows if r[0] == "R"]).reshape(-1, 2)
    A = np.array([[float(r[1]), float(r[2])] for r in rows if r[0] == "A"]).reshape(-1, 2)
    return R, A


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mapsim")
    ap.add_argument("out")
    a = ap.parse_args()
    M = Path(a.mapsim)
    L = M / "ll"
    chg = json.loads((L / "chg2" / "changes.json").read_text())
    W1 = cKDTree(np.fromfile(L / "chg2" / "world.f32", "<f4").reshape(-1, 2))
    fig, axs = plt.subplots(1, 2, figsize=(16, 6.8))
    for ax, (title, stored, log, tol, traj) in zip(axs, (
            ("stored map = perfect map", M / "rec1" / "oracle.f32", L / "map_oB.f32.log", 0.08, L / "B_o_ll.tum"),
            ("stored map = SLAM map A", M / "map_slam.f32", L / "map_AB.f32.log", 0.2, L / "B_A_ll.tum")), strict=True):
        S = np.fromfile(stored, "<f4").reshape(-1, 2)[::25]
        R, A = load_log(log)
        wrong = W1.query(R)[0] < tol if len(R) else np.zeros(0, bool)
        ax.scatter(S[:, 0], S[:, 1], s=0.15, color="#9a9a9a", lw=0, rasterized=True, label="stored map")
        for c in chg["removed"]:
            ax.add_patch(plt.Circle((c["x"], c["y"]), c["r"], fill=False, color=GONE, lw=0.8))
        for c in chg["added"]:
            ax.add_patch(plt.Rectangle((c["x"] - 0.3, c["y"] - 0.3), 0.6, 0.6, fill=False, color=ADDED, lw=0.8))
        ax.scatter(R[~wrong, 0], R[~wrong, 1], s=2, color=GONE, lw=0, label=f"removed, truly gone ({(~wrong).sum()} cells)")
        ax.scatter(R[wrong, 0], R[wrong, 1], s=2, color=WRONG, lw=0, label=f"removed, WRONG: still there ({wrong.sum()} cells)")
        ax.scatter(A[:, 0], A[:, 1], s=2, color=ADDED, lw=0, label=f"added ({len(A)} cells)")
        T = np.loadtxt(traj)
        ax.plot(T[:, 1], T[:, 2], color=TRAJ, lw=0.7, label="session B' (lifelong)")
        ax.plot([], [], "o", mfc="none", color=GONE, label="true removed chunk (circle)")
        ax.plot([], [], "s", mfc="none", color=ADDED, label="true added box (square)")
        ax.set_aspect("equal")
        ax.set_title(f"simulated changed world, {title}", fontsize=9, loc="left", color=INK)
        ax.legend(fontsize=7, frameon=False, markerscale=3, loc="lower right")
        ax.tick_params(colors=INK2, labelsize=7)
    fig.tight_layout()
    fig.savefig(a.out, dpi=150)


if __name__ == "__main__":
    main()
