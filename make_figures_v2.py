"""Map and trajectory figure for Cartographer runs on the corrected simulator.

usage: make_figures_v2.py OUT.png  (reads the runs listed in CASES)
"""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from evaluate import load_tum
from map_metrics import first_pose_align, project

S = Path("/tmp/claude-0/s/840028564401/scratchpad/dx")
CASES = [
    ("Flat scans, no odometry", "z_flat", "d_flat_none", False),
    ("Flat scans, IMU+encoder odometry", "z_flat", "d_flat_imu_enc", False),
    ("Skewed scans, no odometry, deskewed", "z_def", "d_skew_none", True),
    ("Skewed scans, no odometry, raw", "z_def", "d_skew_none", False),
]


def main(out):
    fig, ax = plt.subplots(
        2, len(CASES), figsize=(5 * len(CASES), 6.2), layout="constrained"
    )
    for c, (title, sim, run, dk) in enumerate(CASES):
        d = np.load(S / sim / "data.npz")
        gt = load_tum(S / sim / "gt.tum")
        est = first_pose_align(load_tum(S / run / "est.tum"), gt)
        gi = (
            np.interp(est[:, 0], gt[:, 0], gt[:, 1]),
            np.interp(est[:, 0], gt[:, 0], gt[:, 2]),
        )
        err = np.hypot(est[:, 1] - gi[0], est[:, 2] - gi[1])
        a = ax[0, c]
        a.plot(gt[:, 1], gt[:, 2], color="0.75", lw=5, zorder=1, label="ground truth")
        sc = a.scatter(
            est[:, 1], est[:, 2], c=err, s=5, cmap="viridis", vmin=0, vmax=0.3, zorder=3
        )
        a.plot(*gt[0, 1:3], "k*", ms=12, label="start")
        a.set_title(
            f"{title}\nposition error rms {np.sqrt((err**2).mean()) * 100:.1f} cm"
        )
        a.set_aspect("equal")
        if c == 0:
            a.legend(loc="lower right", fontsize=8)
        pts = project(d, est, deskew=dk, stride=2)
        b = ax[1, c]
        b.hist2d(
            pts[:, 0],
            pts[:, 1],
            bins=[800, 400],
            range=[[0, 40], [0, 20]],
            cmap="Greys",
            norm=matplotlib.colors.LogNorm(vmin=1, vmax=50),
        )
        for s in d["segs"]:
            b.plot([s[0], s[2]], [s[1], s[3]], color="tab:red", lw=0.5, alpha=0.8)
        b.set_aspect("equal")
        b.set_title("map from estimated poses (black) vs true walls (red)", fontsize=9)
    fig.colorbar(sc, ax=ax[0, :], shrink=0.7, label="position error (m)")
    fig.savefig(out, dpi=110, bbox_inches="tight")


if __name__ == "__main__":
    main(sys.argv[1])
