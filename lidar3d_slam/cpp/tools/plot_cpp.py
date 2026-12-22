"""Plot the C++ result: map (slam3d --map), ground truth, front-end and optimised trajectories.

python cpp/tools/plot_cpp.py PREFIX_gt.txt poses.txt poses_opt.txt map.xyz out.png [title]
"""

from __future__ import annotations

import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load(p):
    return np.loadtxt(p).reshape(-1, 4, 4)


gt, est, opt = load(sys.argv[1]), load(sys.argv[2]), load(sys.argv[3])
M = np.loadtxt(sys.argv[4])
A = gt[0] @ np.linalg.inv(
    est[0]
)  # first-pose alignment of the SLAM frame to the ground-truth frame
M = M[(M[:, 2] > 0.2) & (M[:, 2] < 2.6)] @ A[:3, :3].T + A[:3, 3]


def ate(P):
    X = np.array([(A @ p)[:3, 3] for p in P])
    return np.sqrt(np.mean(np.sum((X - gt[: len(X), :3, 3]) ** 2, axis=1))) * 100, X


fig, ax = plt.subplots(figsize=(8.5, 6.8))
ax.scatter(M[:, 0], M[:, 1], s=0.15, c=M[:, 2], cmap="viridis", alpha=0.5, linewidths=0)
ax.plot(gt[:, 0, 3], gt[:, 1, 3], "g-", lw=1.4, label="ground truth")
e0, X0 = ate(est)
e1, X1 = ate(opt)
ax.plot(X0[:, 0], X0[:, 1], "r-", lw=0.9, label=f"first estimate (ATE {e0:.1f} cm)")
ax.plot(X1[:, 0], X1[:, 1], "b-", lw=0.9, label=f"+ pose graph (ATE {e1:.1f} cm)")
ax.set_aspect("equal")
ax.legend(loc="upper left")
ax.set_title(
    sys.argv[6]
    if len(sys.argv) > 6
    else "C++ slam3d: optimised map, points coloured by height",
    fontsize=9,
)
fig.tight_layout()
fig.savefig(sys.argv[5], dpi=130)
print("wrote", sys.argv[5])
