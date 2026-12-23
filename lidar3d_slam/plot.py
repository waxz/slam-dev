"""Top view of the map and trajectories (ground truth, front end, front end + back end) and the loop edges."""

from __future__ import annotations

import argparse

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from lidar3d_slam import evaluate, se3
from run import get_data, run

ap = argparse.ArgumentParser()
ap.add_argument("--level", default="L2")
ap.add_argument("--config", default="weak")
ap.add_argument("--cache", default="/tmp/claude-0/s/840028564401/scratchpad/l3d")
ap.add_argument("--out", default="figures/lidar3d_map.png")
a = ap.parse_args()

frames, gt, boxes = get_data(a.level, 759, a.cache)
if a.config == "weak":
    kw = {
        "preprocessor": ("voxel", {"voxel": 0.7}),
        "local_map": ("window", {"n_scans": 4, "voxel": 0.5}),
        "matcher": ("p2plane", {"max_iter": 6, "planarity": 0.2}),
    }
    pipe, _, _ = run(frames, {"detector": "combined"}, "none", "constvel", 1, **kw)
else:
    pipe, _, _ = run(frames, {"detector": "combined"})
g = list(gt)
A = g[0] @ se3.inv(
    pipe.res.poses[0]
)  # first-pose alignment of the SLAM frame to the world
pose = lambda P: np.array([(A @ p)[:3, 3] for p in P])  # noqa: E731
fig, ax = plt.subplots(1, 2, figsize=(15, 6.5))
for k, (opt, title) in enumerate(
    ((False, "front end only"), (True, "front end + pose graph"))
):
    M = pipe.map_points(optimized=opt, voxel=0.15)
    M = M[(M[:, 2] > 0.2) & (M[:, 2] < 2.6)]
    M = se3.transform(A, M)
    ax[k].scatter(
        M[:, 0], M[:, 1], s=0.3, c=M[:, 2], cmap="viridis", alpha=0.6, linewidths=0
    )
    ax[k].plot(
        *np.array([x[:3, 3][:2] for x in g]).T, "g-", lw=1.2, label="ground truth"
    )
    P = pose(pipe.res.poses_opt if opt else pipe.res.poses)
    ax[k].plot(P[:, 0], P[:, 1], "r-", lw=0.9, label="estimate")
    if opt:
        for e in pipe.backend.loops:
            pi, pj = (
                (A @ pipe.backend.kfs[e.i].T_opt)[:2, 3],
                (A @ pipe.backend.kfs[e.j].T_opt)[:2, 3],
            )
            ax[k].plot([pi[0], pj[0]], [pi[1], pj[1]], "m-", lw=1.5)
    f, r = evaluate.ate(pipe.res.poses_opt if opt else pipe.res.poses, g)
    ax[k].set_title(f"{title}: ATE {f * 100:.1f} cm (rigid {r * 100:.1f} cm)")
    ax[k].set_aspect("equal")
    ax[k].legend(loc="upper right")
fig.suptitle(
    f"3-D lidar SLAM, level {a.level}, config {a.config}; map points coloured by height, magenta = verified loop edges"
)
fig.tight_layout()
import os  # noqa: E402

os.makedirs(os.path.dirname(a.out), exist_ok=True)
fig.savefig(a.out, dpi=130)
print("wrote", a.out)
