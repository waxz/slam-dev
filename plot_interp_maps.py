"""Map + trajectory: scan matching with interpolated per-beam poses vs Cartographer."""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import beam_interp_run as bi
from evaluate import load_tum
from map_metrics import evaluate_map, first_pose_align, project

S = Path("/tmp/claude-0/s/840028564401/scratchpad/dx")
fig, axs = plt.subplots(2, 3, figsize=(17, 9.5))
for k, L in enumerate(("L1", "L2", "L3")):
    sim = S / f"nz_{L}"
    d = np.load(sim / "data.npz")
    gt = load_tum(sim / "gt.tum")
    out = S / f"bs_interp_{L}.tum"
    bi.run(sim, out, mode="interp")
    for r, (name, tum) in enumerate(
        (
            ("interpolated per-beam poses", out),
            ("Cartographer (IMU + odometry)", S / f"bs_carto_{L}/est.tum"),
        )
    ):
        tr = first_pose_align(load_tum(tum), gt)
        i = np.clip(np.searchsorted(gt[:, 0], tr[:, 0]), 0, len(gt) - 1)
        ate = np.sqrt(np.mean(np.sum((tr[:, 1:3] - gt[i, 1:3]) ** 2, 1)))
        m = evaluate_map(sim, tum, deskew=True, stride=5)
        p = project(d, tr, deskew=True, stride=5)
        ax = axs[r][k]
        ax.scatter(p[:, 0], p[:, 1], s=0.1, c="k", alpha=0.3, lw=0, rasterized=True)
        ax.plot(gt[:, 1], gt[:, 2], c="tab:green", lw=0.9, label="ground truth")
        ax.plot(tr[:, 1], tr[:, 2], c="tab:red", lw=0.9, label="estimate")
        ax.set_title(
            f"{L} {name}\nATE {ate * 100:.1f} cm, wall thickness {m['thickness_med']:.3f} m, ghost {m['ghost_frac'] * 100:.1f} %",
            fontsize=9,
        )
        ax.set_aspect("equal")
        if k == 0:
            ax.legend(fontsize=7, loc="upper right")
        if L != "L1":
            ax.set_xlim(-3, 44)
            ax.set_ylim(-3, 24)
fig.tight_layout()
fig.savefig("figures/interp_vs_cartographer.png", dpi=120)
