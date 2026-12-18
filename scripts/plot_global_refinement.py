"""Figure: why global map refinement fails on the repetitive warehouse, and what fixes it."""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "baselines" / "cartographer_ros"))
import constraint_audit as ca

S = "/tmp/claude-0/s/840028564401/scratchpad/dx/"
A, nodes, subs, gtn, first = ca.audit(
    S + "gm_default/bag.pbstream", S + "gm_default/est.tum", S + "w_full/gt.tum"
)
inter = A[A[:, 2] == 1]
bad = (inter[:, 3] > 0.3) | (inter[:, 4] > np.radians(5))
fig, ax = plt.subplots(1, 3, figsize=(17, 5.4))
a = ax[0]
a.plot(gtn[:, 0], gtn[:, 1], c="0.6", lw=1)
rng = np.random.default_rng(0)
for sel, col, lab in (
    (~bad, "tab:green", "true loop closures"),
    (bad, "tab:red", "false loop closures"),
):
    idx = np.flatnonzero(sel)
    idx = rng.choice(idx, min(250, len(idx)), replace=False)
    for k in idx:
        p, q = gtn[int(inter[k, 8])], gtn[int(inter[k, 1])]
        a.plot([p[0], q[0]], [p[1], q[1]], c=col, lw=0.4, alpha=0.5)
    a.plot([], [], c=col, label=f"{lab} ({sel.sum()})")
a.set_aspect("equal")
a.legend(fontsize=8)
a.set_title(
    "constraints between submap origin and node (ground-truth positions)\n250 random lines per class",
    fontsize=9,
)
b = ax[1]
b.hist(inter[bad, 3], bins=np.arange(0.2, 14, 0.1), color="tab:red")
b.set_xlabel("translation error of the false loop closure [m]")
b.set_ylabel("count")
b.set_title(
    "false loop closures are shifted by a multiple of the 4 m rack pitch\n(rotation error ~0: the geometry matches perfectly, one aisle over)",
    fontsize=9,
)
c = ax[2]
names = [
    "loop closure\noff",
    "Cartographer-like\n(all constraints)",
    "gate\n< 1 m",
    "oracle\n(no false LC)",
]
vals = [0.149, 1.646, 0.042, 0.042]
cols = ["0.6", "tab:red", "tab:blue", "tab:green"]
c.bar(names, vals, color=cols)
for i, v in enumerate(vals):
    c.text(i, v + 0.03, f"{v:.3f} m", ha="center", fontsize=9)
c.set_ylabel("ATE of the re-solved pose graph [m]")
c.set_title("re-solving the same graph with fixed constraint sets", fontsize=9)
fig.tight_layout()
fig.savefig("figures/global_refinement.png", dpi=130)
