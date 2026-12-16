"""Online beam-filter map vs Cartographer, same scoring (deskewed scan projection)."""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import beam_slam_run as b
from evaluate import load_tum
from map_metrics import evaluate_map, first_pose_align, project

S = Path("/tmp/claude-0/s/840028564401/scratchpad/dx")
rows = []
fig, axs = plt.subplots(2, 3, figsize=(17, 9.5))
for k, L in enumerate(("L1", "L2", "L3")):
    sim = S / f"nz_{L}"
    d = np.load(sim / "data.npz")
    gt = load_tum(sim / "gt.tum")
    b.RES = 0.03
    out = S / f"bs_beam03_{L}.tum"
    est, _, _, ms, _, _ = b.run(sim, out)
    e1 = np.sqrt(np.mean(np.sum((est[:, :2] - gt[:, 1:3]) ** 2, 1)))
    m1 = evaluate_map(sim, out, deskew=True, stride=5)
    pc = S / f"bs_carto_{L}/est.tum"
    cart = None
    if pc.exists():
        cart = first_pose_align(load_tum(pc), gt)
        i = np.clip(np.searchsorted(gt[:, 0], cart[:, 0]), 0, len(gt) - 1)
        e2 = np.sqrt(np.mean(np.sum((cart[:, 1:3] - gt[i, 1:3]) ** 2, 1)))
        m2 = evaluate_map(sim, pc, deskew=True, stride=5)
    fl = evaluate_map(sim, None, deskew=True, stride=5)
    rows.append((L, e1, m1, ms, cart is not None and e2, cart is not None and m2, fl))
    for r, (name, tum, ate) in enumerate(
        (
            ("beam filter (online, odometry)", out, e1),
            ("Cartographer (IMU + odometry)", pc, e2 if cart is not None else None),
        )
    ):
        ax = axs[r][k]
        if ate is None:
            ax.set_title(f"{L} {name}: no output")
            continue
        tr = first_pose_align(load_tum(tum), gt)
        p = project(d, tr, deskew=True, stride=5)
        ax.scatter(p[:, 0], p[:, 1], s=0.1, c="k", alpha=0.3, lw=0, rasterized=True)
        ax.plot(gt[:, 1], gt[:, 2], c="tab:green", lw=0.8)
        ax.plot(tr[:, 1], tr[:, 2], c="tab:red", lw=0.8)
        mm = m1 if r == 0 else m2
        ax.set_title(
            f"{L} {name}\nATE {ate * 100:.1f} cm, wall thickness {mm['thickness_med']:.3f} m, ghost {mm['ghost_frac'] * 100:.1f} %",
            fontsize=9,
        )
        ax.set_aspect("equal")
fig.tight_layout()
fig.savefig("figures/beam_filter_vs_cartographer.png", dpi=120)
print(
    "| level | beam filter ATE | thickness | ghost | ms/scan | Cartographer ATE | thickness | ghost | GT-pose floor |"
)
for L, e1, m1, ms, e2, m2, fl in rows:
    c = (
        f"{e2 * 100:.1f} cm | {m2['thickness_med']:.3f} | {m2['ghost_frac'] * 100:.1f} %"
        if m2
        else "- | - | -"
    )
    print(
        f"| {L} | {e1 * 100:.1f} cm | {m1['thickness_med']:.3f} | {m1['ghost_frac'] * 100:.1f} % | {ms:.1f} | {c} | {fl['thickness_med']:.3f} / {fl['ghost_frac'] * 100:.1f} % |"
    )
