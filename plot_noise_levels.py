"""Trajectory, Cartographer grid map and deskewed hits for each skew/noise level."""

import re
import sys
from pathlib import Path

import matplotlib
import matplotlib.colors as mc

matplotlib.use("Agg")
import map_metrics as mm
import matplotlib.pyplot as plt
import numpy as np
from evaluate import load_tum
from map_metrics import first_pose_align, project
from PIL import Image

S = Path("/tmp/claude-0/s/840028564401/scratchpad/dx")
CASES = [
    ("L0: noise 2 cm, no skew", "nz_L0", "nzc_L0_90", False),
    ("L1: noise 2 cm, skew", "nz_L1", "nzc_L1_90", True),
    ("L2: 5 cm, skew,\n2 % outliers, 5 % dropout", "nz_L2", "nzc_L2_90", True),
    ("L3: 10 cm, skew,\n5 % outliers, 10 % dropout", "nz_L3", "nzc_L3_90", True),
    ("L3 with 10 cm map grid", "nz_L3", "nzt_L3_c", True),
]


def main(out):
    fig, ax = plt.subplots(
        3, len(CASES), figsize=(5.2 * len(CASES), 9.6), layout="constrained"
    )
    for c, (title, sim, run, dk) in enumerate(CASES):
        d = np.load(S / sim / "data.npz")
        gt = load_tum(S / sim / "gt.tum")
        est = first_pose_align(load_tum(S / run / "est.tum"), gt)
        g = np.c_[
            np.interp(est[:, 0], gt[:, 0], gt[:, 1]),
            np.interp(est[:, 0], gt[:, 0], gt[:, 2]),
        ]
        err = np.hypot(*(est[:, 1:3] - g).T)
        a = ax[0, c]
        a.plot(gt[:, 1], gt[:, 2], color="0.75", lw=5, zorder=1)
        sc = a.scatter(
            est[:, 1],
            est[:, 2],
            c=np.minimum(err, 1.0),
            s=4,
            cmap="viridis",
            vmin=0,
            vmax=0.3,
            zorder=3,
        )
        a.plot(*gt[0, 1:3], "k*", ms=11)
        a.set_title(
            f"{title}\nATE {np.sqrt((err**2).mean()) * 100:.1f} cm", fontsize=10
        )
        a.set_aspect("equal")
        y = (S / "cm" / f"{run}.yaml").read_text()
        res = float(re.search(r"resolution:\s*([\d.]+)", y)[1])
        ox, oy = map(float, re.search(r"origin:\s*\[([^,]+),\s*([^,]+)", y).groups())
        img = np.array(Image.open(S / "cm" / f"{run}.pgm"))
        x0, y0 = d["gt"][0, :2]
        h, w = img.shape
        b = ax[1, c]
        b.imshow(
            img,
            cmap="gray",
            vmin=0,
            vmax=255,
            origin="upper",
            extent=[x0 + ox, x0 + ox + w * res, y0 + oy, y0 + oy + h * res],
        )
        pts = project(d, est, deskew=dk, stride=3)
        dist = np.abs(mm._nearest(pts, d["segs"])[1])
        r = ax[2, c]
        r.hist2d(
            pts[:, 0],
            pts[:, 1],
            bins=[800, 400],
            range=[[0, 40], [0, 20]],
            cmap="Greys",
            norm=mc.LogNorm(vmin=1, vmax=50),
        )
        r.set_title(
            f"hits >10 cm from a wall: {np.mean(dist > 0.1) * 100:.0f} %", fontsize=9
        )
        for q in (b, r):
            for s in d["segs"]:
                q.plot([s[0], s[2]], [s[1], s[3]], color="tab:red", lw=0.4, alpha=0.7)
            q.set_xlim(-1, 41)
            q.set_ylim(-1, 21)
            q.set_aspect("equal")
    ax[1, 0].set_ylabel("Cartographer occupancy grid")
    ax[2, 0].set_ylabel("scan hits at estimated poses")
    ax[0, 0].set_ylabel("trajectory (colour = error, m)")
    fig.colorbar(sc, ax=ax[0, :], shrink=0.6)
    fig.savefig(out, dpi=100)


if __name__ == "__main__":
    main(sys.argv[1])
