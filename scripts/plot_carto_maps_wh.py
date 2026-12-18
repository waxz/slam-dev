"""Plot Cartographer's own occupancy-grid maps (pbstream_to_ros_map) over true walls."""

import re
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

S = Path("/tmp/claude-0/s/840028564401/scratchpad/dx")
RUNS = [
    ("No odometry, submaps of 400 scans, no loop closure", "ws_N400_none", "w_full"),
    ("IMU+encoder odometry, submaps of 800 scans, no loop closure", "ws_N800_imu_enc", "w_full"),
]


def load_pgm(path):
    from PIL import Image

    return np.array(Image.open(path))


def main(out):
    fig, ax = plt.subplots(
        len(RUNS), 1, figsize=(15, 3.9 * len(RUNS)), layout="constrained"
    )
    for a, (title, run, sim) in zip(ax, RUNS, strict=True):
        y = (S / "cm" / f"{run}.yaml").read_text()
        res = float(re.search(r"resolution:\s*([\d.]+)", y)[1])
        ox, oy = map(float, re.search(r"origin:\s*\[([^,]+),\s*([^,]+)", y).groups())
        img = load_pgm(S / "cm" / f"{run}.pgm")
        d = np.load(S / sim / "data.npz")
        x0, y0 = d["gt"][0, :2]  # map frame starts at the first pose
        h, w = img.shape
        a.imshow(
            img,
            cmap="gray",
            origin="upper",
            vmin=0,
            vmax=255,
            extent=[x0 + ox, x0 + ox + w * res, y0 + oy, y0 + oy + h * res],
        )
        for s in d["segs"]:
            a.plot([s[0], s[2]], [s[1], s[3]], color="tab:red", lw=0.4, alpha=0.7)
        gt = np.loadtxt(S / sim / "gt.tum")
        a.plot(
            gt[:, 1], gt[:, 2], color="tab:blue", lw=0.8, alpha=0.8, label="true path"
        )
        est = np.loadtxt(S / run / "est.tum")
        a.plot(
            est[:, 1] + x0,
            est[:, 2] + y0,
            color="tab:orange",
            lw=0.8,
            label="Cartographer path",
        )
        a.legend(loc="upper right", fontsize=8)
        a.set_xlim(-1, 41)
        a.set_ylim(-1, 21)
        a.set_title(f"{title}  (Cartographer occupancy grid, 5 cm; red = true walls)")
        a.set_aspect("equal")
    fig.savefig(out, dpi=110)


if __name__ == "__main__":
    main(sys.argv[1])
