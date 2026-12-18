"""Localizability map: the map from a trajectory, with every test scan coloured by its localization uncertainty
along its weakest direction (from loc_eval --dump), and that direction drawn as a short line.

    python3 plot_localizability.py <seq_dir> <est.tum> <loc_eval.dump> --out fig.png
"""

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from plot_real_maps import grid, load_tum


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("seq")
    ap.add_argument("est")
    ap.add_argument("dump")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    d = np.load(Path(a.seq) / "data.npz")
    T = load_tum(a.est)
    D = np.loadtxt(a.dump, ndmin=2)
    lo, hi = T[:, 1:3].min(0) - 12, T[:, 1:3].max(0) + 12
    b = (lo[0], lo[1], hi[0], hi[1])
    H = np.log1p(grid(d, T, 0.05, 3, b))
    fig, ax = plt.subplots(figsize=(11, 10), dpi=120)
    ax.imshow(
        H,
        origin="lower",
        cmap="Greys",
        extent=(b[0], b[2], b[1], b[3]),
        vmin=0,
        vmax=np.percentile(H[H > 0], 99),
        interpolation="nearest",
    )
    sig = D[:, 3] * 1e3
    vmax = np.percentile(sig, 98)
    sc = ax.scatter(
        D[:, 0], D[:, 1], c=sig, s=9, cmap="viridis", vmin=0, vmax=vmax, lw=0
    )
    # weak direction, length proportional to sigma (worst 10 % only, for readability)
    worst = sig > np.percentile(sig, 90)
    L = 0.6 * sig[worst] / vmax
    ang = D[worst, 4]
    ax.quiver(
        D[worst, 0],
        D[worst, 1],
        L * np.cos(ang),
        L * np.sin(ang),
        angles="xy",
        scale_units="xy",
        scale=1,
        color="#ec4647",
        width=0.0025,
        headwidth=0,
        headlength=0,
        pivot="middle",
    )
    cb = fig.colorbar(sc, ax=ax, shrink=0.7)
    cb.set_label("localization sigma along the weakest direction (mm)", fontsize=8)
    ax.set_aspect("equal")
    ax.set_title(
        "Localizability: how precisely a scan localizes against the map (red bars: weakest direction, worst "
        "10 %)",
        fontsize=9,
        loc="left",
    )
    ax.tick_params(labelsize=7)
    fig.tight_layout()
    fig.savefig(a.out)
    print(a.out)


if __name__ == "__main__":
    main()
