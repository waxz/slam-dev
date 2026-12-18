"""Maps and trajectories on the classic 2-D logs (freiburg_reader.py): one map per method, built by placing the scans
along that method's trajectory, with the trajectory on top. These logs have no ground-truth trajectory, only relations,
so each panel stays in its own frame; the title gives the relation error (eval_relations.py). A sharp map means a
self-consistent trajectory; blurred or doubled walls are that method's error.

    python3 plot_freiburg_maps.py <freiburg_dir> <out.png> --data intel fr079 ... --run label=file_stem [...]

file_stem: <freiburg_dir>/<dataset>/<file_stem>.tum (missing files are skipped).
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import eval_relations as ER

SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600"]
INK, INK2 = "#191919", "#666666"


def points(d, te, E, every=3, bstride=2, rmax=25.0):
    t, ang = d["t"], d["angles"][::bstride]
    out = []
    for i in range(0, len(t), every):
        k = np.searchsorted(te, t[i])
        if k >= len(te) or abs(te[k] - t[i]) > 1e-3:
            continue
        r = d["scans"][i, ::bstride].astype(float)
        ok = np.isfinite(r) & (r < rmax)
        x, y, th = E[k]
        out.append(np.c_[x + r[ok] * np.cos(th + ang[ok]), y + r[ok] * np.sin(th + ang[ok])])
    return np.vstack(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("root")
    ap.add_argument("out")
    ap.add_argument("--data", nargs="+", required=True)
    ap.add_argument("--run", action="append", required=True, help="label=file_stem")
    a = ap.parse_args()
    runs = [r.split("=", 1) for r in a.run]
    root = Path(a.root)
    fig, axs = plt.subplots(len(a.data), len(runs), figsize=(5.2 * len(runs), 5.0 * len(a.data)), squeeze=False)
    for row, name in enumerate(a.data):
        with np.load(root / name / "data.npz") as z:
            d = {k: z[k] for k in ("t", "scans", "angles")}
        for col, (lab, stem) in enumerate(runs):
            ax = axs[row, col]
            f = root / name / f"{stem}.tum"
            if not f.exists():
                ax.set_axis_off()
                ax.set_title(f"{name}: {lab} (not run)", fontsize=8, loc="left", color=INK2)
                continue
            te, E = ER.load_tum(f)
            P = points(d, te, E)
            s = ER.score(root / "raw" / f"{name}.relations", f)
            ax.scatter(P[:, 0], P[:, 1], s=0.05, color=INK, alpha=0.5, lw=0, rasterized=True)
            ax.plot(E[:, 0], E[:, 1], color=SERIES[col % len(SERIES)], lw=0.7)
            ax.plot(E[0, 0], E[0, 1], "o", color=SERIES[col % len(SERIES)], ms=4)
            ax.set_aspect("equal")
            lo, hi = np.percentile(P, 0.5, axis=0), np.percentile(P, 99.5, axis=0)
            pad = 0.05 * (hi - lo).max()
            ax.set_xlim(lo[0] - pad, hi[0] + pad)
            ax.set_ylim(lo[1] - pad, hi[1] + pad)
            ax.set_title(f"{name}: {lab}\nrelations: {s['trans_m_mean_std'][0]:.3f} +- {s['trans_m_mean_std'][1]:.3f} m, "
                         f"{s['rot_deg_mean_std'][0]:.2f} deg", fontsize=8, loc="left", color=INK)
            ax.tick_params(colors=INK2, labelsize=6)
    fig.tight_layout()
    fig.savefig(a.out, dpi=130)


if __name__ == "__main__":
    main()
