"""Baseline (--slam) against the adaptive loop search (--slam --lc-adaptive) on the Freiburg logs: per dataset, the map
built along each run's trajectory with the trajectory on top; titles: the relation error and the revisits within 1 m.
A last figure: per dataset, the revisit error distributions (relations > 10 s apart) as cumulative curves.

    python plot_adapt.py [dataset ...]
"""

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
sys.path.insert(0, str(Path(__file__).parent))
import map_quality as MQ  # noqa: E402
from map_verify import load_tum  # noqa: E402
from score import errs  # noqa: E402

O = Path(__file__).parent
D = Path("/mnt/disk-1/datasets/freiburg")
RUNS = [("default", "baseline (--slam)", "#257de0"), ("adaptive", "adaptive (--lc-adaptive)", "#f47230"),
        ("repaired_default", "baseline, odometry stalls repaired", "#6fa8e8"),
        ("repaired_adaptive", "adaptive, odometry stalls repaired", "#c2410c")]
INK, INK2 = "#191919", "#666666"
rng = np.random.default_rng(0)


SKIP = set()  # dataset_tag of runs still in progress (their .tum is an older run's)


def runs_of(n):
    out = []
    for tag, lab, col in RUNS:
        f = O / f"{n}_{tag}.tum"
        if f"{n}_{tag}" in SKIP or not f.exists() or not f.stat().st_size:
            continue
        if "adaptive" in tag:  # an adaptive run from before the neighbourhood check: say so
            try:
                st = json.loads((O / f"{n}_{tag}.json").read_text())
                if "big_rej_nb" not in st:
                    lab += ", without the neighbourhood check"
            except (OSError, ValueError):
                pass
        out.append((tag, lab, col))
    return out


def plot_maps(n):
    runs = runs_of(n)
    if not runs:
        return None
    with np.load(D / n / "data.npz") as z:
        d = {k: z[k] for k in ("t", "scans", "angles", "beam_time")}
    stride = 2 if len(d["t"]) < 8000 else 4
    cols = min(len(runs), 2)
    rows = (len(runs) + cols - 1) // cols
    fig, axs = plt.subplots(rows, cols, figsize=(7.2 * cols, 6.4 * rows), squeeze=False)
    out = {}
    for k, (tag, lab, col) in enumerate(runs):
        f = O / f"{n}_{tag}.tum"
        T = load_tum(f)
        P = MQ.build_map(d, T, stride, 20.0, None)
        P = P if len(P) <= 600_000 else P[rng.choice(len(P), 600_000, replace=False)]
        et, er, lng = errs(D / "raw" / f"{n}.relations", f)
        out[tag] = (et, lng)
        ax = axs[k // cols, k % cols]
        ax.scatter(P[:, 0], P[:, 1], s=0.04, color=INK, alpha=0.45, lw=0, rasterized=True)
        ax.plot(T[:, 1], T[:, 2], color=col, lw=0.9)
        ax.plot(T[0, 1], T[0, 2], "o", color=col, ms=4)
        lo, hi = np.percentile(P, 0.5, axis=0), np.percentile(P, 99.5, axis=0)
        pad = 0.04 * (hi - lo).max()
        ax.set_xlim(lo[0] - pad, hi[0] + pad)
        ax.set_ylim(lo[1] - pad, hi[1] + pad)
        ax.set_aspect("equal")
        ax.tick_params(colors=INK2, labelsize=6)
        for s in ax.spines.values():
            s.set_color("#cccccc")
        ax.set_title(f"{n}: {lab}\nrelations {et.mean() * 100:.1f} cm, {er.mean():.2f}° · revisits within 1 m: "
                     f"{np.mean(et[lng] <= 1) * 100:.0f}% of {lng.sum()}", fontsize=9, loc="left", color=INK)
    for k in range(len(runs), rows * cols):
        axs[k // cols, k % cols].set_axis_off()
    fig.suptitle(f"{n}: the map built along each run's trajectory (each in its own frame)", fontsize=10, x=0.01, ha="left",
                 color=INK)
    fig.tight_layout()
    fig.savefig(O / f"maps_{n}.png", dpi=120)
    plt.close(fig)
    print(f"wrote {O / f'maps_{n}.png'}")
    return out


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--skip=")]
    SKIP.update(a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--skip="))
    names = args or ["intel", "fr079", "aces", "mit-csail", "mit-killian"]
    res = {n: r for n in names if (r := plot_maps(n))}
    if not res:
        return
    fig, axs = plt.subplots(1, len(res), figsize=(4.4 * len(res), 3.8), squeeze=False)
    for ax, (n, r) in zip(axs[0], res.items(), strict=True):
        for tag, lab, col in RUNS:
            if tag not in r:
                continue
            et, lng = r[tag]
            e = np.sort(et[lng])
            ax.plot(np.maximum(e, 1e-3), np.arange(1, len(e) + 1) / len(e), color=col, lw=1.4, label=lab)
        ax.set_xscale("log")
        ax.axvline(1.0, color="#bbbbbb", lw=0.8, ls=(0, (3, 3)))
        ax.set_title(f"{n}: revisits (relations > 10 s apart)", fontsize=9, loc="left", color=INK)
        ax.set_xlabel("relation error (m, log)", fontsize=8, color=INK2)
        ax.set_ylim(0, 1)
        ax.grid(color="#eeeeee", lw=0.6)
        ax.tick_params(colors=INK2, labelsize=7)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
    axs[0, 0].set_ylabel("share of revisits with at most this error", fontsize=8, color=INK2)
    k = max(range(len(res)), key=lambda i: len(list(res.values())[i]))  # the legend where every run is
    axs[0, k].legend(fontsize=7, frameon=False, loc="lower right")
    fig.tight_layout()
    fig.savefig(O / "revisits_cdf.png", dpi=130)
    plt.close(fig)
    print(f"wrote {O / 'revisits_cdf.png'}")


if __name__ == "__main__":
    main()
