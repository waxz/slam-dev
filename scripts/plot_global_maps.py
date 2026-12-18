"""Map + trajectory of the full warehouse under different loop-closure constraint sets."""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "baselines" / "cartographer_ros"))
sys.path.insert(0, str(Path(__file__).parent))
import pose_graph_replay as pr
from evaluate import load_tum

S = "/tmp/claude-0/s/840028564401/scratchpad/dx/"
sols = pr.run(
    S + "gm_default/bag.pbstream",
    S + "gm_noloop/bag.pbstream",
    S + "gm_noloop/est.tum",
    S + "w_full/gt.tum",
    S + "gm_default/est.tum",
)
d = dict(np.load(S + "w_full/data.npz"))
est = load_tum(S + "gm_default/est.tum")
ts = est[:, 0]
# est times are bag time (+1 s); data times are sim time
off = ts[0] - d["t"][0]
idx = np.clip(np.searchsorted(d["t"], ts - off), 0, len(d["t"]) - 1)
ang = np.linspace(-np.pi, np.pi, d["scans"].shape[1], endpoint=False)
gtn = sols["gtn"]
keys = {k[0]: k for k in sols if k not in ("off", "gtn")}
gate = next(k for k in sols if k.startswith("C") and sols[k] is not None)
runs = [
    ("loop closure off", sols["off"]),
    (
        "Cartographer-like (all loop closures)",
        sols[[k for k in sols if k.startswith("A")][0]],
    ),
    ("verified loop closures (gate)", sols[[k for k in sols if k.startswith("C")][1]]),
]


def cloud(poses):
    pts = []
    for k in range(0, len(poses), 4):
        r = d["scans"][idx[k]].astype(float)[::3]
        a = ang[::3]
        ok = np.isfinite(r) & (r > 0.15) & (r < 15)
        th = poses[k, 2] + a[ok]
        pts.append(
            np.c_[poses[k, 0] + r[ok] * np.cos(th), poses[k, 1] + r[ok] * np.sin(th)]
        )
    return np.vstack(pts)


fig, axs = plt.subplots(2, 2, figsize=(15, 9))
for ax, (name, P) in zip(
    axs.ravel(), runs + [("ground-truth poses", gtn)], strict=True
):
    c = cloud(P)
    ax.scatter(c[:, 0], c[:, 1], s=0.1, c="k", alpha=0.3, lw=0, rasterized=True)
    ax.plot(gtn[:, 0], gtn[:, 1], c="tab:green", lw=1.0, label="ground truth")
    if name != "ground-truth poses":
        ax.plot(P[:, 0], P[:, 1], c="tab:red", lw=1.0, label="estimate")
        ate = np.sqrt(np.mean(np.sum((P[:, :2] - gtn[:, :2]) ** 2, 1)))
        name += f", ATE {ate:.2f} m"
    ax.set_title(name, fontsize=10)
    ax.set_aspect("equal")
    ax.legend(fontsize=7, loc="upper right")
fig.tight_layout()
fig.savefig("figures/global_refinement_maps.png", dpi=130)
