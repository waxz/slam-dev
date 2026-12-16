"""Map and trajectory of the learned scan-matcher front end (sim levels + real museum bag)."""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from evaluate import load_tum

S = Path("/tmp/claude-0/s/840028564401/scratchpad")
ANG_SIM = np.linspace(-np.pi, np.pi, 1440, endpoint=False)


def cloud(est, t, scans, ang, rmax, stride=3, sub=3):
    pts = []
    for i in range(0, len(t), stride):
        k = np.searchsorted(est[:, 0], t[i])
        if k >= len(est):
            break
        x, y, yaw = est[k, 1], est[k, 2], 2 * np.arctan2(est[k, 6], est[k, 7])
        r = scans[i].astype(float)[::sub]
        a = ang[::sub]
        ok = np.isfinite(r) & (r > 0.15) & (r < rmax)
        th = yaw + a[ok]
        pts.append(np.c_[x + r[ok] * np.cos(th), y + r[ok] * np.sin(th)])
    return np.vstack(pts)


def panel(ax, pts, est, ref, title, ref_label):
    ax.scatter(pts[:, 0], pts[:, 1], s=0.15, c="k", alpha=0.35, lw=0, rasterized=True)
    if ref is not None:
        ax.plot(ref[:, 1], ref[:, 2], c="tab:green", lw=1.2, label=ref_label)
    ax.plot(est[:, 1], est[:, 2], c="tab:red", lw=1.2, label="learned matcher")
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=9)
    ax.legend(loc="upper right", fontsize=7)


fig, axs = plt.subplots(2, 3, figsize=(16, 10.5))
for ax, L, name in zip(
    axs[0],
    ("L0", "L2", "L3"),
    ("clean", "5 cm noise + outliers", "10 cm noise + outliers"),
    strict=True,
):
    d = np.load(S / f"dx/nz_{L}/data.npz")
    gt = load_tum(S / f"dx/nz_{L}/gt.tum")
    est = load_tum(S / f"dn/lm_{L}.tum")
    pts = cloud(est, d["t"], d["scans"], ANG_SIM, 15.0)
    ate = np.sqrt(np.mean(np.sum((est[:, 1:3] - gt[: len(est), 1:3]) ** 2, 1)))
    panel(
        ax,
        pts,
        est,
        gt,
        f"rooms {L} ({name}), learned map, raw error {ate:.2f} m (unaligned)",
        "ground truth",
    )
d = np.load(S / "dn/real_scans.npz")
est = load_tum(S / "dn/lm_real.tum")
ref = load_tum(S / "dn/official_nodes.tum")
ref = ref[ref[:, 0] <= d["t"][-1]]
t2 = d["t"][::2]
pts = cloud(est, t2, d["scans"][::2], d["angles"], 40.0, stride=6, sub=4)
panel(
    axs[1][0],
    pts,
    est,
    ref,
    "real museum bag: learned map + trajectory (180 s)",
    "official Cartographer",
)
refp = cloud(ref, t2, d["scans"][::2], d["angles"], 40.0, stride=6, sub=4)
panel(axs[1][1], refp, ref, None, "same scans on official Cartographer poses", "")
axs[1][1].lines[-1].set_label("official Cartographer")
axs[1][1].lines[-1].set_color("tab:green")
axs[1][1].legend(loc="upper right", fontsize=7)
ax = axs[1][2]
n = min(len(est), 4000)
ax.plot(ref[:, 1], ref[:, 2], c="tab:green", label="official Cartographer")
ax.plot(est[:, 1], est[:, 2], c="tab:red", label="learned matcher")
ax.set_aspect("equal")
ax.set_title("real bag trajectories only", fontsize=9)
ax.legend(fontsize=7)
fig.tight_layout()
Path("figures").mkdir(exist_ok=True)
fig.savefig("figures/learned_matcher_maps.png", dpi=130)
