"""Plot ground truth vs estimated trajectories and scan-projected maps."""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from evaluate import associate, ate, evaluate, load_tum, yaw_from_quat
from sim_generate import segments, write_tum

S = Path(sys.argv[1])
OUT = Path(sys.argv[2])
CFG = [
    ("odometry: wheel", "odom"),
    ("odometry: IMU+encoder", "odom_imu"),
    ("Cartographer, no odom", "none"),
    ("Cartographer + wheel", "wheel"),
    ("Cartographer + IMU+enc", "imu_enc"),
]


def aligned(est, gt):
    """Align on the FIRST pose only (the start is known), not a best fit."""
    e, r = associate(est, gt, 0.06)
    d = yaw_from_quat(r[:1, 4:])[0] - yaw_from_quat(e[:1, 4:])[0]
    R = np.array([[np.cos(d), -np.sin(d), 0], [np.sin(d), np.cos(d), 0], [0, 0, 1]])
    t = r[0, 1:4] - R @ e[0, 1:4]
    return e, r, e[:, 1:4] @ R.T + t, R, t


rows, data = [], {}
for st in ("clean", "slip"):
    d = dict(np.load(S / f"n_{st}" / "data.npz"))
    gt = load_tum(S / f"n_{st}" / "gt.tum")
    for label, key in CFG:
        if key in ("odom", "odom_imu"):
            p = S / f"{st}_{key}.tum"
            write_tum(p, d["t"], d[key])
        else:
            p = S / f"nc_{st}_{key}" / "est.tum"
        est = load_tum(p)
        r = evaluate(p, S / f"n_{st}" / "gt.tum", max_dt=0.06)
        a = ate(est, gt, "first", 0.06)["ate_rmse"]
        rows.append(
            (
                st,
                label,
                r["ate_rmse"],
                a,
                r["ate_max"],
                r["final_err"],
                r["rpe_pct"],
                r["rpe_yaw_deg"],
                r["completeness"],
            )
        )
        data[(st, key)] = (est, gt)

hdr = "| condition | method | ATE se3 (m) | ATE 1st-pose (m) | max err (m) | final err (m) | RPE %/5m | yaw °/5m | completeness |\n|---|---|---|---|---|---|---|---|---|\n"
md = hdr + "\n".join(
    f"| {s} | {l} | {a:.2f} | {b:.2f} | {c:.2f} | {f:.2f} | {g:.2f} | {h:.2f} | {i:.2f} |"
    for s, l, a, b, c, f, g, h, i in rows
)
(OUT / "table.md").write_text(md + "\n")
print(md)

racks = segments(True)
fig, axs = plt.subplots(2, 5, figsize=(26, 6.4), sharex=True, sharey=True)
for r_i, st in enumerate(("clean", "slip")):
    for c_i, (label, key) in enumerate(CFG):
        ax = axs[r_i, c_i]
        for sg in racks:
            ax.plot([sg[0], sg[2]], [sg[1], sg[3]], color="#bbb", lw=1)
        est, gt = data[(st, key)]
        e, r, pe, *_ = aligned(est, gt)
        ax.plot(r[:, 1], r[:, 2], "k", lw=2, label="ground truth")
        ax.plot(pe[:, 0], pe[:, 1], "r", lw=1.3, label="estimate (first-pose aligned)")
        ax.plot(*r[0, 1:3], "go", ms=8, label="start")
        ax.plot(*pe[-1, :2], "rx", ms=8, label="estimate end")
        err = np.linalg.norm(pe[:, :2] - r[:, 1:3], axis=1)
        ax.set_title(
            f"{st}: {label}\nATE(first-pose) {np.sqrt((err**2).mean()):.2f} m",
            fontsize=10,
        )
        ax.set_xlim(-2, 42)
        ax.set_ylim(-2, 22)
        ax.set_aspect("equal")
        if np.abs(pe[:, :2] - [20, 10]).max() > 25:
            ax.text(
                0.5,
                0.04,
                "estimate leaves view",
                transform=ax.transAxes,
                ha="center",
                color="r",
                fontsize=9,
            )
        if r_i == 0 and c_i == 0:
            ax.legend(loc="lower right", fontsize=8)
fig.suptitle("Localisation trajectories (warehouse, 120 s, one seed)")
fig.tight_layout()
fig.savefig(OUT / "trajectories.png", dpi=110)


# Maps: project each scan with the (aligned) estimated pose into a 0.1 m grid.
def occ_map(st, key):
    d = dict(np.load(S / f"n_{st}" / "data.npz"))
    est, gt = data[(st, key)]
    e, r, pe, R, t = aligned(est, gt)
    idx = np.clip(np.searchsorted(d["t"], e[:, 0] - 1.0 * 0), 0, len(d["t"]) - 1)

    yaw = yaw_from_quat(e[:, 4:])
    dyaw = np.arctan2(R[1, 0], R[0, 0])
    grid = np.zeros((200, 400))
    for k, i in enumerate(idx):
        rng_ = d["scans"][i]
        ok = np.isfinite(rng_)
        th = yaw[k] + dyaw + d["angles"][ok]
        x = pe[k, 0] + rng_[ok] * np.cos(th)
        y = pe[k, 1] + rng_[ok] * np.sin(th)
        gi, gj = (y * 10).astype(int), (x * 10).astype(int)
        m = (gi >= 0) & (gi < 200) & (gj >= 0) & (gj < 400)
        grid[gi[m], gj[m]] += 1
    return grid


fig, axs = plt.subplots(2, 3, figsize=(21, 8))
for r_i, st in enumerate(("clean", "slip")):
    for c_i, (label, key) in enumerate(CFG[2:]):
        g = occ_map(st, key)
        axs[r_i, c_i].imshow(
            g > 0, origin="lower", extent=[0, 40, 0, 20], cmap="gray_r"
        )
        for sg in racks:
            axs[r_i, c_i].plot(
                [sg[0], sg[2]], [sg[1], sg[3]], color="tab:green", lw=0.4, alpha=0.6
            )
        axs[r_i, c_i].set_title(f"{st}: {label}", fontsize=10)
fig.suptitle(
    "Scan maps rebuilt from each estimated trajectory (black = scan hits; green = true walls)"
)
fig.tight_layout()
fig.savefig(OUT / "maps.png", dpi=110)
