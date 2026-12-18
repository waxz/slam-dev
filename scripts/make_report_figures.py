"""Figures for the rooms-world skew study: trajectories, maps, metrics, error vs time."""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from evaluate import associate, load_tum
from map_metrics import align_to_walls, evaluate_map, first_pose_align, project

S = Path(sys.argv[1])
OUT = Path(sys.argv[2])
OUT.mkdir(parents=True, exist_ok=True)
plt.rcParams.update(
    {"font.size": 10, "axes.spines.top": False, "axes.spines.right": False}
)
INK, MUTED = "#222", "#777"
C = {"gt": "#222", "odom": "#1b7f79", "carto": "#c4452d"}


def trajs(v):
    sim = S / f"rs_{v}"
    gt = load_tum(sim / "gt.tum")
    return (
        sim,
        gt,
        {
            "IMU+encoder odometry": load_tum(sim / "odom_imu.tum"),
            "Cartographer (official defaults)": load_tum(S / f"rsc_{v}" / "est.tum"),
        },
    )


def segs(sim):
    return np.load(sim / "data.npz")["segs"]


def draw_walls(ax, sg, lw=0.9, color="#bbb"):
    for a, b, c, d in sg:
        ax.plot([a, c], [b, d], color=color, lw=lw, zorder=1)


# 1. trajectories, coloured by error ----------------------------------------------------
fig, axs = plt.subplots(2, 2, figsize=(15, 7.6))
for r, v in enumerate(("flat", "skew")):
    sim, gt, est = trajs(v)
    for c, (name, tum) in enumerate(est.items()):
        ax = axs[r, c]
        draw_walls(ax, segs(sim))
        al = first_pose_align(tum, gt)
        e, g = associate(al, gt, 0.06)
        err = np.linalg.norm(e[:, 1:3] - g[:, 1:3], axis=1)
        ax.plot(
            g[:, 1],
            g[:, 2],
            color=INK,
            lw=3.5,
            alpha=0.25,
            zorder=2,
            label="ground truth",
        )
        sc = ax.scatter(
            e[:, 1], e[:, 2], c=err, s=4, cmap="magma_r", vmin=0, vmax=1.0, zorder=3
        )
        ax.plot(*g[0, 1:3], "o", color="#2a9d4a", ms=9, zorder=4)
        ax.plot(*e[-1, 1:3], "X", color=INK, ms=9, zorder=4)
        ax.set_title(
            f"{'Skewed' if v == 'skew' else 'No-skew'} scans: {name}\n"
            f"RMS error {np.sqrt((err**2).mean()):.2f} m, max {err.max():.2f} m",
            loc="left",
            fontsize=10.5,
        )
        ax.set_aspect("equal")
        ax.set_xlim(-1, 41)
        ax.set_ylim(-1, 21)
fig.colorbar(sc, ax=axs, shrink=0.8, pad=0.01, label="position error (m)")
axs[0, 0].legend(loc="lower right", fontsize=8, frameon=False)
fig.suptitle(
    "Trajectories (first-pose aligned): green dot = start, X = estimate end",
    x=0.01,
    ha="left",
    fontsize=12,
)
fig.savefig(OUT / "trajectories.png", dpi=110, bbox_inches="tight")
plt.close(fig)

# 2. error versus time ------------------------------------------------------------------
fig, axs = plt.subplots(1, 2, figsize=(14, 3.8), sharey=True)
for ax, v in zip(axs, ("flat", "skew"), strict=True):
    sim, gt, est = trajs(v)
    for (name, tum), col in zip(est.items(), (C["odom"], C["carto"]), strict=True):
        al = first_pose_align(tum, gt)
        e, g = associate(al, gt, 0.06)
        ax.plot(
            g[:, 0],
            np.linalg.norm(e[:, 1:3] - g[:, 1:3], axis=1),
            color=col,
            lw=1.6,
            label=name,
        )
    ax.set_title("Skewed scans" if v == "skew" else "No-skew scans", loc="left")
    ax.set_xlabel("time (s)")
    ax.grid(alpha=0.2)
axs[0].set_ylabel("position error (m)")
axs[0].legend(frameon=False, fontsize=9)
fig.savefig(OUT / "error_time.png", dpi=110, bbox_inches="tight")
plt.close(fig)

# 3. maps (hit density, aligned to walls) with zoom ----------------------------------------
sim_s, gt_s, est_s = trajs("skew")
sg = segs(sim_s)
data = np.load(sim_s / "data.npz")
cases = [
    ("Ground-truth poses, raw", gt_s, False),
    ("Ground-truth poses, deskewed", gt_s, True),
    (
        "Odometry IMU+enc, raw",
        first_pose_align(est_s["IMU+encoder odometry"], gt_s),
        False,
    ),
    (
        "Cartographer, raw",
        first_pose_align(est_s["Cartographer (official defaults)"], gt_s),
        False,
    ),
    (
        "Cartographer, deskewed",
        first_pose_align(est_s["Cartographer (official defaults)"], gt_s),
        True,
    ),
]
zoom = (14.0, 4.0, 26.0, 14.0)  # x0, y0, x1, y1: the middle room
fig, axs = plt.subplots(
    2,
    len(cases),
    figsize=(5 * len(cases), 7.6),
    gridspec_kw={"height_ratios": [1, 1.15]},
)
for c, (name, tr, dk) in enumerate(cases):
    pts = align_to_walls(project(data, tr, deskew=dk, stride=2), sg)
    m = evaluate_map(sim_s, None, deskew=False) if False else None
    for r in (0, 1):
        ax = axs[r, c]
        res = 0.05
        if r == 0:
            x0, y0, x1, y1 = 0, 0, 40, 20
        else:
            x0, y0, x1, y1 = zoom
        H, _, _ = np.histogram2d(
            pts[:, 0],
            pts[:, 1],
            bins=[np.arange(x0, x1 + res, res), np.arange(y0, y1 + res, res)],
        )
        ax.imshow(
            np.log1p(H.T),
            origin="lower",
            extent=[x0, x1, y0, y1],
            cmap="Greys",
            vmax=np.log1p(H.max()) * 0.8,
        )
        draw_walls(ax, sg, lw=0.7, color="#c4452d")
        ax.set_xlim(x0, x1)
        ax.set_ylim(y0, y1)
        ax.set_aspect("equal")
        if r == 0:
            ax.set_title(name, loc="left", fontsize=10.5)
            ax.add_patch(
                plt.Rectangle(
                    (zoom[0], zoom[1]),
                    zoom[2] - zoom[0],
                    zoom[3] - zoom[1],
                    fill=False,
                    ec="#2a9d4a",
                    lw=1.3,
                )
            )
fig.suptitle(
    "Maps from skewed scans (grey = scan hits after wall alignment; red = true walls; green box = zoom)",
    x=0.01,
    ha="left",
    fontsize=12,
)
fig.tight_layout()
fig.savefig(OUT / "maps_rooms_skew.png", dpi=105, bbox_inches="tight")
plt.close(fig)

# 4. metrics bars ----------------------------------------------------------------------
rows = []
for v in ("flat", "skew"):
    sim, gt, est = trajs(v)
    sets = [("GT poses, raw", None, False)]
    if v == "skew":
        sets.append(("GT poses, deskewed", None, True))
    sets += [
        ("Odometry IMU+enc", sim / "odom_imu.tum", False),
        ("Cartographer", S / f"rsc_{v}" / "est.tum", False),
    ]
    if v == "skew":
        sets.append(("Cartographer, deskewed", S / f"rsc_{v}" / "est.tum", True))
    for name, p, dk in sets:
        m = evaluate_map(sim, p, deskew=dk, stride=3)
        rows.append((v, name, m))
fig, axs = plt.subplots(1, 3, figsize=(16, 4.4))
for ax, key, lab in zip(
    axs,
    ("thickness_med", "ghost_frac", "rmse"),
    (
        "wall thickness, median (m)",
        "ghost hits (> 0.15 m from any wall)",
        "RMS distance to nearest wall (m)",
    ),
    strict=True,
):
    labels = [f"{'skew' if v == 'skew' else 'flat'}: {n}" for v, n, _ in rows]
    vals = [m[key] for *_, m in rows]
    cols = [
        C["gt"] if "GT" in n else (C["odom"] if "Odometry" in n else C["carto"])
        for _, n, _ in rows
    ]
    ax.barh(range(len(rows)), vals, color=cols)
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels(
        labels if key == "thickness_med" else [""] * len(rows), fontsize=8.5
    )
    ax.invert_yaxis()
    ax.set_title(lab, loc="left", fontsize=10.5)
    ax.grid(axis="x", alpha=0.2)
    for i, v_ in enumerate(vals):
        ax.text(
            v_,
            i,
            f" {v_:.3f}" if key != "ghost_frac" else f" {v_:.0%}",
            va="center",
            fontsize=8,
            color=MUTED,
        )
fig.savefig(OUT / "metrics.png", dpi=110, bbox_inches="tight")
plt.close(fig)
print("ok", [r[1] + ":" + format(r[2]["thickness_med"], ".3f") for r in rows])
