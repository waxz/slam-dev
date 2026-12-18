"""Per-run report: occupancy grid map and trajectory error analysis.

    python3 analyze_run.py <sim_dir> <est.tum> [--out dir] [--label name]
    python3 analyze_run.py <sim_dir> a.tum:labelA b.tum:labelB ... --out dir      (comparison)

One run writes to ``out``:
  report.png    grid map with the true walls, error-coloured path, position error (total / along /
                cross track) and yaw error against time, 1 s relative error CDF, summary table
  grid.png      the occupancy grid map alone (beams written at per-beam poses from the estimate)
  grid.npy      occupancy probability (nan = unknown), origin and resolution in summary.json
  errors.csv    t, along, cross, total, yaw error per pose
  summary.json  ATE (first-pose / rigid / frame rotation), wall thickness and ghost (map_metrics),
                error percentiles, final error, 1 s RPE, grid precision / recall against the walls
Several runs: <name>.png (grid maps side by side, error curves on shared axes) and <name>.json; a run
whose report already exists in <out>/<label>/ is reused.

Every trajectory is first-pose aligned to the ground truth (the same alignment as ate_compare and
map_metrics), so maps and errors are in the world frame.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import distance_transform_edt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "legacy" / "beam_ekf"))
from ate_compare import ates  # noqa: E402
from evaluate import load_tum  # noqa: E402
from map_metrics import evaluate_map, first_pose_align, interp_traj  # noqa: E402

# reference categorical order (dataviz skill palette, light mode); text stays in text inks
SERIES = [
    "#257de0",
    "#f47230",
    "#00b894",
    "#f2a600",
    "#ee7fac",
    "#008a17",
    "#6a4ce2",
    "#ec4647",
]
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
RES = 0.05


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def _style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)


def grid_map(sim, est, res=RES, margin=2.0):
    """Occupancy probability from the estimate, beams at per-beam (deskewed) poses."""
    import beam_slam

    segs = sim["segs"]
    x0, y0 = segs[:, [0, 2]].min() - margin, segs[:, [1, 3]].min() - margin
    x1, y1 = segs[:, [0, 2]].max() + margin, segs[:, [1, 3]].max() + margin
    nx, ny = int(np.ceil((x1 - x0) / res)), int(np.ceil((y1 - y0) / res))
    hits = np.zeros((ny, nx), np.float32)
    miss = np.zeros((ny, nx), np.float32)
    t, scans, ang = sim["t"], sim["scans"].astype(np.float32), sim["angles"]
    dt = float(sim["scan_period"])
    N = len(ang)
    frac = np.arange(N) / N
    keep = np.flatnonzero((t >= est[0, 0] - 1e-6) & (t <= est[-1, 0]))
    for k in range(0, len(keep), 200):
        idx = keep[k : k + 200]
        bt = sim["beam_time"] if "beam_time" in sim.files else frac * dt
        tb = (t[idx, None] + bt[None]).ravel()
        bp = interp_traj(est, tb).reshape(len(idx), N, 3)
        sub = np.ascontiguousarray(scans[idx])
        beam_slam.insert(sub, ang, bp, 0, len(idx), hits, miss, x0, y0, res, 19.7)
    tot = hits + miss
    p = np.where(tot > 0, hits / np.maximum(tot, 1e-9), np.nan)
    return p, hits, (x0, y0, res)


def wall_raster(segs, shape, origin):
    x0, y0, res = origin
    m = np.zeros(shape, bool)
    for s in segs:
        L = np.hypot(s[2] - s[0], s[3] - s[1])
        u = np.linspace(0, 1, max(2, int(L / (res / 2))))
        xs, ys = s[0] + u * (s[2] - s[0]), s[1] + u * (s[3] - s[1])
        i, j = ((ys - y0) / res).astype(int), ((xs - x0) / res).astype(int)
        ok = (i >= 0) & (i < shape[0]) & (j >= 0) & (j < shape[1])
        m[i[ok], j[ok]] = True
    return m


def grid_scores(p, hits, walls, tol_cells=2):
    """Precision: occupied cells within tol of a true wall. Recall: observed wall cells hit."""
    occ = (hits >= 2) & (np.nan_to_num(p) > 0.3)
    d_wall = distance_transform_edt(~walls)
    d_occ = distance_transform_edt(~occ)
    seen = walls & np.isfinite(p)
    prec = float((d_wall[occ] <= tol_cells).mean()) if occ.any() else float("nan")
    rec = float((d_occ[seen] <= tol_cells).mean()) if seen.any() else float("nan")
    return prec, rec, occ


def trajectory_errors(est, gt):
    g = interp_traj(gt, est[:, 0])
    e = interp_traj(est, est[:, 0])
    d = e[:, :2] - g[:, :2]
    c, s = np.cos(g[:, 2]), np.sin(g[:, 2])
    along, cross = d[:, 0] * c + d[:, 1] * s, -d[:, 0] * s + d[:, 1] * c
    yaw = wrap(e[:, 2] - g[:, 2])
    return est[:, 0], along, cross, np.hypot(along, cross), yaw


def rpe(est, gt, delta=1.0):
    """Relative pose error over ``delta`` seconds, on a uniform time grid."""
    tt = np.arange(est[0, 0], est[-1, 0] - delta, 0.05)
    a, b = interp_traj(est, tt), interp_traj(est, tt + delta)
    ga, gb = interp_traj(gt, tt), interp_traj(gt, tt + delta)

    def rel(p, q):
        c, s = np.cos(p[:, 2]), np.sin(p[:, 2])
        dx, dy = q[:, 0] - p[:, 0], q[:, 1] - p[:, 1]
        return np.c_[c * dx + s * dy, -s * dx + c * dy, wrap(q[:, 2] - p[:, 2])]

    re, rg = rel(a, b), rel(ga, gb)
    return np.hypot(*(re[:, :2] - rg[:, :2]).T), np.abs(wrap(re[:, 2] - rg[:, 2]))


def _draw_grid(ax, p, occ, origin, segs, title):
    x0, y0, res = origin
    img = np.where(np.isnan(p), 0.85, 1.0 - np.clip(p, 0, 1) * 0.9)
    img = np.where(occ, 0.1, img)
    ext = (x0, x0 + p.shape[1] * res, y0, y0 + p.shape[0] * res)
    ax.imshow(
        img,
        origin="lower",
        extent=ext,
        cmap="gray",
        vmin=0,
        vmax=1,
        interpolation="nearest",
    )
    for s in segs:
        ax.plot(s[[0, 2]], s[[1, 3]], color=SERIES[1], lw=0.5, alpha=0.8)
    ax.set_title(title, fontsize=9, color=INK, loc="left")
    ax.set_aspect("equal")
    ax.tick_params(colors=INK2, labelsize=7)


def analyze(sim_dir, tum, out_dir, label=None):
    sim_dir, out = Path(sim_dir), Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    label = label or Path(tum).stem
    sim = np.load(sim_dir / "data.npz")
    gt = load_tum(sim_dir / "gt.tum")
    est = first_pose_align(load_tum(tum), gt)

    first, rigid, rot = ates(tum, sim_dir / "gt.tum")
    mm = evaluate_map(sim_dir, tum, deskew=True, stride=5)
    t, along, cross, tot, yaw = trajectory_errors(est, gt)
    rt, rr = rpe(est, gt)
    p, hits, origin = grid_map(sim, est)
    walls = wall_raster(sim["segs"], p.shape, origin)
    prec, rec, occ = grid_scores(p, hits, walls)
    np.save(out / "grid.npy", p.astype(np.float32))
    np.savetxt(
        out / "errors.csv",
        np.c_[t, along, cross, tot, yaw],
        delimiter=",",
        header="t,along_m,cross_m,total_m,yaw_rad",
        comments="",
        fmt="%.6f",
    )
    summ = {
        "label": label,
        "est": str(tum),
        "ate_first_cm": round(first * 100, 3),
        "ate_rigid_cm": round(rigid * 100, 3),
        "rot_deg": round(rot, 4),
        "thickness": round(float(mm["thickness_med"]), 4),
        "ghost_pct": round(100 * float(mm["ghost_frac"]), 3),
        "err_p50_cm": round(float(np.percentile(tot, 50)) * 100, 3),
        "err_p95_cm": round(float(np.percentile(tot, 95)) * 100, 3),
        "err_max_cm": round(float(tot.max()) * 100, 3),
        "err_final_cm": round(float(tot[-1]) * 100, 3),
        "yaw_rms_deg": round(float(np.degrees(np.sqrt(np.mean(yaw**2)))), 4),
        "yaw_max_deg": round(float(np.degrees(np.abs(yaw).max())), 4),
        "rpe1s_t_mean_cm": round(float(rt.mean()) * 100, 3),
        "rpe1s_t_p95_cm": round(float(np.percentile(rt, 95)) * 100, 3),
        "rpe1s_r_mean_deg": round(float(np.degrees(rr.mean())), 4),
        "grid_precision": round(prec, 4),
        "grid_recall": round(rec, 4),
        "grid_origin": [origin[0], origin[1]],
        "grid_res": origin[2],
    }
    (out / "summary.json").write_text(json.dumps(summ, indent=2))

    # grid map alone
    fig, ax = plt.subplots(figsize=(10, 10 * p.shape[0] / p.shape[1] + 0.6), dpi=150)
    _draw_grid(
        ax,
        p,
        occ,
        origin,
        sim["segs"],
        f"{label}: occupancy grid from the estimate (orange: true walls)",
    )
    ax.plot(est[:, 1], est[:, 2], color=SERIES[0], lw=0.8)
    fig.tight_layout()
    fig.savefig(out / "grid.png")
    plt.close(fig)

    # report
    fig = plt.figure(figsize=(15, 9), dpi=120)
    gs = fig.add_gridspec(2, 3, height_ratios=[1.15, 1])
    ax = fig.add_subplot(gs[0, 0:2])
    _draw_grid(
        ax,
        p,
        occ,
        origin,
        sim["segs"],
        "Grid map from the estimate (orange: true walls, blue: estimated path)",
    )
    ax.plot(est[:, 1], est[:, 2], color=SERIES[0], lw=0.8)

    ax = fig.add_subplot(gs[0, 2])
    sc = ax.scatter(
        est[:, 1],
        est[:, 2],
        c=tot * 100,
        s=2,
        cmap="Blues",
        vmin=0,
        vmax=max(float(np.percentile(tot, 99)) * 100, 0.1),
    )
    ax.plot(gt[:, 1], gt[:, 2], color=INK2, lw=0.4)
    ax.set_aspect("equal")
    ax.set_title(
        "Position error along the path (cm)", fontsize=9, color=INK, loc="left"
    )
    _style(ax)
    fig.colorbar(sc, ax=ax, shrink=0.7).ax.tick_params(labelsize=7, colors=INK2)

    ax = fig.add_subplot(gs[1, 0])
    for k, (v, nm) in enumerate(
        ((tot, "total"), (along, "along track"), (cross, "cross track"))
    ):
        ax.plot(t, v * 100, color=SERIES[k], lw=1.2 if k == 0 else 0.9, label=nm)
    ax.axhline(0, color=INK2, lw=0.6)
    ax.set_xlabel("time (s)", fontsize=8, color=INK2)
    ax.set_ylabel("cm", fontsize=8, color=INK2)
    ax.set_title("Position error", fontsize=9, color=INK, loc="left")
    ax.legend(fontsize=7, frameon=False, labelcolor=INK)
    _style(ax)

    ax = fig.add_subplot(gs[1, 1])
    ax.plot(t, np.degrees(yaw), color=SERIES[0], lw=1.2)
    ax.axhline(0, color=INK2, lw=0.6)
    ax.set_xlabel("time (s)", fontsize=8, color=INK2)
    ax.set_ylabel("deg", fontsize=8, color=INK2)
    ax.set_title("Heading error", fontsize=9, color=INK, loc="left")
    _style(ax)

    ax = fig.add_subplot(gs[1, 2])
    ax.axis("off")
    rows = [
        (
            "ATE first-pose / rigid",
            f"{summ['ate_first_cm']:.2f} / {summ['ate_rigid_cm']:.2f} cm",
        ),
        ("frame rotation", f"{summ['rot_deg']:.3f} deg"),
        (
            "error p50 / p95 / max",
            f"{summ['err_p50_cm']:.2f} / {summ['err_p95_cm']:.2f} / {summ['err_max_cm']:.2f} cm",
        ),
        ("final error", f"{summ['err_final_cm']:.2f} cm"),
        (
            "heading rms / max",
            f"{summ['yaw_rms_deg']:.3f} / {summ['yaw_max_deg']:.3f} deg",
        ),
        (
            "1 s drift mean / p95",
            f"{summ['rpe1s_t_mean_cm']:.2f} / {summ['rpe1s_t_p95_cm']:.2f} cm, {summ['rpe1s_r_mean_deg']:.3f} deg",
        ),
        ("wall thickness", f"{summ['thickness']:.3f} m"),
        ("ghost points", f"{summ['ghost_pct']:.2f} %"),
        (
            "grid precision / recall",
            f"{summ['grid_precision']:.3f} / {summ['grid_recall']:.3f}",
        ),
    ]
    ax.set_title(label, fontsize=10, color=INK, loc="left")
    for k, (a, b) in enumerate(rows):
        y = 0.92 - k * 0.1
        ax.text(0.0, y, a, fontsize=9, color=INK2, transform=ax.transAxes)
        ax.text(0.55, y, b, fontsize=9, color=INK, transform=ax.transAxes)
    fig.tight_layout()
    fig.savefig(out / "report.png")
    plt.close(fig)
    return summ


def compare(sim_dir, runs, out_dir, name="compare"):
    """runs: list of (tum, label). Grid maps side by side and error curves on shared axes."""
    sim_dir, out = Path(sim_dir), Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    if len(runs) > len(SERIES):
        raise SystemExit(f"at most {len(SERIES)} runs per comparison")
    sim = np.load(sim_dir / "data.npz")
    gt = load_tum(sim_dir / "gt.tum")
    res = []
    for tum, lab in runs:
        cached = out / lab / "summary.json"
        if cached.exists() and cached.stat().st_mtime > Path(tum).stat().st_mtime:
            s = json.loads(cached.read_text())  # report of this run already made
        else:
            s = analyze(sim_dir, tum, out / lab, lab)
        est = first_pose_align(load_tum(tum), gt)
        res.append((lab, s, est, trajectory_errors(est, gt)))
    n = len(res)
    fig = plt.figure(figsize=(5 * min(n, 3), 4.2 * (int(np.ceil(n / 3)) + 1)), dpi=110)
    rows = int(np.ceil(n / 3)) + 1
    gs = fig.add_gridspec(rows, 3)
    for k, (lab, s, est, _e) in enumerate(res):
        p = np.load(out / lab / "grid.npy")
        origin = (s["grid_origin"][0], s["grid_origin"][1], s["grid_res"])
        hits_proxy = np.where(np.isfinite(p) & (p > 0.3), 2, 0)
        _, _, occ = grid_scores(p, hits_proxy, np.zeros_like(p, bool))
        ax = fig.add_subplot(gs[k // 3, k % 3])
        _draw_grid(
            ax,
            p,
            occ,
            origin,
            sim["segs"],
            f"{lab}: ATE {s['ate_first_cm']:.2f} / {s['ate_rigid_cm']:.2f} cm",
        )
        ax.plot(est[:, 1], est[:, 2], color=SERIES[k], lw=0.7)
    ax = fig.add_subplot(gs[rows - 1, 0:2])
    for k, (lab, _s, _est, (t, _a, _c, tot, _y)) in enumerate(res):
        ax.plot(t, tot * 100, color=SERIES[k], lw=1.1, label=lab)
    ax.set_yscale("log")
    ax.set_xlabel("time (s)", fontsize=8, color=INK2)
    ax.set_ylabel("position error (cm, log)", fontsize=8, color=INK2)
    ax.legend(fontsize=7, frameon=False, labelcolor=INK)
    _style(ax)
    ax = fig.add_subplot(gs[rows - 1, 2])
    for k, (lab, _s, _est, (t, _a, _c, _t2, yaw)) in enumerate(res):
        ax.plot(t, np.degrees(yaw), color=SERIES[k], lw=1.0, label=lab)
    ax.axhline(0, color=INK2, lw=0.6)
    ax.set_xlabel("time (s)", fontsize=8, color=INK2)
    ax.set_ylabel("heading error (deg)", fontsize=8, color=INK2)
    _style(ax)
    fig.tight_layout()
    fig.savefig(out / f"{name}.png")
    plt.close(fig)
    (out / f"{name}.json").write_text(json.dumps([r[1] for r in res], indent=2))
    return [r[1] for r in res]


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("sim_dir")
    ap.add_argument(
        "runs", nargs="+", help="est.tum or est.tum:label (several -> comparison)"
    )
    ap.add_argument("--out", default=None)
    ap.add_argument("--label", default=None)
    ap.add_argument(
        "--name", default="compare", help="file name of the comparison figure"
    )
    a = ap.parse_args()
    runs = [
        (r.split(":")[0], r.split(":")[1] if ":" in r else Path(r).stem) for r in a.runs
    ]
    if len(runs) == 1:
        out = a.out or str(Path(runs[0][0]).with_suffix("")) + "_report"
        s = analyze(a.sim_dir, runs[0][0], out, a.label or runs[0][1])
        print(json.dumps(s))
    else:
        out = a.out or str(Path(a.sim_dir).parent / "compare")
        for s in compare(a.sim_dir, runs, out, a.name):
            print(json.dumps(s))


if __name__ == "__main__":
    main()
