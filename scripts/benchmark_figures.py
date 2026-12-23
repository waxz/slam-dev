"""Benchmark figures and metrics: for each dataset, the map with the trajectory on top and, where the dataset has one,
the ground truth; and the error with the definitions of the README.

The map is an occupancy grid built by casting every beam along the SLAM trajectory (5 cm cells, coarser for large
maps): cells a beam that hit something passed through are free (light blue, the viewer's "clear area"), cells it ended in are walls
(dark). Each dataset gets a high-resolution PNG and an interactive Plotly page (the grid as one image, the
trajectories as lines: zoom and pan; plotly.js from its CDN).

    python3 benchmark_figures.py <out_dir> name=<data_dir>:<est.tum> [...] [--title-note "..."]

data_dir holds scans_odom_imu_bt.bin and either a ground truth (gt.tum) or, for the Freiburg logs, the relations
(<freiburg>/raw/<name>.relations, found next to the data). Writes <out_dir>/<name>.png, <out_dir>/html/<name>.html,
<out_dir>/all.png (a grid) and <out_dir>/metrics.json.

Metrics (README, "Error metrics"):
  relations (Freiburg): e_ij = delta*_ij^-1 delta_ij, delta_ij = x_i^-1 x_j (Kuemmerle et al. 2009, Eq. 4);
                        translation |e_xy| and rotation |e_theta|, mean +- std, max, mean of the square
  ATE (ground truth):   position RMSE after the best rigid 2-D fit (Horn / Umeyama, no scale), the estimate
                        interpolated at the ground truth's stamps
  RPE (ground truth):   for every pair (i, j) whose ground-truth path between them is d metres (d = 1, 10):
                        |(x_i^-1 x_j)_xy - (g_i^-1 g_j)_xy|, mean (also as % of d), and the rotation error
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import eval_relations as ER

TRAJ, GT, MAP, INK, INK2 = "#f47230", "#15803d", "#8a8f98", "#191919", "#666666"
FREE_RGB, WALL_RGB, BG_RGB = (207, 226, 247), (40, 40, 46), (255, 255, 255)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def read_bin(p):
    """The SLAM input: stamps, beam angles, ranges (cpp_frontend/scan_file.hpp)."""
    with open(p, "rb") as f:
        n, nb = np.fromfile(f, "<i4", 2)
        np.fromfile(f, "<f8", 1)
        t = np.fromfile(f, "<f8", n)
        ang = np.fromfile(f, "<f8", nb)
        np.fromfile(f, "<f8", nb)
        scans = np.fromfile(f, "<f4", n * nb).reshape(n, nb)
    return t, ang, scans


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def nearest(te, tq):
    """Index of the stamp in te (sorted) nearest to each tq: a trajectory file rounds epoch stamps (OpenLORIS:
    1.56e9 s) to microseconds, so a scan's own pose can sit just below its stamp."""
    k = np.clip(np.searchsorted(te, tq), 1, len(te) - 1)
    return np.where(np.abs(te[k - 1] - tq) <= np.abs(te[k] - tq), k - 1, k)


def occupancy(t, ang, scans, te, E, res=0.05, max_side=4000, rmax=25.0, every=1):
    """Ray-cast occupancy along the trajectory: (rgb image with row 0 at the top, extent (x0, x1, y0, y1), res).
    A cell is a wall if beams ended in it in at least a third of the passes that reached it, free if beams only passed
    through, unknown (white) otherwise."""
    bstride = max(1, len(ang) // 360)
    a = ang[::bstride]
    idx = np.arange(0, len(t), every)
    k = nearest(te, t[idx])
    ok = np.abs(te[k] - t[idx]) < 1e-3
    idx, k = idx[ok], k[ok]
    # extent from the hits
    hits = []
    for i, kk in zip(idx[::5], k[::5]):
        r = scans[i, ::bstride].astype(float)
        m = np.isfinite(r) & (r < rmax) & (r > 0.05)
        x, y, th = E[kk]
        hits.append(np.c_[x + r[m] * np.cos(th + a[m]), y + r[m] * np.sin(th + a[m])])
    H = np.vstack(hits)
    lo = np.percentile(H, 0.1, axis=0) - 1.0
    hi = np.percentile(H, 99.9, axis=0) + 1.0
    res = max(res, float(np.max(hi - lo)) / max_side)
    nx, ny = int(np.ceil((hi[0] - lo[0]) / res)), int(np.ceil((hi[1] - lo[1]) / res))
    free = np.zeros(nx * ny, np.int32)
    occ = np.zeros(nx * ny, np.int32)
    for i, kk in zip(idx, k):
        r = scans[i, ::bstride].astype(float)
        hit = np.isfinite(r) & (r < rmax) & (r > 0.05)
        x, y, th = E[kk]
        c, s_ = np.cos(th + a), np.sin(th + a)
        # free space only along beams that hit something (as the viewer's clear area): a missing return says nothing
        # about what lies beyond the sensor's range
        n = np.where(hit, np.maximum(1, (np.where(hit, r, 0) / res).astype(int)), 0)
        bi = np.repeat(np.arange(len(a)), n)
        steps = (np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)) * res  # along each ray, short of its end
        px, py = x + steps * c[bi], y + steps * s_[bi]
        u, v = ((px - lo[0]) / res).astype(int), ((py - lo[1]) / res).astype(int)
        m = (u >= 0) & (u < nx) & (v >= 0) & (v < ny)
        free += np.bincount(v[m] * nx + u[m], minlength=nx * ny).astype(np.int32)
        hx, hy = x + r[hit] * c[hit], y + r[hit] * s_[hit]
        u, v = ((hx - lo[0]) / res).astype(int), ((hy - lo[1]) / res).astype(int)
        m = (u >= 0) & (u < nx) & (v >= 0) & (v < ny)
        occ += np.bincount(v[m] * nx + u[m], minlength=nx * ny).astype(np.int32)
    free, occ = free.reshape(ny, nx), occ.reshape(ny, nx)
    img = np.empty((ny, nx, 3), np.uint8)
    img[:] = BG_RGB
    img[free > 0] = FREE_RGB
    wall = (occ > 0) & (occ * 3 >= occ + free)
    img[wall] = WALL_RGB
    return img[::-1], (lo[0], lo[0] + nx * res, lo[1], lo[1] + ny * res), res


def rigid_fit(A, B):
    """R, t minimising |R A + t - B| (2-D, no scale)."""
    ma, mb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb))
    R = Vt.T @ np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    return R, mb - R @ ma


def gt_metrics(gt_path, te, E):
    """ATE (RMSE after the best rigid fit) and RPE over 1 m and 10 m of ground-truth path; also the fit, to draw the
    ground truth in the estimate's frame."""
    tg, G = load_tum(gt_path)
    m = (tg >= te[0]) & (tg <= te[-1])
    tq, Gq = tg[m], G[m]
    Eq = np.c_[[np.interp(tq, te, E[:, k]) for k in range(3)]].T
    R, tr = rigid_fit(Eq[:, :2], Gq[:, :2])
    ate = np.hypot(*((Eq[:, :2] @ R.T + tr) - Gq[:, :2]).T)
    out = {"poses": int(len(tq)), "ate_rmse_m": float(np.sqrt((ate**2).mean())), "ate_max_m": float(ate.max())}
    path = np.r_[0, np.cumsum(np.hypot(*np.diff(Gq[:, :2], axis=0).T))]
    for d in (1.0, 10.0):
        j = np.searchsorted(path, path + d)
        ok = j < len(path)
        i, j = np.flatnonzero(ok), j[ok]
        if len(i) < 5:
            continue
        i = i[:: max(1, len(i) // 5000)]
        j = np.searchsorted(path, path[i] + d)

        def rel(P):
            c, s = np.cos(P[i, 2]), np.sin(P[i, 2])
            dx, dy = P[j, 0] - P[i, 0], P[j, 1] - P[i, 1]
            return np.c_[c * dx + s * dy, -s * dx + c * dy], wrap(P[j, 2] - P[i, 2])

        (re, rre), (rg, rrg) = rel(Eq), rel(Gq)
        et = np.hypot(*(re - rg).T)
        out[f"rpe_{d:g}m"] = {"trans_m": float(et.mean()), "pct": float(100 * et.mean() / d),
                              "rot_deg": float(np.degrees(np.abs(wrap(rre - rrg))).mean()), "pairs": int(len(i))}
    # the ground truth in the estimate's frame (the inverse of the fit), for the figure
    Ginv = (G[:, :2] - tr) @ R
    return out, Ginv


def panel(ax, name, grid, E, Gplot, label, lw=1.1):
    img, ext, _ = grid
    ax.imshow(img, extent=ext, interpolation="nearest", zorder=0)
    ax.plot(E[:, 0], E[:, 1], color=TRAJ, lw=lw, label="SLAM trajectory", zorder=2)
    if Gplot is not None:
        ax.plot(Gplot[:, 0], Gplot[:, 1], color=GT, lw=0.55 * lw, label="ground truth (best rigid fit)", zorder=3)
    ax.set_aspect("equal")
    ax.set_xticks([]), ax.set_yticks([])
    for s in ax.spines.values():
        s.set_color("#dddddd")
    ax.set_title(name, fontsize=10, color=INK, loc="left", pad=3)
    ax.text(0.0, -0.02, label, transform=ax.transAxes, fontsize=7.5, color=INK2, va="top")


def html_page(path, name, grid, E, Gplot, label):
    """An interactive page: the occupancy grid as one image (sharp at any zoom up to its cell size), the trajectories
    as lines, equal axes, hover readouts."""
    import base64
    import io

    import plotly.graph_objects as go
    from PIL import Image

    img, (x0, x1, y0, y1), res = grid
    buf = io.BytesIO()
    Image.fromarray(img).save(buf, format="PNG", optimize=True)
    src = "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode()
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=E[:, 0], y=E[:, 1], mode="lines", name="SLAM trajectory", line=dict(color=TRAJ, width=2),
                             hovertemplate="x %{x:.2f} m<br>y %{y:.2f} m<extra>SLAM</extra>"))
    if Gplot is not None:
        fig.add_trace(go.Scatter(x=Gplot[:, 0], y=Gplot[:, 1], mode="lines", name="ground truth (best rigid fit)",
                                 line=dict(color=GT, width=1.2), hovertemplate="x %{x:.2f} m<br>y %{y:.2f} m<extra>ground truth</extra>"))
    fig.add_layout_image(dict(source=src, xref="x", yref="y", x=x0, y=y1, sizex=x1 - x0, sizey=y1 - y0,
                              sizing="stretch", layer="below"))
    fig.update_xaxes(range=[x0, x1], showgrid=False, zeroline=False, title="x (m)", constrain="domain")
    fig.update_yaxes(range=[y0, y1], showgrid=False, zeroline=False, title="y (m)", scaleanchor="x", scaleratio=1)
    fig.update_layout(title=dict(text=f"{name}<br><sup>{label} · map: ray-cast occupancy, {100 * res:.0f} cm cells "
                                      f"(light blue free, dark walls)</sup>", x=0.01),
                      template="plotly_white", height=900, margin=dict(l=60, r=20, t=80, b=50),
                      legend=dict(orientation="h", y=1.02, x=1, xanchor="right", yanchor="bottom"), dragmode="pan")
    fig.write_html(path, include_plotlyjs="cdn", full_html=True, config={"scrollZoom": True, "displaylogo": False})


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("runs", nargs="+", help="name=<data_dir>:<est.tum>")
    ap.add_argument("--freiburg-raw", default="/mnt/disk-1/datasets/freiburg/raw")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rows, panels = {}, []
    for spec in a.runs:
        name, rest = spec.split("=", 1)
        data, est = rest.split(":", 1)
        data = Path(data)
        t, ang, scans = read_bin(data / "scans_odom_imu_bt.bin")
        te, E = load_tum(est)
        grid = occupancy(t, ang, scans, te, E)
        Gplot, m = None, {"dataset": name}
        rel = data / "relations" if (data / "relations").exists() else Path(a.freiburg_raw) / f"{name}.relations"
        if (data / "gt.tum").exists():
            g, Gplot = gt_metrics(data / "gt.tum", te, E)
            m.update(reference="ground truth", **g)
            label = f"ATE {100 * g['ate_rmse_m']:.1f} cm · RPE 1 m {100 * g['rpe_1m']['trans_m']:.1f} cm"
            if "rpe_10m" in g:
                label += f" · RPE 10 m {100 * g['rpe_10m']['trans_m']:.1f} cm"
        elif rel.exists():
            s = ER.score(str(rel), est)
            m.update(reference="relations", **s)
            label = f"relations: {100 * s['trans_m_mean_std'][0]:.2f} cm / {s['rot_deg_mean_std'][0]:.2f}°"
        else:
            m["reference"] = None
            label = "no reference"
        rows[name] = m
        # one high-resolution image: about one pixel per grid cell
        img, (x0, x1, y0, y1), res = grid
        wi = 10.0
        hi = wi * (y1 - y0) / (x1 - x0)
        if hi > 13:
            wi, hi = wi * 13 / hi, 13
        dpi = int(np.clip(max(img.shape[1], 2400) / wi, 200, 400))  # at least 2400 px wide, about a pixel a cell
        fig, ax = plt.subplots(figsize=(wi, hi + 0.6))
        panel(ax, name, grid, E, Gplot, label, lw=1.4)
        if Gplot is not None:
            ax.legend(loc="upper right", bbox_to_anchor=(1.0, -0.005), ncol=2, fontsize=8, frameon=False)  # below the map
        fig.savefig(out / f"{name}.png", dpi=dpi, bbox_inches="tight")
        plt.close(fig)
        (out / "html").mkdir(exist_ok=True)
        html_page(out / "html" / f"{name}.html", name, grid, E, Gplot, label)
        panels.append((name, grid, E, Gplot, label))
        print(name, label, flush=True)
    cols = 4
    nrow = (len(panels) + cols - 1) // cols
    fig, axs = plt.subplots(nrow, cols, figsize=(4.2 * cols, 3.7 * nrow))
    for ax in np.ravel(axs):
        ax.axis("off")
    for ax, p in zip(np.ravel(axs), panels):
        ax.axis("on")
        panel(ax, *p)
    h = [plt.Line2D([], [], color=TRAJ, lw=1.4), plt.Line2D([], [], color=GT, lw=1.0)]
    fig.legend(h, ["SLAM trajectory (map: ray-cast along it, light blue free, dark walls)", "ground truth, best rigid fit (where the dataset has one)"],
               loc="lower center", ncol=2, frameon=False, fontsize=9)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(out / "all.png", dpi=220, bbox_inches="tight")
    (out / "metrics.json").write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()
