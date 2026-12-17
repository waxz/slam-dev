"""Stata Center floor plan (MITquest XML) -> wall segments in the ground-truth frame of a sequence.

    python3 stata_floorplan.py <plan.xml> <seq_dir> [--unit 0.3048] [--door 0.9] [--scale-fit]

The plan coordinates are in feet (a 320 x 310 unit floor, 15-unit offices), so ``--unit`` defaults to 0.3048 m.

Walls: edges of every room ("space") polygon, minus edges that carry an "implicit" portal (an open boundary between
two spaces, no physical wall), with a gap of ``--door`` metres cut at each "explicit" portal (a door; the XML gives
only its position on the edge). Duplicate edges shared by two rooms are merged.

The plan is in a state-plane-like metric frame; the data set does not document the transform to its ground-truth
frame, so it is fitted: scan points drawn at ground-truth poses (evaluation-side data only) are matched to the
plan by a coarse rotation search with FFT cross-correlation of occupancy images, then refined by point-to-segment
ICP (rigid, or similarity with ``--scale-fit``). Writes seq_dir/segs.npy (plan walls in the ground-truth frame,
like ``segs`` of the simulator), seq_dir/floorplan_fit.json and seq_dir/floorplan.png.
"""

from __future__ import annotations

import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree

INK, INK2 = "#191919", "#666666"
SERIES = ["#257de0", "#f47230"]


def parse_walls(xml_path, door=0.9):
    """Wall segments (x0, y0, x1, y1) in plan coordinates, and the floor outline."""
    root = ET.parse(xml_path).getroot()
    segs = []
    for sp in root.iter("space"):
        for c in sp.iter("contour"):
            pts = np.array(
                [[float(p.get("x")), float(p.get("y"))] for p in c.findall("point")]
            )
            if len(pts) < 2:
                continue
            if np.allclose(pts[0], pts[-1]):
                pts = pts[:-1]
            n = len(pts)
            open_edges, doors = set(), {}
            for po in sp.iter("portal"):
                e = po.find("edge")
                if e is None:
                    continue
                k = int(e.get("index"))
                if po.get("type") == "implicit":
                    open_edges.add(k)
                else:
                    doors.setdefault(k, []).append(float(e.get("param")))
            for k in range(n):
                if k in open_edges:
                    continue
                a, b = pts[k], pts[(k + 1) % n]
                L = float(np.hypot(*(b - a)))
                if L < 1e-3:
                    continue
                cuts = sorted(doors.get(k, []))
                u0 = 0.0
                for u in cuts:  # gap of `door` metres centred at each door
                    h = 0.5 * door / L
                    if u - h > u0:
                        segs.append((*(a + (b - a) * u0), *(a + (b - a) * (u - h))))
                    u0 = max(u0, u + h)
                if u0 < 1.0:
                    segs.append((*(a + (b - a) * u0), *b))
    segs = np.array(segs)
    # merge duplicates (the same wall listed by both rooms): round the endpoints, drop repeats either way round
    key = np.round(segs, 2)
    swap = (key[:, 0] > key[:, 2]) | (
        (key[:, 0] == key[:, 2]) & (key[:, 1] > key[:, 3])
    )
    key[swap] = key[swap][:, [2, 3, 0, 1]]
    _, keep = np.unique(key, axis=0, return_index=True)
    return segs[np.sort(keep)]


def sample_segments(segs, step):
    out = []
    for s in segs:
        L = np.hypot(s[2] - s[0], s[3] - s[1])
        u = np.linspace(0, 1, max(2, int(L / step) + 1))
        out.append(np.c_[s[0] + u * (s[2] - s[0]), s[1] + u * (s[3] - s[1])])
    return np.vstack(out)


def gt_points(seq, stride=10, rmax=20.0):
    """Scan points at ground-truth poses (per-beam times). Evaluation-side: uses ground truth."""
    d = dict(np.load(seq / "data.npz"))  # eager: lazy NpzFile indexing decompresses per access
    g = np.loadtxt(seq / "gt.tum", ndmin=2)
    yaw = np.unwrap(2 * np.arctan2(g[:, 6], g[:, 7]))
    t, ang, bt = d["t"], d["angles"], d["beam_time"]
    pts = []
    for i in range(0, len(t), stride):
        if t[i] < g[0, 0] or t[i] + bt[-1] > g[-1, 0]:
            continue
        j = np.searchsorted(g[:, 0], t[i])
        if j == 0 or g[j, 0] - g[j - 1, 0] > 1.0:  # inside a ground-truth segment only
            continue
        r = d["scans"][i].astype(float)
        ok = np.isfinite(r) & (r < rmax) & (r > 0.1)
        tb = t[i] + bt[ok]
        x, y, th = (np.interp(tb, g[:, 0], v) for v in (g[:, 1], g[:, 2], yaw))
        a = th + ang[ok]
        pts.append(np.c_[x + r[ok] * np.cos(a), y + r[ok] * np.sin(a)])
    return np.vstack(pts)


def raster(P, res, origin, shape):
    ij = np.floor((P - origin) / res).astype(int)
    ok = (
        (ij[:, 0] >= 0)
        & (ij[:, 0] < shape[1])
        & (ij[:, 1] >= 0)
        & (ij[:, 1] < shape[0])
    )
    img = np.zeros(shape)
    np.add.at(img, (ij[ok, 1], ij[ok, 0]), 1.0)
    return np.minimum(img, 1.0)


def coarse(plan_pts, scan_pts, res=0.5, step_deg=1.0):
    """Best rotation (1 deg steps) and translation mapping plan -> ground-truth frame, by FFT correlation."""
    from scipy.ndimage import gaussian_filter

    pc = plan_pts.mean(0)
    sc = scan_pts.mean(0)
    span = max(np.ptp(plan_pts, 0).max(), np.ptp(scan_pts, 0).max()) + 20
    n = int(2 ** np.ceil(np.log2(2 * span / res)))
    origin = -0.5 * n * res * np.ones(2)
    S = gaussian_filter(raster(scan_pts - sc, res, origin, (n, n)), 1.0)
    FS = np.fft.rfft2(S)
    best = (-1.0, 0.0, np.zeros(2))
    for deg in np.arange(0, 360, step_deg):
        a = np.radians(deg)
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        P = gaussian_filter(raster((plan_pts - pc) @ R.T, res, origin, (n, n)), 1.0)
        cc = np.fft.irfft2(FS * np.conj(np.fft.rfft2(P)), s=(n, n))
        k = int(np.argmax(cc))
        if cc.flat[k] > best[0]:
            iy, ix = np.unravel_index(k, cc.shape)
            sh = (
                np.array([ix if ix < n // 2 else ix - n, iy if iy < n // 2 else iy - n])
                * res
            )
            best = (float(cc.flat[k]), a, sh)
    _, a, sh = best
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    t = sc + sh - R @ pc
    return R, t, 1.0, best[0]


def icp(
    plan_dense,
    scan_pts,
    R,
    t,
    s,
    scale_fit=False,
    iters=40,
    gates=(1.0, 0.5, 0.25, 0.15),
):
    """Point-to-point ICP of scan points onto densely sampled plan walls; transform maps plan -> gt frame."""
    for gate in gates:
        for _ in range(iters):
            Q = s * plan_dense @ R.T + t
            tree = cKDTree(Q)
            dd, ii = tree.query(scan_pts, distance_upper_bound=gate)
            ok = np.isfinite(dd)
            if ok.sum() < 100:
                break
            A, B = plan_dense[ii[ok]], scan_pts[ok]  # find plan->scan similarity
            ca, cb = A.mean(0), B.mean(0)
            H = (A - ca).T @ (B - cb)
            U, S_, Vt = np.linalg.svd(H)
            Rn = Vt.T @ U.T
            if np.linalg.det(Rn) < 0:
                Vt[-1] *= -1
                Rn = Vt.T @ U.T
            sn = float(S_.sum() / ((A - ca) ** 2).sum()) if scale_fit else 1.0
            tn = cb - sn * Rn @ ca
            done = np.abs(tn - t).max() < 1e-5 and np.abs(Rn - R).max() < 1e-7
            R, t, s = Rn, tn, sn
            if done:
                break
    Q = s * plan_dense @ R.T + t
    dd, _ = cKDTree(Q).query(scan_pts)
    return R, t, s, dd


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("xml")
    ap.add_argument("seq")
    ap.add_argument("--door", type=float, default=0.9)
    ap.add_argument(
        "--unit", type=float, default=0.3048, help="metres per plan unit (feet)"
    )
    ap.add_argument("--scale-fit", action="store_true")
    a = ap.parse_args()
    seq = Path(a.seq)
    walls0 = parse_walls(a.xml, a.door / a.unit) * a.unit
    scan = gt_points(seq)
    best = None
    for mirror in (False, True):  # a reflection cannot be reached by rotation: try both
        walls = walls0.copy()
        if mirror:
            walls[:, [1, 3]] *= -1
        plan_dense = sample_segments(walls, 0.05)
        R, t, s, _score = coarse(sample_segments(walls, 0.2), scan[::3])
        R, t, s, dd = icp(plan_dense, scan[::2], R, t, s, a.scale_fit)
        cand = (float((dd < 0.10).mean()), mirror, walls, R, t, s, dd)
        print(
            f"mirror={mirror}: within 10 cm {cand[0]:.3f}, median {np.median(dd) * 100:.1f} cm",
            flush=True,
        )
        if best is None or cand[0] > best[0]:
            best = cand
    _, mirror, walls, R, t, s, dd = best
    segs = np.c_[s * walls[:, :2] @ R.T + t, s * walls[:, 2:] @ R.T + t]
    np.save(seq / "segs.npy", segs)
    fit = {
        "plan": str(a.xml),
        "walls": len(walls),
        "rotation_deg": float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))),
        "translation": t.tolist(),
        "scale": s,
        "unit_m": a.unit,
        "mirrored": mirror,
        "scan_points": len(scan),
        "dist_to_plan_median_m": float(np.median(dd)),
        "frac_within_10cm": float((dd < 0.10).mean()),
        "frac_within_30cm": float((dd < 0.30).mean()),
        "frac_beyond_1m": float((dd > 1.0).mean()),
    }
    (seq / "floorplan_fit.json").write_text(json.dumps(fit, indent=2))
    print(json.dumps(fit, indent=2))

    fig, ax = plt.subplots(figsize=(13, 10), dpi=120)
    for sg in segs:
        ax.plot(sg[[0, 2]], sg[[1, 3]], color=SERIES[1], lw=0.7)
    ax.scatter(scan[::4, 0], scan[::4, 1], s=0.1, color=INK, alpha=0.5, lw=0)
    g = np.loadtxt(seq / "gt.tum", ndmin=2)
    ax.plot(g[:, 1], g[:, 2], color=SERIES[0], lw=0.8)
    lo, hi = scan.min(0) - 3, scan.max(0) + 3
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_aspect("equal")
    ax.set_title(
        f"Floor plan fitted to scans at ground-truth poses (orange: plan walls, black: scans, blue: ground truth); "
        f"median distance {fit['dist_to_plan_median_m'] * 100:.1f} cm",
        fontsize=9,
        color=INK,
        loc="left",
    )
    ax.tick_params(colors=INK2, labelsize=7)
    fig.tight_layout()
    fig.savefig(seq / "floorplan.png")


if __name__ == "__main__":
    main()
