"""Wall extraction from a SLAM map (stage B of the parametric map): line segments with their thickness, dominant
directions, optional snapping to them; quality metrics, against a ground-truth floor plan when there is one; SVG and
DXF export.

    walls.py <scans.bin> <trajectory.tum> <out_dir> [--env env.json --gt gt.tum] [--snap] [--every 2]

The map is rendered from the scans at the trajectory's poses. With a simulated run (--env, --gt) the map is placed in
the world frame by the rigid transform that best fits the trajectory onto the ground truth (a global offset is not
observable by SLAM) and scored against the
environment's walls: only the parts of them the laser actually saw count.

Outputs: walls.json (segments, metrics), walls.svg (the map points, the segments; the true walls when given),
walls.dxf (LINE entities, layer WALLS).
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


# ---------------------------------------------------------------------------------------------------- the map
def read_bin(path: str):
    with open(path, "rb") as f:
        n, nb = np.fromfile(f, "<i4", 2)
        np.fromfile(f, "<f8", 1)
        t = np.fromfile(f, "<f8", n)
        ang = np.fromfile(f, "<f8", nb)
        bt = np.fromfile(f, "<f8", nb)
        sc = np.fromfile(f, "<f4", n * nb).reshape(n, nb)
    return t, ang, sc, bt


def read_tum(path: str):
    a = np.loadtxt(path, ndmin=2)
    return a[:, 0], np.c_[a[:, 1], a[:, 2], 2 * np.arctan2(a[:, 6], a[:, 7])]


def map_points(scan_t, ang, sc, traj_t, P, every=2, stride=2, rmax=15.0, beam_time=None):
    """The scans' points at the trajectory's poses; each beam at the pose of its own time (the sweep deskewed:
    poses interpolated along the trajectory), as the SLAM front end places them."""
    th_u = np.unwrap(P[:, 2])
    bt = np.zeros(len(ang)) if beam_time is None else beam_time
    out = []
    for i in range(0, len(scan_t), every):
        k = int(np.clip(np.searchsorted(traj_t, scan_t[i]), 0, len(traj_t) - 1))
        if abs(traj_t[k] - scan_t[i]) > 0.02:
            continue
        r = sc[i, ::stride].astype(float)
        a, tb = ang[::stride], scan_t[i] + bt[::stride]
        ok = np.isfinite(r) & (r > 0.1) & (r < rmax)
        x = np.interp(tb[ok], traj_t, P[:, 0])
        y = np.interp(tb[ok], traj_t, P[:, 1])
        th = np.interp(tb[ok], traj_t, th_u) + a[ok]
        out.append(np.c_[x + r[ok] * np.cos(th), y + r[ok] * np.sin(th)])
    return np.concatenate(out) if out else np.zeros((0, 2))


# ------------------------------------------------------------------------------------------- extraction
def occupied_cells(pts, res=0.05, min_hits=3):
    ij = np.floor(pts / res).astype(np.int64)
    keys, cnt = np.unique(ij, axis=0, return_counts=True)
    keep = cnt >= min_hits
    return (keys[keep] + 0.5) * res, cnt[keep]


def local_lines(C, radius=0.25):
    """Per cell: the direction of the local line (PCA of the neighbours) and how line-like it is (1 - l0 / l1)."""
    tree = cKDTree(C)
    nbrs = tree.query_ball_point(C, radius)
    ang = np.zeros(len(C))
    lin = np.zeros(len(C))
    for i, nb in enumerate(nbrs):
        if len(nb) < 5:
            continue
        Q = C[nb] - C[nb].mean(0)
        w, v = np.linalg.eigh(Q.T @ Q)
        ang[i] = math.atan2(v[1, 1], v[0, 1])  # the major axis
        lin[i] = 1 - w[0] / max(w[1], 1e-12)
    return tree, nbrs, ang, lin


def dominant_directions(ang, lin, w=None, bins=180):
    """Peaks of the line-direction histogram modulo 180 degrees (weighted by line-likeness)."""
    a = np.mod(ang, np.pi)
    h, e = np.histogram(a, bins=bins, range=(0, np.pi), weights=lin * (w if w is not None else 1))
    h = np.convolve(np.r_[h[-3:], h, h[:3]], np.ones(7) / 7, "same")[3:-3]
    peaks = []
    for _ in range(4):
        k = int(np.argmax(h))
        if h[k] <= 0 or (peaks and h[k] < 0.15 * peaks[0][1]):
            break
        c = (e[k] + e[k + 1]) / 2
        near = np.abs(np.remainder(a - c + np.pi / 2, np.pi) - np.pi / 2) < math.radians(3)
        if near.any():  # refined: the mean direction of its cells (doubled angles: modulo 180 degrees)
            ww = (lin * (w if w is not None else 1))[near] if np.ndim(lin) else None
            c = 0.5 * math.atan2(np.average(np.sin(2 * a[near]), weights=ww), np.average(np.cos(2 * a[near]), weights=ww))
            c = c % np.pi
        peaks.append((c, h[k]))
        for d in range(-10, 11):
            h[(k + d) % bins] = 0
    return [p for p, _ in peaks]


def fit_line(X):
    m = X.mean(0)
    w, v = np.linalg.eigh((X - m).T @ (X - m))
    return m, v[:, 1]  # centre, direction


def grow_segments(C, tree, nbrs, ang, lin, dist_tol=0.06, ang_tol=math.radians(12), min_len=0.4, gap=0.35, used=None):
    """Region growing over line-like cells: neighbours with a similar direction within dist_tol of the line fitted so
    far. Each region is then split where its projection has a gap (doors) and fitted again."""
    used = np.zeros(len(C), bool) if used is None else used
    order = np.argsort(-lin)
    segs = []
    for s in order:
        if used[s] or lin[s] < 0.9:
            continue
        region = [s]
        used[s] = True
        m, d = C[s], np.array([math.cos(ang[s]), math.sin(ang[s])])
        front = [s]
        while front:
            nxt = []
            for i in front:
                for j in nbrs[i]:
                    if used[j] or lin[j] < 0.5:
                        continue
                    da = abs(math.remainder(ang[j] - math.atan2(d[1], d[0]), math.pi))
                    if da > ang_tol:
                        continue
                    r = C[j] - m
                    if abs(r[0] * d[1] - r[1] * d[0]) > dist_tol:
                        continue
                    used[j] = True
                    region.append(j)
                    nxt.append(j)
            front = nxt
            if len(region) >= 6:
                m, d = fit_line(C[region])
        if len(region) < 6:
            for j in region[1:]:
                used[j] = False
            continue
        X = C[region]
        m, d = fit_line(X)
        t = (X - m) @ d
        o = np.argsort(t)
        t, X = t[o], X[o]
        cuts = np.where(np.diff(t) > gap)[0]
        for a, b in zip(np.r_[0, cuts + 1], np.r_[cuts + 1, len(t)]):
            if t[b - 1] - t[a] < min_len or b - a < 6:
                continue
            seg = make_segment(X[a:b])
            if seg:
                segs.append(seg)
    return segs


def axis_lines(C, ang, lin, dirs, used, dist_tol=0.06, ang_tol=math.radians(10), min_len=0.4, gap=0.35, min_cells=8):
    """Walls along the dominant directions: the cells of that direction projected on its normal, the peaks of their
    offsets (a wall line each), each line cut at gaps (doors). Straight, unbroken walls, not forced: cells of other
    directions are left to region growing."""
    segs = []
    for th in dirs:
        d = np.array([math.cos(th), math.sin(th)])
        n = np.array([-d[1], d[0]])
        sel = np.where(~used & (lin > 0.6) & (np.abs(np.remainder(ang - th + np.pi / 2, np.pi) - np.pi / 2) < ang_tol))[0]
        if len(sel) < min_cells:
            continue
        off = C[sel] @ n
        lo, hi = off.min() - 0.1, off.max() + 0.1
        bins = np.arange(lo, hi + 0.02, 0.02)
        h, e = np.histogram(off, bins=bins)
        h = np.convolve(h, [1, 2, 3, 2, 1], "same")
        for _ in range(400):
            k = int(np.argmax(h))
            if h[k] < 3 * min_cells:
                break
            c = (e[k] + e[k + 1]) / 2
            mem = sel[np.abs(off - c) < dist_tol]
            mem = mem[~used[mem]]
            h[max(0, k - 4): k + 5] = 0
            if len(mem) < min_cells:
                continue
            c = float(np.median(C[mem] @ n))
            mem = mem[np.abs(C[mem] @ n - c) < dist_tol]
            t = C[mem] @ d
            o = np.argsort(t)
            mem, t = mem[o], t[o]
            cuts = np.where(np.diff(t) > gap)[0]
            for a, b in zip(np.r_[0, cuts + 1], np.r_[cuts + 1, len(t)]):
                if b - a < min_cells or t[b - 1] - t[a] < min_len:
                    continue
                seg = make_segment(C[mem[a:b]])
                if seg:
                    seg["axis"] = True
                    segs.append(seg)
                    used[mem[a:b]] = True
    return segs


def make_segment(X):
    m, d = fit_line(X)
    t = (X - m) @ d
    n = np.array([-d[1], d[0]])
    off = (X - m) @ n
    p0, p1 = m + d * t.min(), m + d * t.max()
    return {"p0": p0.tolist(), "p1": p1.tolist(), "len": float(t.max() - t.min()),
            "angle": float(math.atan2(d[1], d[0])), "rms": float(np.sqrt(np.mean(off ** 2))),
            "thickness": float(np.percentile(off, 95) - np.percentile(off, 5)), "cells": int(len(X))}


def merge_collinear(segs, ang_tol=math.radians(3), off_tol=0.06, gap=0.35):
    segs = sorted(segs, key=lambda s: -s["len"])
    out = []
    for s in segs:
        p0, p1 = np.array(s["p0"]), np.array(s["p1"])
        merged = False
        for o in out:
            q0, q1 = np.array(o["p0"]), np.array(o["p1"])
            d = (q1 - q0) / max(np.linalg.norm(q1 - q0), 1e-9)
            if abs(math.remainder(s["angle"] - o["angle"], math.pi)) > ang_tol:
                continue
            n = np.array([-d[1], d[0]])
            if max(abs((p0 - q0) @ n), abs((p1 - q0) @ n)) > off_tol:
                continue
            ta, tb = sorted([(p0 - q0) @ d, (p1 - q0) @ d])
            L = (q1 - q0) @ d
            if ta > L + gap or tb < -gap:
                continue
            lo, hi = min(0.0, ta), max(L, tb)
            w0, w1 = o["len"], s["len"]
            o["p0"], o["p1"] = (q0 + d * lo).tolist(), (q0 + d * hi).tolist()
            o["len"] = float(hi - lo)
            o["rms"] = float((o["rms"] * w0 + s["rms"] * w1) / (w0 + w1))
            o["thickness"] = float(max(o["thickness"], s["thickness"]))
            o["cells"] += s["cells"]
            merged = True
            break
        if not merged:
            out.append(dict(s))
    return out


def refine_with_points(segs, pts, band=0.05, iters=2):
    """Each segment refitted to the raw map points in its band (the cells quantise to 5 cm); thickness from them."""
    tree = cKDTree(pts)
    for s in segs:
        p0, p1 = np.array(s["p0"]), np.array(s["p1"])
        for _ in range(iters):
            L = np.linalg.norm(p1 - p0)
            if L < 1e-6:
                break
            d = (p1 - p0) / L
            n = np.array([-d[1], d[0]])
            idx = tree.query_ball_point((p0 + p1) / 2, L / 2 + band)
            if len(idx) < 10:
                break
            X = pts[idx]
            t, o = (X - p0) @ d, (X - p0) @ n
            X = X[(np.abs(o) < band) & (t > -band) & (t < L + band)]
            if len(X) < 10:
                break
            m, dd = fit_line(X)
            if dd @ d < 0:
                dd = -dd
            tt = (X - m) @ dd
            p0, p1 = m + dd * np.percentile(tt, 0.5), m + dd * np.percentile(tt, 99.5)
            off = (X - m) @ np.array([-dd[1], dd[0]])
            s.update({"p0": p0.tolist(), "p1": p1.tolist(), "len": float(np.linalg.norm(p1 - p0)),
                      "angle": float(math.atan2(dd[1], dd[0])), "rms": float(np.sqrt(np.mean(off ** 2))),
                      "thickness": float(np.percentile(off, 95) - np.percentile(off, 5)), "points": int(len(X))})
    return segs


def snap(segs, dirs, tol=math.radians(4)):
    """Turn each segment about its centre onto the nearest dominant direction when it is within tol."""
    for s in segs:
        best = min(dirs, key=lambda a: abs(math.remainder(s["angle"] - a, math.pi)), default=None)
        if best is None or abs(math.remainder(s["angle"] - best, math.pi)) > tol:
            continue
        p0, p1 = np.array(s["p0"]), np.array(s["p1"])
        m, L = (p0 + p1) / 2, s["len"]
        a = best if math.cos(best - s["angle"]) > 0 else best + math.pi
        d = np.array([math.cos(a), math.sin(a)])
        s["p0"], s["p1"], s["angle"], s["snapped"] = (m - d * L / 2).tolist(), (m + d * L / 2).tolist(), a, True
    return segs


# ----------------------------------------------------------------------------------------------- metrics
def sample_segments(S, step=0.05):
    out = []
    for x0, y0, x1, y1 in S:
        L = math.hypot(x1 - x0, y1 - y0)
        k = max(int(L / step), 1)
        u = (np.arange(k) + 0.5) / k
        out.append(np.c_[x0 + u * (x1 - x0), y0 + u * (y1 - y0), np.full(k, math.atan2(y1 - y0, x1 - x0)), np.full(k, L / k)])
    return np.concatenate(out) if out else np.zeros((0, 4))


def metrics(segs, dirs, gt_walls=None, gt_obst=None, seen_pts=None, tol=0.05):
    m = {"segments": len(segs), "length_m": round(float(sum(s["len"] for s in segs)), 2)}
    if segs:
        L = np.array([s["len"] for s in segs])
        th = np.array([s["thickness"] for s in segs])
        m["thickness_median_cm"] = round(float(np.median(th)) * 100, 2)
        m["thick_over_8cm_pct"] = round(float(L[th > 0.08].sum() / L.sum() * 100), 1)  # doubled walls
        if len(dirs) >= 1:
            dev = np.array([min(abs(math.remainder(s["angle"] - a, math.pi / 2)) for a in dirs[:1]) for s in segs])
            m["axis_aligned_pct"] = round(float(L[np.degrees(dev) < 2].sum() / L.sum() * 100), 1)  # Manhattan-ness
    if gt_walls is None:
        return m
    G = sample_segments(gt_walls)
    if seen_pts is not None and len(seen_pts):  # only what the laser saw
        dseen, _ = cKDTree(seen_pts).query(G[:, :2])
        G = G[dseen < 0.1]
    E = sample_segments([[*s["p0"], *s["p1"]] for s in segs])
    if not len(E) or not len(G):
        return m
    # coverage: true wall length within tol of an extracted segment of a similar direction
    tE = cKDTree(E[:, :2])
    dG, iG = tE.query(G[:, :2])
    okG = (dG < tol) & (np.degrees(np.abs(np.remainder(G[:, 2] - E[iG, 2] + np.pi / 2, np.pi) - np.pi / 2)) < 5)
    m["coverage_pct"] = round(float(G[okG, 3].sum() / G[:, 3].sum() * 100), 1)
    # precision: extracted length on a true wall; on clutter; on nothing
    tG = cKDTree(G[:, :2])
    dE, iE = tG.query(E[:, :2])
    on_wall = dE < tol
    on_obst = np.zeros(len(E), bool)
    if gt_obst is not None and len(gt_obst):
        O = sample_segments(gt_obst)
        on_obst = (cKDTree(O[:, :2]).query(E[:, :2])[0] < tol) & ~on_wall
    m["precision_pct"] = round(float(E[on_wall, 3].sum() / E[:, 3].sum() * 100), 1)
    m["on_clutter_pct"] = round(float(E[on_obst, 3].sum() / E[:, 3].sum() * 100), 1)
    m["spurious_pct"] = round(float(E[~on_wall & ~on_obst, 3].sum() / E[:, 3].sum() * 100), 1)
    m["offset_cm_mean"] = round(float(np.average(dE[on_wall], weights=E[on_wall, 3])) * 100, 2) if on_wall.any() else None
    m["angle_err_deg_mean"] = round(float(np.average(
        np.degrees(np.abs(np.remainder(E[on_wall, 2] - G[iE[on_wall], 2] + np.pi / 2, np.pi) - np.pi / 2)),
        weights=E[on_wall, 3])), 2) if on_wall.any() else None
    return m


# ------------------------------------------------------------------------------------------------ export
def write_svg(path, pts, segs, gt=None, scale=40.0, margin=1.0):
    allp = [pts] + ([np.array(gt)[:, :2], np.array(gt)[:, 2:]] if gt is not None and len(gt) else [])
    P = np.concatenate([p for p in allp if len(p)])
    x0, y0 = P.min(0) - margin
    x1, y1 = P.max(0) + margin
    W, H = (x1 - x0) * scale, (y1 - y0) * scale
    X = lambda x: (x - x0) * scale  # noqa: E731
    Y = lambda y: (y1 - y) * scale  # noqa: E731
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.0f}" height="{H:.0f}" viewBox="0 0 {W:.0f} {H:.0f}">',
         '<rect width="100%" height="100%" fill="#ffffff"/>']
    sub = pts[:: max(1, len(pts) // 60000)]
    o.append('<g fill="#9ca3af">' + "".join(f'<rect x="{X(x):.1f}" y="{Y(y):.1f}" width="1.2" height="1.2"/>' for x, y in sub) + "</g>")
    if gt is not None:
        o.append('<g stroke="#16a34a" stroke-width="5" stroke-opacity="0.35">' + "".join(
            f'<line x1="{X(a):.1f}" y1="{Y(b):.1f}" x2="{X(c):.1f}" y2="{Y(d):.1f}"/>' for a, b, c, d in gt) + "</g>")
    o.append('<g stroke="#111827" stroke-width="2.2" stroke-linecap="round">' + "".join(
        f'<line x1="{X(s["p0"][0]):.1f}" y1="{Y(s["p0"][1]):.1f}" x2="{X(s["p1"][0]):.1f}" y2="{Y(s["p1"][1]):.1f}"'
        + (' stroke="#dc2626"' if s["thickness"] > 0.08 else "") + "/>" for s in segs) + "</g>")
    o.append("</svg>")
    Path(path).write_text("\n".join(o))


def write_dxf(path, segs):
    """Minimal ASCII DXF (R12): one LINE per wall on layer WALLS, metres."""
    o = ["0", "SECTION", "2", "ENTITIES"]
    for s in segs:
        o += ["0", "LINE", "8", "WALLS", "10", f"{s['p0'][0]:.4f}", "20", f"{s['p0'][1]:.4f}", "30", "0.0",
              "11", f"{s['p1'][0]:.4f}", "21", f"{s['p1'][1]:.4f}", "31", "0.0"]
    o += ["0", "ENDSEC", "0", "EOF"]
    Path(path).write_text("\n".join(o) + "\n")


def extract(pts, do_snap=False):
    C, cnt = occupied_cells(pts)
    tree, nbrs, ang, lin = local_lines(C)
    dirs = dominant_directions(ang, lin)
    used = np.zeros(len(C), bool)
    segs = axis_lines(C, ang, lin, dirs, used)
    segs = merge_collinear(segs + grow_segments(C, tree, nbrs, ang, lin, used=used))
    segs = refine_with_points([s for s in segs if s["len"] >= 0.4], pts)
    if do_snap and dirs:
        segs = snap(segs, dirs)
    return segs, dirs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scans")
    ap.add_argument("traj")
    ap.add_argument("out")
    ap.add_argument("--env")
    ap.add_argument("--gt")
    ap.add_argument("--snap", action="store_true")
    ap.add_argument("--every", type=int, default=2)
    a = ap.parse_args()
    st, ang, sc, bt = read_bin(a.scans)
    tt, P = read_tum(a.traj)
    pts = map_points(st, ang, sc, tt, P, every=a.every, beam_time=bt)
    gt_walls = gt_obst = seen = None
    world_from_map = [0.0, 0.0, 0.0]  # x, y, heading: map frame -> world (identity without a ground truth)
    if a.gt:  # the map into the world: the rigid transform that best fits the trajectory onto the ground truth
        gt_t, G = read_tum(a.gt)
        k = np.clip(np.searchsorted(gt_t, tt), 0, len(gt_t) - 1)
        ok = np.abs(gt_t[k] - tt) < 0.02
        A, Bm = P[ok, :2], G[k[ok], :2]
        ma, mb = A.mean(0), Bm.mean(0)
        U, _, Vt = np.linalg.svd((A - ma).T @ (Bm - mb))
        Rm = (U @ Vt).T
        if np.linalg.det(Rm) < 0:
            Vt[-1] *= -1
            Rm = (U @ Vt).T
        pts = (pts - ma) @ Rm.T + mb
        th = math.atan2(Rm[1, 0], Rm[0, 0])
        t = mb - Rm @ ma
        world_from_map = [float(t[0]), float(t[1]), th]
        seen = map_points(st, ang, sc, gt_t, G, every=4, beam_time=bt)  # the laser's hits at the true poses
    if a.env:
        env = json.loads(Path(a.env).read_text())
        gt_walls = np.array(env.get("walls", []), float).reshape(-1, 4)
        gt_obst = np.array(env.get("obstacles", []), float).reshape(-1, 4)
    segs, dirs = extract(pts, a.snap)
    m = metrics(segs, dirs, gt_walls, gt_obst, seen)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "walls.json").write_text(json.dumps({"metrics": m, "directions_deg": [round(math.degrees(d), 2) for d in dirs],
                                                "frame": "world" if a.gt else "slam", "world_from_map": world_from_map,
                                                "segments": segs}, indent=1))
    write_svg(out / "walls.svg", pts, segs, gt_walls)
    write_dxf(out / "walls.dxf", segs)
    print(json.dumps(m))


if __name__ == "__main__":
    main()
