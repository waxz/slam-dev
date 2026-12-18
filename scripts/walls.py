"""Wall extraction from a SLAM map (stage B of the parametric map): line segments with their thickness, dominant
directions, optional snapping to them; quality metrics, against a ground-truth floor plan when there is one; SVG and
DXF export.

    walls.py <scans.bin> <trajectory.tum> <out_dir> [--env env.json --gt gt.tum] [--mode field|lines] [--snap]

--mode field (default): lines and arcs from the map's gradient field (ridge points by non-maximum suppression, chained,
split and fitted by comparing line / corner / arc models, circles completed from all their points); --mode lines:
lines only, along the dominant directions and by region growing.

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
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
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


# ------------------------------------------------------------------------------- the gradient field (--mode field)
def ridge_points(pts, res=0.025, sigma=0.03, min_per_5cm=3.0):
    """Wall-centre points from the map's density field: D = the point counts smoothed (Gaussian, sigma); the normal of
    each cell from the Hessian (its most negative eigenvalue, across a wall); a ridge cell is a maximum along that normal
    (non-maximum suppression), the point at the peak of a parabola through the three samples. Returns the points, their
    normals (across the wall) and the density there."""
    lo = pts.min(0) - 5 * sigma
    ij = np.floor((pts - lo) / res).astype(int)
    shape = tuple(ij.max(0) + int(10 * sigma / res) + 2)
    H = np.zeros(shape)
    np.add.at(H, (ij[:, 0], ij[:, 1]), 1.0)
    D = ndimage.gaussian_filter(H, sigma / res)
    gx, gy = np.gradient(D, res)
    hxx, hxy = np.gradient(gx, res)
    _, hyy = np.gradient(gy, res)
    # a wall with min_per_5cm points per 5 cm of its length: its smoothed density at the ridge
    thr = (min_per_5cm * res / 0.05) / (math.sqrt(2 * math.pi) * sigma / res)
    I, J = np.where(D > thr)
    a, b, c = hxx[I, J], hxy[I, J], hyy[I, J]
    tr2, det = (a + c) / 2, a * c - b * b
    disc = np.sqrt(np.maximum(tr2 * tr2 - det, 0))
    l1, l2 = tr2 - disc, tr2 + disc  # l1 <= l2
    nx, ny = b, l1 - a  # the eigenvector of l1
    alt = np.hypot(nx, ny) < 1e-12
    nx, ny = np.where(alt, l1 - c, nx), np.where(alt, b, ny)
    nn = np.hypot(nx, ny) + 1e-30
    nx, ny = nx / nn, ny / nn
    # non-maximum suppression along the normal (a ridge cell is at least as dense as its neighbours one cell across),
    # then the ridge's position from a parabola through the three samples (bilinear)
    cx, cy = I.astype(float), J.astype(float)
    d0 = D[I, J]
    dm = ndimage.map_coordinates(D, [cx - nx, cy - ny], order=1, mode="nearest")
    dp = ndimage.map_coordinates(D, [cx + nx, cy + ny], order=1, mode="nearest")
    curv = dm - 2 * d0 + dp
    with np.errstate(divide="ignore", invalid="ignore"):
        off = 0.5 * (dm - dp) / curv
    ok = (l1 < 0) & (np.abs(l1) > 2 * np.abs(l2)) & (d0 >= dm) & (d0 >= dp) & (curv < 0) & (np.abs(off) <= 0.5)
    step = off * res
    P = lo + (np.c_[I, J][ok] + 0.5) * res + step[ok, None] * np.c_[nx, ny][ok]
    return P, np.c_[nx, ny][ok], D[I, J][ok]


def curvature(P, N, radius=0.2):
    """Signed curvature at each ridge point: a quadratic v = a u^2 + b u + c fitted to its neighbours in its own frame
    (u along the wall, v across), kappa = 2a / (1 + b^2)^1.5."""
    tree = cKDTree(P)
    K = np.full(len(P), np.nan)
    for i, nb in enumerate(tree.query_ball_point(P, radius)):
        if len(nb) < 6:
            continue
        n = N[i]
        t = np.array([-n[1], n[0]])
        Q = P[nb] - P[i]
        keep = np.abs(N[nb] @ n) > 0.8
        u, v = Q[keep] @ t, Q[keep] @ n
        if len(u) < 6 or np.ptp(u) < radius:
            continue
        A = np.c_[u * u, u, np.ones_like(u)]
        co, *_ = np.linalg.lstsq(A, v, rcond=None)
        K[i] = 2 * co[0] / (1 + co[1] ** 2) ** 1.5
    return K


def chains(P, N, link=0.08, max_turn=math.radians(25)):
    """Ridge points joined into ordered curves: neighbours within link whose walls run the same way."""
    tree = cKDTree(P)
    pr = tree.query_pairs(link, output_type="ndarray")
    if not len(pr):
        return []
    ok = np.abs(np.sum(N[pr[:, 0]] * N[pr[:, 1]], 1)) > math.cos(max_turn)
    pr = pr[ok]
    G = coo_matrix((np.ones(len(pr)), (pr[:, 0], pr[:, 1])), shape=(len(P), len(P)))
    nc, lab = connected_components(G, directed=False)
    out = []
    for k in range(nc):
        idx = np.where(lab == k)[0]
        if len(idx) < 8:
            continue
        out.extend(order_chain(P, idx, link))
    return out


def order_chain(P, idx, link):
    """Points in walking order: from one end (the farthest point from an arbitrary one), each next the nearest unused
    within 2 link; a gap starts a new chain."""
    Q = P[idx]
    tree = cKDTree(Q)
    start = int(np.argmax(np.linalg.norm(Q - Q[0], axis=1)))
    used = np.zeros(len(Q), bool)
    out, cur, i = [], [], start
    while True:
        used[i] = True
        cur.append(i)
        d, j = tree.query(Q[i], k=min(12, len(Q)))
        nxt = [jj for dd, jj in zip(np.atleast_1d(d), np.atleast_1d(j)) if not used[jj] and dd < 2 * link]
        if nxt:
            i = nxt[0]
            continue
        out.append(idx[np.array(cur)])
        rest = np.where(~used)[0]
        if not len(rest):
            break
        # restart from the unused point farthest along from the last chain's start
        i = int(rest[np.argmax(np.linalg.norm(Q[rest] - Q[start], axis=1))])
        cur = []
    return [c for c in out if len(c) >= 8]


def fit_circle(X):
    """Algebraic (Kasa) circle, refined by Gauss-Newton on the geometric distance. Returns centre, radius."""
    A = np.c_[2 * X, np.ones(len(X))]
    b = (X ** 2).sum(1)
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    c = sol[:2]
    r = math.sqrt(max(sol[2] + c @ c, 1e-12))
    for _ in range(10):
        d = X - c
        dist = np.linalg.norm(d, axis=1) + 1e-12
        res = dist - r
        J = np.c_[-d / dist[:, None], -np.ones(len(X))]
        step, *_ = np.linalg.lstsq(J, -res, rcond=None)
        c, r = c + step[:2], r + step[2]
        if np.abs(step).max() < 1e-7:
            break
    return c, abs(r)


def arc_of(X, c, r):
    ang = np.unwrap(np.arctan2(X[:, 1] - c[1], X[:, 0] - c[0]))
    a0, a1 = ang.min(), ang.max()
    return a0, a1  # radians, counter-clockwise from a0 to a1


def line_ok(X, tol_rms, tol_max):
    if len(X) < 4:
        return False
    m, d = fit_line(X)
    off = (X - m) @ np.array([-d[1], d[0]])
    return np.sqrt(np.mean(off ** 2)) <= tol_rms and np.abs(off).max() <= tol_max


def split_index(X):
    ch = X[-1] - X[0]
    L = np.linalg.norm(ch)
    dev = np.abs((X - X[0]) @ (np.array([-ch[1], ch[0]]) / L)) if L > 1e-6 else np.linalg.norm(X - X[0], axis=1)
    return int(np.argmax(dev[2:-2])) + 2 if len(X) > 6 else len(X) // 2


def line_rms(X):
    m, d = fit_line(X)
    off = (X - m) @ np.array([-d[1], d[0]])
    return float(np.sqrt(np.mean(off ** 2))), float(np.abs(off).max())


def fit_primitives(X, tol_rms=0.012, tol_max=0.04, min_len=0.3, min_arc_deg=30.0, r_range=(0.5, 25.0), min_arc_len=1.0):
    """Split and fit by comparing models, not only thresholds: an arc (long, wide and loose enough: smoothing rounds
    every corner, and a rounded corner fits a small arc) when it explains the points clearly better than one line, or
    better than two lines meeting at a corner; else one line or a corner when within tolerance; otherwise split at the
    point farthest from the chord between the ends, and recurse."""
    if len(X) < 8 or (np.linalg.norm(X[-1] - X[0]) < min_len and np.ptp(X, 0).max() < min_len):
        return []
    rl, ml = line_rms(X)
    arc = None
    if len(X) >= 12:
        c, r = fit_circle(X)
        res = np.linalg.norm(X - c, axis=1) - r
        a0, a1 = arc_of(X, c, r)
        span = math.degrees(a1 - a0)
        ra, ma = float(np.sqrt(np.mean(res ** 2))), float(np.abs(res).max())
        if (ra <= tol_rms and ma <= tol_max and r_range[0] <= r <= r_range[1] and min_arc_deg <= span <= 359
                and r * math.radians(span) >= min_arc_len):
            arc = ({"kind": "arc", "c": c.tolist(), "r": float(r), "a0": math.degrees(a0), "a1": math.degrees(a1),
                    "len": float(r * (a1 - a0)), "rms": ra, "thickness": float(np.percentile(res, 95) - np.percentile(res, 5)),
                    "cells": int(len(X))}, ra)
    if arc and arc[1] < 0.5 * rl:
        return [arc[0]]
    if rl <= tol_rms and ml <= tol_max:
        seg = make_segment(X)
        seg["kind"] = "line"
        return [seg]
    k = split_index(X)
    if arc:
        (r1, m1), (r2, m2) = line_rms(X[:k + 1]), line_rms(X[k:])
        rc = math.sqrt(((k + 1) * r1 * r1 + (len(X) - k) * r2 * r2) / (len(X) + 1))
        if arc[1] <= rc:
            return [arc[0]]
    return fit_primitives(X[:k + 1], tol_rms, tol_max, min_len, min_arc_deg, r_range, min_arc_len) + \
        fit_primitives(X[k:], tol_rms, tol_max, min_len, min_arc_deg, r_range, min_arc_len)


def merge_arcs(arcs, c_tol=0.06, r_tol=0.04, gap_deg=8.0):
    """Arcs of one circle (centres and radii agree) joined when their angular ranges touch."""
    arcs = sorted(arcs, key=lambda a: -a["len"])
    out = []
    for a in arcs:
        for o in out:
            if np.linalg.norm(np.array(a["c"]) - o["c"]) > c_tol or abs(a["r"] - o["r"]) > r_tol:
                continue
            # a's range expressed near o's
            s0 = o["a0"] + ((a["a0"] - o["a0"] + 180) % 360 - 180)
            s1 = s0 + (a["a1"] - a["a0"])
            if s0 > o["a1"] + gap_deg or s1 < o["a0"] - gap_deg:
                continue
            w0, w1 = o["len"], a["len"]
            o["a0"], o["a1"] = min(o["a0"], s0), max(o["a1"], s1)
            o["r"] = (o["r"] * w0 + a["r"] * w1) / (w0 + w1)
            o["len"] = math.radians(o["a1"] - o["a0"]) * o["r"]
            o["thickness"] = max(o["thickness"], a["thickness"])
            o["cells"] += a["cells"]
            break
        else:
            out.append(dict(a, c=np.array(a["c"])))
    for o in out:
        o["c"] = [float(v) for v in o["c"]]
    return out


def complete_circles(arcs, lines, P, tol, gap_deg=6.0, min_len=1.0, min_span=20.0):
    """Hypothesise and verify: every circle found (merged arcs) collects all ridge points on it (within tol); their
    contiguous angular runs become its arcs, and line pieces lying on it (approximations of the curve) are dropped."""
    groups = []  # arcs of one circle (centres and radii agree)
    for a in arcs:
        for g in groups:
            if np.linalg.norm(np.array(a["c"]) - g[0]["c"]) < 0.12 and abs(a["r"] - g[0]["r"]) < 0.1:
                g.append(a)
                break
        else:
            groups.append([a])
    circles = []
    for g in groups:  # the circle refitted to every ridge point near any of its arcs
        c0 = np.mean([q["c"] for q in g], axis=0)
        r0 = float(np.mean([q["r"] for q in g]))
        near = np.abs(np.linalg.norm(P - c0, axis=1) - r0) < 0.06
        c, r = fit_circle(P[near]) if near.sum() >= 12 else (c0, r0)
        circles.append((np.asarray(c), float(r), max(g, key=lambda q: q["len"])))
    out = []
    for c, r, a in circles:
        d = np.linalg.norm(P - c, axis=1)
        on = np.abs(d - r) < tol
        ang = np.sort(np.degrees(np.arctan2(P[on, 1] - c[1], P[on, 0] - c[0])) % 360)
        if len(ang) < 8:
            out.append(a)
            continue
        gaps = np.diff(np.r_[ang, ang[0] + 360])
        k0 = int(np.argmax(gaps))  # start after the widest gap
        ang = np.roll(ang, -(k0 + 1))
        ang = np.where(ang < ang[0], ang + 360, ang)
        cuts = np.where(np.diff(ang) > gap_deg)[0]
        for i, j in zip(np.r_[0, cuts + 1], np.r_[cuts + 1, len(ang)]):
            span = ang[j - 1] - ang[i]
            if r * math.radians(span) >= min_len and span >= min_span and j - i >= 8:
                out.append({"kind": "arc", "c": c.tolist(), "r": float(r), "a0": float(ang[i]), "a1": float(ang[j - 1]),
                            "len": float(r * math.radians(span)), "rms": a["rms"], "thickness": a["thickness"], "cells": int(j - i)})
    keep = []
    for q in lines:  # a line lying on a circle: an approximation of the arc
        X = sample_segments([[*q["p0"], *q["p1"]]])[:, :2]
        if any(np.mean(np.abs(np.linalg.norm(X - c, axis=1) - r) < 2 * tol) > 0.8 for c, r, _ in circles):
            continue
        keep.append(q)
    return out, keep


def refine_arcs(arcs, pts, band=0.05):
    """Each arc refitted to the raw map points in its band and angular range; thickness from them."""
    tree = cKDTree(pts)
    for a in arcs:
        c, r = np.array(a["c"]), a["r"]
        idx = tree.query_ball_point(c, r + band)
        if len(idx) < 10:
            continue
        X = pts[idx]
        d = np.linalg.norm(X - c, axis=1)
        ang = np.degrees(np.arctan2(X[:, 1] - c[1], X[:, 0] - c[0]))
        rel = (ang - a["a0"]) % 360
        X = X[(np.abs(d - r) < band) & (rel <= a["a1"] - a["a0"])]
        if len(X) < 10:
            continue
        c2, r2 = fit_circle(X)
        res = np.linalg.norm(X - c2, axis=1) - r2
        a.update({"c": c2.tolist(), "r": float(r2), "rms": float(np.sqrt(np.mean(res ** 2))),
                  "thickness": float(np.percentile(res, 95) - np.percentile(res, 5)), "points": int(len(X)),
                  "len": float(r2 * math.radians(a["a1"] - a["a0"]))})
    return arcs


def ridge_noise(P, radius=0.15):
    """The ridge points' scatter about their local straight line (median over neighbourhoods): the map's noise."""
    tree = cKDTree(P)
    out = []
    for i in range(0, len(P), max(1, len(P) // 3000)):
        nb = tree.query_ball_point(P[i], radius)
        if len(nb) < 8:
            continue
        Q = P[nb] - P[nb].mean(0)
        w = np.linalg.eigvalsh(Q.T @ Q)
        out.append(math.sqrt(w[0] / len(nb)))
    return float(np.median(out)) if out else 0.005


def extract_field(pts, do_snap=False):
    """Lines and arcs from the gradient field: ridge points, chains, split and fit (tolerances scaled to the map's
    noise), merged, refitted to the points."""
    P, N, _ = ridge_points(pts)
    noise = ridge_noise(P)
    tol_rms, tol_max = max(0.012, 2.5 * noise), max(0.04, 5 * noise)
    prims = []
    for ch in chains(P, N):
        prims += fit_primitives(P[ch], tol_rms=tol_rms, tol_max=tol_max)
    lines = [q for q in prims if q["kind"] == "line"]
    arcs = [q for q in prims if q["kind"] == "arc"]
    lines = merge_collinear(lines)
    for q in lines:
        q["kind"] = "line"
    lines = refine_with_points([q for q in lines if q["len"] >= 0.4], pts)
    arcs = merge_arcs(arcs)
    if arcs:
        arcs, lines = complete_circles(arcs, lines, P, max(0.03, 3 * noise))
    arcs = refine_arcs(arcs, pts)
    arcs = [a for a in arcs if a["len"] >= 0.4]
    # directions for snapping and the axis share, from the lines
    C, _ = occupied_cells(pts)
    _, _, ang, lin = local_lines(C)
    dirs = dominant_directions(ang, lin)
    if do_snap and dirs:
        lines = snap(lines, dirs)
    extract_field.noise = noise
    return lines, arcs, dirs, P


# ----------------------------------------------------------------------------------------------- metrics
def sample_segments(S, step=0.05):
    out = []
    for x0, y0, x1, y1 in S:
        L = math.hypot(x1 - x0, y1 - y0)
        k = max(int(L / step), 1)
        u = (np.arange(k) + 0.5) / k
        out.append(np.c_[x0 + u * (x1 - x0), y0 + u * (y1 - y0), np.full(k, math.atan2(y1 - y0, x1 - x0)), np.full(k, L / k)])
    return np.concatenate(out) if out else np.zeros((0, 4))


def sample_arcs(A, step=0.05):
    out = []
    for cx, cy, r, a0, a1 in A:
        a0, a1 = math.radians(a0), math.radians(a1)
        if a1 < a0:
            a1 += 2 * math.pi
        L = r * (a1 - a0)
        k = max(int(L / step), 1)
        t = a0 + (np.arange(k) + 0.5) / k * (a1 - a0)
        out.append(np.c_[cx + r * np.cos(t), cy + r * np.sin(t), t + math.pi / 2, np.full(k, L / k)])
    return np.concatenate(out) if out else np.zeros((0, 4))


def metrics(segs, dirs, gt_walls=None, gt_obst=None, seen_pts=None, tol=0.05, arcs=(), gt_arcs=None):
    m = {"segments": len(segs), "length_m": round(float(sum(s["len"] for s in segs) + sum(a["len"] for a in arcs)), 2)}
    if arcs or gt_arcs is not None:
        m["arcs"] = len(arcs)
    if segs or arcs:
        L = np.array([s["len"] for s in list(segs) + list(arcs)])
        th = np.array([s["thickness"] for s in list(segs) + list(arcs)])
        m["thickness_median_cm"] = round(float(np.median(th)) * 100, 2)
        m["thick_over_8cm_pct"] = round(float(L[th > 0.08].sum() / L.sum() * 100), 1)  # doubled walls
        if len(dirs) >= 1 and segs:
            Ls = np.array([s["len"] for s in segs])
            dev = np.array([min(abs(math.remainder(s["angle"] - a, math.pi / 2)) for a in dirs[:1]) for s in segs])
            m["axis_aligned_pct"] = round(float(Ls[np.degrees(dev) < 2].sum() / L.sum() * 100), 1)  # Manhattan-ness
    if gt_walls is None:
        return m
    G = sample_segments(gt_walls)
    if gt_arcs is not None and len(gt_arcs):
        G = np.concatenate([G, sample_arcs(gt_arcs)])
    if seen_pts is not None and len(seen_pts):  # only what the laser saw
        dseen, _ = cKDTree(seen_pts).query(G[:, :2])
        G = G[dseen < 0.1]
    E = sample_segments([[*s["p0"], *s["p1"]] for s in segs])
    if arcs:
        E = np.concatenate([E, sample_arcs([[*a["c"], a["r"], a["a0"], a["a1"]] for a in arcs])])
    if gt_arcs is not None and len(gt_arcs) and arcs:  # each true arc: the nearest extracted arc's centre and radius
        errs = []
        for cx, cy, r, *_ in gt_arcs:
            best = min(arcs, key=lambda a: math.hypot(a["c"][0] - cx, a["c"][1] - cy) + abs(a["r"] - r))
            errs.append((math.hypot(best["c"][0] - cx, best["c"][1] - cy), abs(best["r"] - r)))
        m["arc_centre_err_cm"] = round(float(np.mean([e[0] for e in errs])) * 100, 2)
        m["arc_radius_err_cm"] = round(float(np.mean([e[1] for e in errs])) * 100, 2)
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
def write_svg(path, pts, segs, gt=None, scale=40.0, margin=1.0, arcs=(), gt_arcs=()):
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
    def arc_path(cx, cy, r, a0, a1, colour, width, opacity=1.0):
        t0, t1 = math.radians(a0), math.radians(a1)
        x0, y0 = cx + r * math.cos(t0), cy + r * math.sin(t0)
        x1, y1 = cx + r * math.cos(t1), cy + r * math.sin(t1)
        large = 1 if (a1 - a0) % 360 > 180 else 0
        return (f'<path d="M {X(x0):.1f} {Y(y0):.1f} A {r * scale:.1f} {r * scale:.1f} 0 {large} 0 {X(x1):.1f} {Y(y1):.1f}" '
                f'fill="none" stroke="{colour}" stroke-width="{width}" stroke-opacity="{opacity}"/>')

    o.insert(-1 if o[-1] == "</svg>" else len(o), "".join(arc_path(*a, "#16a34a", 5, 0.35) for a in (gt_arcs if gt_arcs is not None else [])))
    o.append("".join(arc_path(*a["c"], a["r"], a["a0"], a["a1"], "#dc2626" if a["thickness"] > 0.08 else "#7c3aed", 2.2) for a in arcs))
    o.append("</svg>")
    Path(path).write_text("\n".join(o))


def write_dxf(path, segs, arcs=()):
    """Minimal ASCII DXF (R12): one LINE per straight wall and one ARC per curved wall (counter-clockwise, degrees) on
    layer WALLS, metres."""
    o = ["0", "SECTION", "2", "ENTITIES"]
    for s in segs:
        o += ["0", "LINE", "8", "WALLS", "10", f"{s['p0'][0]:.4f}", "20", f"{s['p0'][1]:.4f}", "30", "0.0",
              "11", f"{s['p1'][0]:.4f}", "21", f"{s['p1'][1]:.4f}", "31", "0.0"]
    for a in arcs:
        o += ["0", "ARC", "8", "WALLS", "10", f"{a['c'][0]:.4f}", "20", f"{a['c'][1]:.4f}", "30", "0.0",
              "40", f"{a['r']:.4f}", "50", f"{a['a0'] % 360:.4f}", "51", f"{a['a1'] % 360:.4f}"]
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
    ap.add_argument("--mode", choices=("lines", "field"), default="field",
                    help="lines: dominant-direction lines and region growing; field: lines and arcs from the gradient field")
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
    gt_arcs = np.array(env.get("arcs", []), float).reshape(-1, 5) if a.env else None
    arcs = []
    if a.mode == "field":
        segs, arcs, dirs, _ = extract_field(pts, a.snap)
        m_noise = extract_field.noise
    else:
        segs, dirs = extract(pts, a.snap)
    m = metrics(segs, dirs, gt_walls, gt_obst, seen, arcs=arcs, gt_arcs=gt_arcs)
    if a.mode == "field":
        m["ridge_noise_cm"] = round(m_noise * 100, 2)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "walls.json").write_text(json.dumps({"metrics": m, "directions_deg": [round(math.degrees(d), 2) for d in dirs],
                                                "frame": "world" if a.gt else "slam", "world_from_map": world_from_map,
                                                "segments": segs, "arcs": arcs, "mode": a.mode}, indent=1))
    write_svg(out / "walls.svg", pts, segs, gt_walls, arcs=arcs, gt_arcs=gt_arcs if gt_arcs is not None else [])
    write_dxf(out / "walls.dxf", segs, arcs)
    print(json.dumps(m))


if __name__ == "__main__":
    main()
