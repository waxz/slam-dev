"""Q6: the 'raster envelope' recipe (occupancy grid -> morphological close -> outlines -> Douglas-Peucker -> optional
Manhattan snap) against our gradient-field extraction, scored against the true plan."""
import sys, json, math, time, numpy as np
from scipy import ndimage
from shapely.geometry import box, LineString
from shapely.ops import unary_union
sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts")
import walls as W
D, traj = sys.argv[1], sys.argv[2]; env = json.load(open(f"{D}/env.json"))
gw = np.array(env["walls"], float).reshape(-1, 4); go = np.array(env.get("obstacles", []), float).reshape(-1, 4)
ga = np.array(env.get("arcs", []), float).reshape(-1, 5) if env.get("arcs") else None
st, ang, sc, bt = W.read_bin(f"{D}/scans_odom_imu_bt.bin"); gt_t, G = W.read_tum(f"{D}/gt.tum")
seen = W.map_points(st, ang, sc, gt_t, G, every=4, beam_time=bt)
def metr(segs, arcs=()):
    m = W.metrics(segs, [], gw, go, seen, arcs=list(arcs), gt_arcs=ga)
    return " ".join(f"{k}={m.get(k)}" for k in ("segments", "coverage_pct", "precision_pct", "spurious_pct", "offset_cm_mean", "arcs"))
def seg(p0, p1):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float); d = p1 - p0
    return {"p0": p0.tolist(), "p1": p1.tolist(), "len": float(np.hypot(*d)), "angle": math.atan2(d[1], d[0]), "thickness": 0.0, "rms": 0.0, "cells": 0}
def envelope(pts, res=0.05, snap=False):
    lo = pts.min(0) - 1; ij = np.floor((pts - lo) / res).astype(int); H, Wd = ij.max(0)[::-1] + 2
    cnt = np.zeros((H, Wd), np.int32); np.add.at(cnt, (ij[:, 1], ij[:, 0]), 1)
    occ = ndimage.binary_closing(cnt >= 2, structure=np.ones((3, 3)))                     # seal speckle gaps
    rects = []
    for r in range(H):  # horizontal runs -> rectangles -> union: the outline of the occupied area
        row = occ[r]; e = np.flatnonzero(np.diff(np.r_[0, row.astype(int), 0]))
        for a0, a1 in zip(e[::2], e[1::2]):
            rects.append(box(lo[0] + a0 * res, lo[1] + r * res, lo[0] + a1 * res, lo[1] + (r + 1) * res))
    U = unary_union(rects)
    rings = [g.exterior for g in getattr(U, "geoms", [U])] + [i for g in getattr(U, "geoms", [U]) for i in g.interiors]
    out = []
    for rg in rings:
        c = np.asarray(rg.simplify(0.05).coords)                                            # Douglas-Peucker, 5 cm
        for p0, p1 in zip(c[:-1], c[1:]):
            if np.hypot(*(p1 - p0)) >= 0.3: out.append(seg(p0, p1))
    if snap:  # Manhattan: walls within 10 deg of the axes turned onto them (about their midpoint)
        for s in out:
            a = s["angle"]; t = round(a / (math.pi / 2)) * (math.pi / 2)
            if abs(a - t) < math.radians(10):
                m = (np.array(s["p0"]) + s["p1"]) / 2; h = s["len"] / 2; d = np.array([math.cos(t), math.sin(t)])
                s.update(seg(m - h * d, m + h * d))
    return out
for name, (tt, P) in (("true poses", W.read_tum(f"{D}/gt.tum")), ("SLAM poses", W.read_tum(traj))):
    if name == "SLAM poses":  # into the world frame, as walls.py does
        k = np.clip(np.searchsorted(gt_t, tt), 0, len(gt_t) - 1); ok = np.abs(gt_t[k] - tt) < 0.02
        A, B = P[ok, :2], G[k[ok], :2]; ma, mb = A.mean(0), B.mean(0); U_, _, Vt = np.linalg.svd((A - ma).T @ (B - mb)); R = (U_ @ Vt).T
        if np.linalg.det(R) < 0: Vt[-1] *= -1; R = (U_ @ Vt).T
        P = np.c_[(P[:, :2] - ma) @ R.T + mb, P[:, 2] + math.atan2(R[1, 0], R[0, 0])]
    pts = W.map_points(st, ang, sc, tt, P, beam_time=bt)
    t0 = time.perf_counter(); E = envelope(pts); t1 = time.perf_counter(); Es = envelope(pts, snap=True)
    t2 = time.perf_counter(); segs, arcs, _, _ = W.extract_field(pts); t3 = time.perf_counter()
    print(f"--- {name}")
    print(f"  envelope (raster, DP)        {metr(E)}  [{t1-t0:.1f} s]")
    print(f"  envelope + Manhattan snap    {metr(Es)}")
    print(f"  ours (gradient field)        {metr(segs, arcs)}  [{t3-t2:.1f} s]")
