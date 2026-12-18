"""CV initial CAD + point-cloud refinement + point labels (prototype).

build(st, ang, sc, bt, tt, P) -> dict(lines=[{p0,p1,len,angle,thickness,rms,support}], arcs=[...], pts, labels, images)

1. Images at 5 cm: HIT (cells hit >= 2), FREE (cells crossed by beams >= 2, never a hit cell), from dense ray casting.
2. Point labels (nothing deleted):
     transient = hit cells that were also seen through clearly more often (free >= 3 and free > 2 x hits): people, doors
                 that moved; kept, not used for CAD (and not for matching);
     clutter   = points on islands (enclosed by free space, hit, 2-D, < 2.5 m2); kept, not used for CAD;
     structure = points explained by a refined primitive (within 5 cm); the rest stays 'other' (kept).
3. Initial lines: a global Hough transform on the structure-candidate pixels (HIT, not transient, not island, next to
   free space), peaks taken one at a time; each peak's pixels split into runs along the line (gaps > 0.5 m: doors);
   runs >= 0.5 m kept; their pixels removed; until the peak is < 1 m of support.
4. Refinement with the points: per line, the candidate points within a 10 cm band (and 0.3 m beyond the ends), a robust
   total-least-squares fit (Huber IRLS), endpoints from the inliers' extent, runs split at gaps; twice.
   Arcs: kept from the gradient-field extraction (walls.extract_field), refined on the same point labels.
"""
import math, numpy as np
from scipy import ndimage
import walls as W

RES = 0.05


def images(st, ang, sc, tt, P, pts, rmax=15.0, step=1):
    lo = pts.min(0) - 2; hi = pts.max(0) + 2; NX, NY = np.ceil((hi - lo) / RES).astype(int)
    k = np.clip(np.searchsorted(tt, st), 0, len(tt) - 1); ss = np.arange(0, rmax, 0.04); acc = np.zeros(NX * NY, np.int64)
    for i in range(0, len(st), step):
        x, y, h = P[k[i]]; r = sc[i, ::step]; a = ang[::step]; okb = np.isfinite(r) & (r > 0.1) & (r < rmax)
        r, a = r[okb], a[okb] + h
        L = ss[None, :] < (r[:, None] - 0.10)
        X = x + ss[None, :] * np.cos(a)[:, None]; Y = y + ss[None, :] * np.sin(a)[:, None]
        ix = ((X[L] - lo[0]) / RES).astype(np.int64); iy = ((Y[L] - lo[1]) / RES).astype(np.int64)
        m = (ix >= 0) & (ix < NX) & (iy >= 0) & (iy < NY)
        acc += np.bincount(iy[m] * NX + ix[m], minlength=NX * NY)
    free = acc.reshape(NY, NX)
    ij = ((pts - lo) / RES).astype(int); hit = np.zeros((NY, NX), np.int32); np.add.at(hit, (ij[:, 1], ij[:, 0]), 1)
    return lo, (NX, NY), free, hit, ij


def islands(F, HIT, area_max=2.5):
    lab, n = ndimage.label(~F); border = set(np.unique(np.r_[lab[0], lab[-1], lab[:, 0], lab[:, -1]]))
    area = ndimage.sum(np.ones_like(lab), lab, index=np.arange(1, n + 1)); sl = ndimage.find_objects(lab)
    isl = np.zeros(n + 1, bool)
    for c in range(1, n + 1):
        if c in border or area[c - 1] * RES * RES >= area_max or sl[c - 1] is None: continue
        ys, xs = np.nonzero(lab[sl[c - 1]] == c); Q = np.c_[xs, ys] * RES
        if len(Q) < 4: continue
        V = np.linalg.svd(Q - Q.mean(0), full_matrices=False)[2]; width = np.ptp((Q - Q.mean(0)) @ V[1]) + RES
        isl[c] = int((HIT[sl[c - 1]] & (lab[sl[c - 1]] == c)).sum()) >= 10 and width > 0.20
    return isl[lab]


def hough_lines(mask, lo, min_votes=20, max_lines=400):
    ys, xs = np.nonzero(mask); X = lo[0] + (xs + 0.5) * RES; Y = lo[1] + (ys + 0.5) * RES
    alive = np.ones(len(X), bool); th = np.radians(np.arange(0, 180, 0.5)); C, S = np.cos(th), np.sin(th); NT = len(th)
    rmax = np.hypot(np.abs(X).max() + 1, np.abs(Y).max() + 1); nb = int(2 * rmax / RES) + 2
    def votes(ix):  # flat accumulator indices of these pixels' votes
        R = X[ix, None] * C[None] + Y[ix, None] * S[None]; ri = ((R + rmax) / RES).astype(np.int64)
        return (np.arange(NT)[None, :] * nb + ri).ravel()
    acc = np.zeros(NT * nb, np.float32)
    for c0 in range(0, len(X), 4000):
        acc += np.bincount(votes(np.arange(c0, min(c0 + 4000, len(X)))), minlength=NT * nb).astype(np.float32)
    out = []
    while len(out) < max_lines:
        A2 = acc.reshape(NT, nb); Af = A2[:, :-2] + A2[:, 1:-1] + A2[:, 2:]          # 15 cm tolerance across
        t, b = np.unravel_index(np.argmax(Af), Af.shape); b += 1
        if Af[t, b - 1] < min_votes: break
        rho = b * RES - rmax; n = np.array([C[t], S[t]]); d = np.array([-S[t], C[t]])
        idx = np.flatnonzero(alive); near = np.abs(X[idx] * n[0] + Y[idx] * n[1] - rho) <= 0.075
        cand = idx[near]
        if len(cand):
            u = X[cand] * d[0] + Y[cand] * d[1]; o = np.argsort(u); u, cs = u[o], cand[o]
            br = np.flatnonzero(np.diff(u) > 0.5); starts = np.r_[0, br + 1]; ends = np.r_[br, len(u) - 1]
            for s_, e_ in zip(starts, ends):
                if u[e_] - u[s_] >= 0.5 and e_ - s_ + 1 >= 8:
                    out.append((n, rho, u[s_], u[e_]))
            alive[cand] = False
            acc -= np.bincount(votes(cand), minlength=NT * nb).astype(np.float32)
        else:  # nothing left at the peak (rounding): clear it
            acc.reshape(NT, nb)[t, b - 1:b + 2] = 0
    return out


def refine_line(Pc, n, rho, u0, u1, band=0.10, ext=0.3, iters=6):
    d = np.array([-n[1], n[0]])
    for _ in range(2):
        u = Pc @ d; r = Pc @ n - rho
        sel = (np.abs(r) < band) & (u > u0 - ext) & (u < u1 + ext)
        Q = Pc[sel]
        if len(Q) < 10: return None
        w = np.ones(len(Q))
        for _ in range(iters):  # Huber IRLS total least squares
            m = (w[:, None] * Q).sum(0) / w.sum(); Z = (Q - m) * np.sqrt(w)[:, None]
            v = np.linalg.svd(Z, full_matrices=False)[2]; n_ = v[1]; res = (Q - m) @ n_
            w = np.where(np.abs(res) < 0.02, 1.0, 0.02 / np.maximum(np.abs(res), 1e-9))
        if n_ @ n < 0: n_ = -n_
        n, rho, d = n_, float(m @ n_), np.array([-n_[1], n_[0]])
        uu = np.sort(Q @ d); u0, u1 = uu[int(0.01 * len(uu))], uu[int(0.99 * len(uu)) - 1]
    inl = np.abs(Q @ n - rho) < 0.05; res = (Q @ n - rho)[inl]
    return n, rho, u0, u1, float(np.sqrt(np.mean(res ** 2))) if inl.any() else 0.0, float(np.percentile(res, 95) - np.percentile(res, 5)) if inl.sum() > 5 else 0.0, int(inl.sum())


def build(st, ang, sc, bt, tt, P, free_step=1):
    pts = W.map_points(st, ang, sc, tt, P, beam_time=bt, every=1, stride=1)
    lo, (NX, NY), free, hit, ij = images(st, ang, sc, tt, P, pts, step=free_step)
    HIT = hit >= 2
    transient_cell = (free >= 3) & (free > 2 * hit) & (hit > 0)
    F = (free >= 2) & ~HIT
    isl = islands(F, HIT)
    lab_pt = np.full(len(pts), "other", object)
    tr = transient_cell[ij[:, 1], ij[:, 0]]; cl = isl[ij[:, 1], ij[:, 0]] & ~tr
    lab_pt[tr] = "transient"; lab_pt[cl] = "clutter"
    # candidates for structure: hit cells, not transient, not island, next to free space (a seen face)
    near_free = ndimage.binary_dilation(F, iterations=2)
    cand_img = HIT & ~transient_cell & ~isl & near_free
    H = hough_lines(cand_img, lo)
    usable = pts[(lab_pt == "other")]
    lines = []
    for n, rho, u0, u1 in H:
        r = refine_line(usable, n, rho, u0, u1)
        if r is None: continue
        n2, rho2, a0, a1, rms, thick, sup = r
        d = np.array([-n2[1], n2[0]]); p0 = n2 * rho2 + d * a0; p1 = n2 * rho2 + d * a1
        if a1 - a0 < 0.4: continue
        lines.append({"p0": p0.tolist(), "p1": p1.tolist(), "len": float(a1 - a0), "angle": math.atan2(d[1], d[0]),
                      "thickness": thick, "rms": rms, "cells": sup, "support": sup, "kind": "line"})
    lines = W.merge_collinear(lines)
    # arcs: from the gradient-field extraction on the structure-candidate points only
    try:
        _, arcs, _, _ = W.extract_field(usable)
    except Exception:
        arcs = []
    # structure points: within 5 cm of a refined line (or arc)
    struct = np.zeros(len(pts), bool)
    for s in lines:
        p0, p1 = np.array(s["p0"]), np.array(s["p1"]); e = p1 - p0; L2 = max(e @ e, 1e-9)
        t = np.clip((pts - p0) @ e / L2, 0, 1); dd = np.linalg.norm(pts - (p0 + t[:, None] * e), axis=1)
        struct |= dd < 0.05
    for a in arcs:
        c = np.array(a["c"]); dd = np.abs(np.linalg.norm(pts - c, axis=1) - a["r"]); struct |= dd < 0.05
    lab_pt[struct & (lab_pt == "other")] = "structure"
    return {"lines": lines, "arcs": arcs, "pts": pts, "labels": lab_pt, "lo": lo, "free": free, "hit": hit, "isl": isl,
            "transient_cell": transient_cell}
