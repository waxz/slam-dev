"""Map quality without ground truth: how sharp is the map an estimate produces?

    python3 map_quality.py <seq_dir> est.tum:label [...] [--window t0,t1] [--radius 0.15] [--stride 2]

The map is every scan (stride) placed at the estimate's per-beam poses. For query points sampled from the map, the
neighbourhood within ``radius`` gives a 2x2 covariance:
  thickness   sqrt(smallest eigenvalue) on line-like neighbourhoods: how wide a wall is drawn (noise + pose error)
  MME         mean map entropy, 0.5 * ln det(2 pi e Sigma) (Droeschel and Behnke style; lower = sharper)
  doubled     fraction of line-like neighbourhoods whose cross-section is bimodal (two parallel copies of a wall,
              the typical pose-error ghost): along the normal, more than 15 % of points sit beyond 2.5 sigma_noise
              from the median on both sides
  scatter     fraction of query points whose neighbourhood is neither line-like nor a corner (isolated points,
              mixed pixels, moving objects)
``--window`` restricts the scans (e.g. to the ground-truth segments, so a ground-truth-pose map can be compared).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return np.c_[a[:, 0], a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def build_map(d, T, stride, rmax, windows):
    t, ang, bt, R = d["t"], d["angles"], d["beam_time"], d["scans"]
    pts = []
    for i in range(0, len(t), stride):
        if t[i] < T[0, 0] or t[i] + bt[-1] > T[-1, 0]:
            continue
        if windows and not any(a <= t[i] <= b for a, b in windows):
            continue
        r = R[i].astype(float)
        ok = np.isfinite(r) & (r > 0.2) & (r < rmax)
        tq = t[i] + bt[ok]
        x, y, th = (np.interp(tq, T[:, 0], T[:, k]) for k in (1, 2, 3))
        a = th + ang[ok]
        pts.append(np.c_[x + r[ok] * np.cos(a), y + r[ok] * np.sin(a)])
    return np.vstack(pts)


def quality(P, radius, noise, nq=30000, seed=0):
    rng = np.random.default_rng(seed)
    tree = cKDTree(P)
    q = P[rng.choice(len(P), min(nq, len(P)), replace=False)]
    th, ent, dbl, lines, scat, n_ok = [], [], 0, 0, 0, 0
    for p, nb in zip(q, tree.query_ball_point(q, radius), strict=True):
        if len(nb) < 8:
            scat += 1
            continue
        Z = P[nb] - P[nb].mean(0)
        C = Z.T @ Z / len(nb) + 1e-8 * np.eye(2)
        ev, evec = np.linalg.eigh(C)
        n_ok += 1
        ent.append(0.5 * np.log(np.linalg.det(2 * np.pi * np.e * C)))
        if ev[0] < 0.1 * ev[1]:
            lines += 1
            th.append(np.sqrt(ev[0]))
            s = Z @ evec[:, 0]
            med = np.median(s)
            far = 2.5 * noise
            if np.mean(s > med + far) > 0.15 and np.mean(s < med - far) > 0.15:
                dbl += 1
        elif ev[0] > 0.5 * ev[1] and len(nb) < 20:
            scat += 1
    th = np.array(th)
    return {
        "points": len(P),
        "thickness_mm_p50": float(np.median(th) * 1e3),
        "thickness_mm_p90": float(np.percentile(th, 90) * 1e3),
        "MME": float(np.mean(ent)),
        "doubled_pct": 100.0 * dbl / max(lines, 1),
        "scatter_pct": 100.0 * scat / len(q),
        "line_pct": 100.0 * lines / max(n_ok, 1),
    }


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("seq")
    ap.add_argument("runs", nargs="+")
    ap.add_argument(
        "--window",
        default=None,
        help="'gt' = the ground-truth segments, or t0,t1 (s from the start)",
    )
    ap.add_argument("--radius", type=float, default=0.15)
    ap.add_argument("--stride", type=int, default=2)
    ap.add_argument("--rmax", type=float, default=12.0)
    ap.add_argument(
        "--noise",
        type=float,
        default=0.01,
        help="sensor noise for the doubled-wall test (m)",
    )
    a = ap.parse_args()
    seq = Path(a.seq)
    d = np.load(seq / "data.npz")
    windows = None
    if a.window == "gt":
        g = load_tum(seq / "gt.tum")
        cut = np.flatnonzero(np.diff(g[:, 0]) > 1.0)
        starts, ends = np.r_[0, cut + 1], np.r_[cut, len(g) - 1]
        windows = [(g[s, 0], g[e, 0]) for s, e in zip(starts, ends, strict=True)]
    elif a.window:
        t0 = d["t"][0]
        w0, w1 = map(float, a.window.split(","))
        windows = [(t0 + w0, t0 + w1)]
    out = {}
    for r in a.runs:
        f, lab = (r.split(":", 1) + [Path(r).stem])[:2]
        T = load_tum(f)
        out[lab] = quality(
            build_map(d, T, a.stride, a.rmax, windows), a.radius, a.noise
        )
        q = out[lab]
        print(
            f"{lab:28s} thickness p50/p90 {q['thickness_mm_p50']:5.1f}/{q['thickness_mm_p90']:5.1f} mm | MME "
            f"{q['MME']:6.3f} | doubled {q['doubled_pct']:5.1f} % | scatter {q['scatter_pct']:4.1f} % | "
            f"lines {q['line_pct']:4.1f} %",
            flush=True,
        )
    print(json.dumps(out))


if __name__ == "__main__":
    main()
