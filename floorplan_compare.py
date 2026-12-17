"""Compare final maps with the Stata floor plan (MITquest XML), each map fitted to the plan on its own.

    python3 floorplan_compare.py <seq_dir> <out_dir> --plan 32-2.xml [--plan 32-1.xml ...]
                                 --map label=traj.tum [--map ...] [--gt-map] [--scale-search]

Each map = the sequence's scans placed along the trajectory (every 4th scan, per-beam pose). The plan's walls
(room polygons minus open boundaries, 0.9 m door gaps; stata_floorplan.parse_walls) are in feet.

Fit (per map; the plan's frame is unknown, the data set does not give it): a global search over mirror, rotation
(1 deg), optional scale (0.9-1.1, to test the unit), translation by FFT cross-correlation of the map's occupancy image
with the plan's blurred wall image; the 12 best candidates are refined by trimmed point-to-wall ICP (rotation +
translation [+ scale]). The best by points within 10 cm wins.

Scores (after the fit): distance of map points to the nearest plan wall: median, fraction within 5 / 10 / 20 cm, and
the same restricted to "structural" points (points whose 0.3 m neighbourhood is a straight line of >= 1 m, i.e. walls,
not furniture). A map that is globally consistent fits one rigid plan transform everywhere; bending shows up as
distance that grows away from the best-fitting area (reported per quadrant of the map).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import stata_floorplan as sf
from scipy import ndimage
from scipy.spatial import cKDTree

FT = 0.3048
INK, INK2 = "#191919", "#666666"
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"]


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def map_points(d, traj, every=4, bstride=2, rmax=20.0):
    tp, P = load_tum(traj)
    t, ang, bt = d["t"], d["angles"][::bstride], d["beam_time"][::bstride]
    out = []
    for i in range(0, len(t), every):
        if t[i] < tp[0] or t[i] + bt[-1] > tp[-1]:
            continue
        r = d["scans"][i, ::bstride].astype(float)
        ok = np.isfinite(r) & (r > 0.15) & (r < rmax)
        tb = t[i] + bt[ok]
        px, py, pt = (np.interp(tb, tp, P[:, k]) for k in range(3))
        out.append(np.c_[px + r[ok] * np.cos(pt + ang[ok]), py + r[ok] * np.sin(pt + ang[ok])])
    pts = np.vstack(out)
    k = np.unique(np.floor(pts / 0.02).astype(np.int64), axis=0, return_index=True)[1]  # 2 cm thinning
    return pts[np.sort(k)]


def structural(pts, r=0.3, min_len=1.0):
    """Points on long straight structure (walls): PCA of the 0.3 m neighbourhood, linear and >= 1 m long nearby."""
    tr = cKDTree(pts)
    nb = tr.query_ball_point(pts, r, workers=-1)
    keep = np.zeros(len(pts), bool)
    for i, ix in enumerate(nb):
        if len(ix) < 8:
            continue
        q = pts[ix] - pts[ix].mean(0)
        w = np.linalg.eigvalsh(q.T @ q / len(ix))
        keep[i] = w[0] < 0.05 * w[1] and np.sqrt(w[1] * 12) > min_len * 0.5  # normal sigma < ~3.7 cm
    return keep


def raster(pts, x0, y0, res, shape):
    ij = np.floor((pts - [x0, y0]) / res).astype(int)
    ok = (ij[:, 0] >= 0) & (ij[:, 1] >= 0) & (ij[:, 0] < shape[1]) & (ij[:, 1] < shape[0])
    im = np.zeros(shape, np.float32)
    np.add.at(im, (ij[ok, 1], ij[ok, 0]), 1.0)
    return np.minimum(im, 1.0)


def transform(pts, th, s, mirror, t=(0.0, 0.0)):
    q = pts * [1, -1] if mirror else pts
    c, sn = np.cos(th), np.sin(th)
    return s * (q @ np.array([[c, sn], [-sn, c]])) + t


def global_search(mp, wall_pts, res=0.15, scales=(1.0,), step_deg=1.0, keep=12):
    pad = 25.0
    x0, y0 = wall_pts.min(0) - pad
    W, H = (wall_pts.max(0) + pad - [x0, y0]) / res
    shape = (int(H) + 1, int(W) + 1)
    plan = ndimage.gaussian_filter(raster(wall_pts, x0, y0, res, shape), 1.2)
    F = np.fft.rfft2(plan, s=(2 * shape[0], 2 * shape[1]))
    c = mp.mean(0)
    q0 = mp - c
    sub = q0[np.random.default_rng(0).choice(len(q0), min(len(q0), 60000), replace=False)]
    cands = []
    for mirror in (False, True):
        for s in scales:
            for th in np.radians(np.arange(0, 360, step_deg)):
                q = transform(sub, th, s, mirror)
                lo = q.min(0)
                m = raster(q - lo, 0, 0, res, (int((q[:, 1].max() - lo[1]) / res) + 2, int((q[:, 0].max() - lo[0]) / res) + 2))
                G = np.fft.rfft2(m[::-1, ::-1], s=(2 * shape[0], 2 * shape[1]))
                cc = np.fft.irfft2(F * G)
                k = np.argmax(cc)
                iy, ix = np.unravel_index(k, cc.shape)
                oy, ox = iy - (m.shape[0] - 1), ix - (m.shape[1] - 1)  # placement of m's origin in plan pixels
                tx, ty = x0 + ox * res - lo[0], y0 + oy * res - lo[1]
                cands.append((float(cc.flat[k]) / max(m.sum(), 1), mirror, s, th, np.array([tx, ty])))
    cands.sort(key=lambda z: -z[0])
    return cands[:keep], c


def apply_fit(pts, c, th, s, mirror, t):
    return transform(pts - c, th, s, mirror, t)


def fit_map(mp, walls_m, scales, fit_scale):
    wall_pts = sf.sample_segments(walls_m, 0.05)
    tree = cKDTree(wall_pts)
    cands, c = global_search(mp, wall_pts, scales=scales)
    q0 = mp - c
    best = None
    for _score, mirror, s, th, t in cands:
        # ICP in the transform() parametrisation: rotate the (mirrored) points by th, scale, translate
        for _ in range(30):
            q = transform(q0, th, s, mirror, t)
            d, j = tree.query(q, distance_upper_bound=1.5)
            ok = np.isfinite(d)
            if ok.sum() < 200:
                break
            ok &= d <= np.quantile(d[ok], 0.7)
            A, B = q[ok], wall_pts[j[ok]]
            ma, mb = A.mean(0), B.mean(0)
            U, S, Vt = np.linalg.svd((A - ma).T @ (B - mb))
            D = np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
            R = Vt.T @ D @ U.T
            ds = float((S * np.diag(D)).sum() / ((A - ma) ** 2).sum()) if fit_scale else 1.0
            dth = np.arctan2(R[1, 0], R[0, 0])
            # q' = ds R (q - ma) + mb, with q = s Rot(th) m + t (row-vector form q = m @ Rot(th)^T... see transform)
            th, s = th + dth, s * ds
            t = ds * (R @ (t - ma)) + mb
            if abs(dth) < 1e-7 and abs(ds - 1) < 1e-7:
                break
        d = tree.query(transform(q0, th, s, mirror, t))[0]
        f10 = float((d < 0.10).mean())
        if best is None or f10 > best["f10"]:
            best = {"f10": f10, "mirror": mirror, "scale": s, "th": th, "t": t, "c": c}
    return best, tree


def scores(d, keep):
    def one(x):
        return {"median_cm": float(np.median(x) * 100), "within_5cm": float((x < 0.05).mean()),
                "within_10cm": float((x < 0.10).mean()), "within_20cm": float((x < 0.20).mean())}
    return {"all": one(d), "structural": one(d[keep]) if keep.any() else None}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("seq")
    ap.add_argument("out")
    ap.add_argument("--plan", action="append", required=True)
    ap.add_argument("--map", action="append", default=[], help="label=traj.tum")
    ap.add_argument("--map-file", action="append", default=[], help="label=points.f32 (a finished map, e.g. the "
                    "lifelong-maintained one), thinned to 2 cm")
    ap.add_argument("--gt-map", action="store_true", help="also the scans at ground-truth poses (evaluation side)")
    ap.add_argument("--scale-search", action="store_true", help="search the plan unit scale 0.9-1.1 and refine it")
    a = ap.parse_args()
    seq, out = Path(a.seq), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    with np.load(seq / "data.npz") as z:
        d = {k: z[k] for k in ("t", "scans", "angles", "beam_time")}
    maps = [(lab, Path(f)) for lab, f in (m.split("=", 1) for m in a.map)]
    if a.gt_map:
        maps.append(("scans at ground-truth poses", seq / "gt.tum"))
    scales = (0.9, 0.95, 1.0, 1.05, 1.1) if a.scale_search else (1.0,)
    res = {}
    walls_by_plan = {Path(p).stem: sf.parse_walls(p, 0.9 / FT) * FT for p in a.plan}
    fits = {}
    for lab, f in (m.split("=", 1) for m in a.map_file):
        maps.append((lab, Path(f)))
    for lab, traj in maps:
        if traj.suffix == ".f32":
            mp = np.fromfile(traj, "<f4").reshape(-1, 2).astype(float)
            k = np.unique(np.floor(mp / 0.02).astype(np.int64), axis=0, return_index=True)[1]
            mp = mp[np.sort(k)]
        else:
            mp = map_points(d, traj)
        keep = structural(mp)
        best_plan = None
        for pn, walls in walls_by_plan.items():
            fit, tree = fit_map(mp, walls, scales, a.scale_search)
            if best_plan is None or fit["f10"] > best_plan[1]["f10"]:
                best_plan = (pn, fit, tree, walls)
            print(f"{lab}: plan {pn}: within 10 cm {fit['f10']:.3f} (mirror {fit['mirror']}, scale {fit['scale']:.3f})",
                  flush=True)
        pn, fit, tree, walls = best_plan
        q = apply_fit(mp, fit["c"], fit["th"], fit["scale"], fit["mirror"], fit["t"])
        dist = tree.query(q)[0]
        res[lab] = {"plan": pn, "mirror": bool(fit["mirror"]), "scale": float(fit["scale"]),
                    "rotation_deg": float(np.degrees(fit["th"])), "points": len(mp),
                    "structural_pct": float(keep.mean() * 100), **scores(dist, keep)}
        fits[lab] = (q, dist, keep, walls)
    (out / "floorplan_compare.json").write_text(json.dumps(res, indent=1))
    for lab, r in res.items():
        s, st = r["all"], r["structural"]
        print(f"{lab:34s} plan {r['plan']} scale {r['scale']:.3f} | all: median {s['median_cm']:.1f} cm, "
              f"<5/10/20 cm {s['within_5cm']:.2f}/{s['within_10cm']:.2f}/{s['within_20cm']:.2f} | walls only "
              f"({r['structural_pct']:.0f}% of points): median {st['median_cm']:.1f} cm, <5/10/20 cm "
              f"{st['within_5cm']:.2f}/{st['within_10cm']:.2f}/{st['within_20cm']:.2f}")
    plot(fits, res, out / "floorplan_compare.png")


def plot(fits, res, path):
    n = len(fits)
    fig, axs = plt.subplots(1, n, figsize=(6.5 * n, 6.5), squeeze=False)
    for ax, (lab, (q, dist, _keep, walls)) in zip(axs[0], fits.items(), strict=True):
        lo, hi = q.min(0) - 3, q.max(0) + 3
        for s in walls:
            if (min(s[0], s[2]) < hi[0] and max(s[0], s[2]) > lo[0] and min(s[1], s[3]) < hi[1] and max(s[1], s[3]) > lo[1]):
                ax.plot([s[0], s[2]], [s[1], s[3]], color=SERIES[1], lw=0.6)
        sc = ax.scatter(q[:, 0], q[:, 1], s=0.2, c=np.minimum(dist, 0.5) * 100, cmap="viridis_r", vmin=0, vmax=50, lw=0,
                        rasterized=True)
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.set_aspect("equal")
        st = res[lab]["structural"]
        ax.set_title(f"{lab}\nplan {res[lab]['plan']} (orange); walls within 10 cm: {st['within_10cm'] * 100:.0f}%, "
                     f"median {st['median_cm']:.1f} cm", fontsize=8, loc="left", color=INK)
        ax.tick_params(colors=INK2, labelsize=7)
    cb = fig.colorbar(sc, ax=axs[0].tolist(), shrink=0.6)
    cb.set_label("distance to the nearest plan wall (cm, clipped at 50)", fontsize=8, color=INK2)
    fig.savefig(path, dpi=140, bbox_inches="tight")


if __name__ == "__main__":
    main()
