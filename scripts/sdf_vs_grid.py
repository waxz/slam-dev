"""Map representation study: SDF vs occupancy grid vs our voxel lines (map-in-the-loop simulator, exact truth).

    python3 sdf_vs_grid.py <mapsim_dir> <out_dir> [--res 0.025 0.05 0.10] [--scans 300]

Map data, identical for every representation: recording A's scans (realistic sensor noise) placed at their true poses,
so only the representation differs. Representations (same resolution r):
  occ    occupancy grid: hit counts -> hit probability (no extra blur), read by bilinear interpolation (Hector style);
         matching maximises it (residual 1 - M(p))
  tsdf   truncated signed distance field (mu = 4 r, at least 10 cm): every beam updates the cells within mu of its
         return with the signed distance along the beam (positive in front), weighted average; bilinear; matching
         drives the scan points to the zero level (residual = TSDF(p))
  edf    unsigned Euclidean distance to the nearest occupied cell (EDT): residual = EDF(p)
  lines  ours: per voxel (size r), a line / Gaussian fitted to the points of the 5x5 block around it; point-to-line
Tests:
  surface   the representation's surface (occ: occupied cell centres; tsdf: zero crossings, sub-cell; edf: occupied
            cell centres; lines: voxel means) against the true surface (oracle.f32): median / p90 distance
  raycast   ranges rendered at recording B's true per-beam poses (occ / edf: first occupied cell along the beam;
            tsdf: first zero crossing; lines: first block line crossed) against the exact ranges (--exact: the same
            recording with the ideal sensor): median / p90 error
  match     recording B's scans deskewed with the true poses, registered from perturbed starts (5 cm / 1 deg and
            25 cm / 5 deg) by the same Gauss-Newton solver (Huber, 30 iterations, coarse-to-fine not used): final
            error p50 / p90, and success (< 2 cm, < 0.2 deg)
  memory    cells (or voxels) stored, bytes at 4 bytes per value
Ground truth is used to build this test (it is a representation study, not a SLAM run).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

INK, INK2 = "#191919", "#666666"
SERIES = {"occ": "#257de0", "tsdf": "#f47230", "edf": "#00b894", "lines": "#f2a600"}
NAMES = {"occ": "occupancy grid", "tsdf": "TSDF", "edf": "unsigned distance field", "lines": "voxel lines (ours)"}


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def load_rec(rec):
    with np.load(rec / "data.npz") as z:
        d = {k: z[k] for k in ("t", "scans", "angles", "beam_time")}
    tg, G = load_tum(rec / "gt.tum")
    return d, tg, G


def beams(d, tg, G, i, bstride=1, rmax=20.0):
    """Sensor positions, beam directions, ranges of scan i (per-beam true poses)."""
    ang, bt = d["angles"][::bstride], d["beam_time"][::bstride]
    r = d["scans"][i, ::bstride].astype(float)
    tb = d["t"][i] + bt
    px, py, pt = (np.interp(tb, tg, G[:, k]) for k in range(3))
    ok = np.isfinite(r) & (r > 0.15) & (r < rmax)
    return np.c_[px, py][ok], np.c_[np.cos(pt + ang), np.sin(pt + ang)][ok], r[ok]


class Grid:
    def __init__(self, lo, hi, res):
        self.lo, self.res = np.asarray(lo, float), res
        self.shape = (int((hi[1] - lo[1]) / res) + 2, int((hi[0] - lo[0]) / res) + 2)

    def idx(self, p):
        return np.floor((p - self.lo) / self.res).astype(int)

    def bilinear(self, A, p):
        """Value and gradient of grid A (cell-centred) at points p."""
        f = (p - self.lo) / self.res - 0.5
        i0 = np.floor(f).astype(int)
        u = f - i0
        ix = np.clip(i0[:, 0], 0, A.shape[1] - 2)
        iy = np.clip(i0[:, 1], 0, A.shape[0] - 2)
        a, b, c, e = A[iy, ix], A[iy, ix + 1], A[iy + 1, ix], A[iy + 1, ix + 1]
        ux, uy = u[:, 0], u[:, 1]
        v = a * (1 - ux) * (1 - uy) + b * ux * (1 - uy) + c * (1 - ux) * uy + e * ux * uy
        gx = ((b - a) * (1 - uy) + (e - c) * uy) / self.res
        gy = ((c - a) * (1 - ux) + (e - b) * ux) / self.res
        return v, np.c_[gx, gy]


def build(rec_a, res, every=2):
    d, tg, G = rec_a
    allp = []
    for i in range(0, len(d["t"]), every):
        o, u, r = beams(d, tg, G, i)
        allp.append(o + u * r[:, None])
    P = np.vstack(allp)
    grid = Grid(P.min(0) - 2, P.max(0) + 2, res)
    hits = np.zeros(grid.shape, np.float32)
    ij = grid.idx(P)
    np.add.at(hits, (ij[:, 1], ij[:, 0]), 1)
    occ_bin = hits >= 2
    occ = np.minimum(hits / 3.0, 1.0)  # hit probability, no extra blur (Hector: bilinear on the raw grid)
    edf = ndimage.distance_transform_edt(~occ_bin) * res
    edf = np.minimum(edf, 1.0)
    # TSDF: projective, along each beam: within mu of the return the signed distance along the beam, and before
    # that (free space, carving as Voxblox) +mu; weighted average. Without carving, a spike or mixed pixel leaves a
    # zero crossing in free space that no later view overwrites.
    mu = max(4 * res, 0.10)
    nflat = grid.shape[0] * grid.shape[1]
    S = np.zeros(nflat)
    Wt = np.zeros(nflat)
    band = np.arange(-mu, mu + 1e-9, res / 2)
    for i in range(0, len(d["t"]), every):
        o, u, r = beams(d, tg, G, i)
        t = r[:, None] + band[None]
        p = o[:, None, :] + u[:, None, :] * t[:, :, None]
        q = grid.idx(p.reshape(-1, 2))
        f = q[:, 1] * grid.shape[1] + q[:, 0]
        S += np.bincount(f, np.broadcast_to(-band[None], t.shape).reshape(-1), nflat)
        Wt += np.bincount(f, None, nflat)
        if i % (2 * every) == 0:  # carving on every other mapped scan, every 2nd beam (cost)
            o2, u2, r2 = o[::2], u[::2], r[::2]
            nmax = int((r2.max() - mu) / res) + 1
            ts = 0.2 + np.arange(nmax) * res
            ok = ts[None, :] < (r2[:, None] - mu)
            p = o2[:, None, :] + u2[:, None, :] * ts[None, :, None]
            q = grid.idx(p[ok])
            f = q[:, 1] * grid.shape[1] + q[:, 0]
            S += np.bincount(f, None, nflat) * mu
            Wt += np.bincount(f, None, nflat)
    S, Wt = S.reshape(grid.shape), Wt.reshape(grid.shape)
    tsdf = np.where(Wt > 0, S / np.maximum(Wt, 1), mu).astype(np.float32)
    # lines (ours): voxel moments, block fit over 5x5 voxels
    n = hits.astype(np.float64)
    sx, sy, sxx, sxy, syy = (np.zeros(grid.shape) for _ in range(5))
    for arr, v in ((sx, P[:, 0]), (sy, P[:, 1]), (sxx, P[:, 0] ** 2), (sxy, P[:, 0] * P[:, 1]), (syy, P[:, 1] ** 2)):
        np.add.at(arr, (ij[:, 1], ij[:, 0]), v)
    box = lambda A: ndimage.uniform_filter(A, 5, mode="constant") * 25  # noqa: E731
    N, X, Y, XX, XY, YY = box(n), box(sx), box(sy), box(sxx), box(sxy), box(syy)
    with np.errstate(invalid="ignore", divide="ignore"):
        mx, my = X / N, Y / N
        cxx, cxy, cyy = XX / N - mx * mx, XY / N - mx * my, YY / N - my * my
        tr, ds = cxx + cyy, np.sqrt(np.maximum(0.25 * (cxx - cyy) ** 2 + cxy * cxy, 0))
        l0, l1 = 0.5 * tr - ds, 0.5 * tr + ds
        nx, ny = cxy, l0 - cxx
        bad = np.hypot(nx, ny) < 1e-12
        nx, ny = np.where(bad, l0 - cyy, nx), np.where(bad, cxy, ny)
        nn = np.hypot(nx, ny)
        nx, ny = nx / nn, ny / nn
    lines_ok = (N >= 6) & (l0 < 0.5 * l1) & np.isfinite(nx)
    vm = n >= 2  # as the occupancy grid: voxels hit at least twice
    vox_mean = np.c_[(sx / np.maximum(n, 1))[vm], (sy / np.maximum(n, 1))[vm]]
    return {"grid": grid, "P": P, "hits": hits, "occ_bin": occ_bin, "occ": occ.astype(np.float32), "edf": edf.astype(np.float32),
            "tsdf": tsdf, "mu": mu, "lines": (mx, my, nx, ny, lines_ok), "vox_mean": vox_mean, "Wt": Wt}


def surface_points(M, rep):
    g = M["grid"]
    if rep in ("occ", "edf"):
        iy, ix = np.nonzero(M["occ_bin"])
        return g.lo + (np.c_[ix, iy] + 0.5) * g.res
    if rep == "lines":
        return M["vox_mean"]
    # tsdf zero crossings between horizontally / vertically adjacent observed cells (linear interpolation)
    T, W = M["tsdf"], M["Wt"] > 0
    out = []
    for axis in (0, 1):
        a, b = (T[:, :-1], T[:, 1:]) if axis == 1 else (T[:-1, :], T[1:, :])
        wa, wb = (W[:, :-1], W[:, 1:]) if axis == 1 else (W[:-1, :], W[1:, :])
        z = (a > 0) & (b <= 0) | (a <= 0) & (b > 0)
        z &= wa & wb & (np.abs(a - b) < 1.5 * g.res)  # a real surface: |grad| ~ 1, so adjacent values differ <= res
        iy, ix = np.nonzero(z)
        f = a[iy, ix] / (a[iy, ix] - b[iy, ix])
        cx, cy = ix + 0.5 + (f if axis == 1 else 0), iy + 0.5 + (f if axis == 0 else 0)
        out.append(g.lo + np.c_[cx, cy] * g.res)
    return np.vstack(out)


def raycast(M, rep, o, u, rmax=20.0):
    g = M["grid"]
    step = g.res / 4
    ts = np.arange(0.2, rmax, step)
    out = np.full(len(o), np.inf)
    for s0 in range(0, len(o), 400):
        sl = slice(s0, s0 + 400)
        p = o[sl, None, :] + u[sl, None, :] * ts[None, :, None]
        q = g.idx(p.reshape(-1, 2))
        q[:, 0] = np.clip(q[:, 0], 0, g.shape[1] - 1)
        q[:, 1] = np.clip(q[:, 1], 0, g.shape[0] - 1)
        if rep in ("occ", "edf"):
            hit = M["occ_bin"][q[:, 1], q[:, 0]].reshape(-1, len(ts))
            k = np.argmax(hit, 1)
            ok = hit[np.arange(len(k)), k]
            r = ts[k] - step / 2
        elif rep == "tsdf":
            v, _ = g.bilinear(M["tsdf"], p.reshape(-1, 2))
            w = M["Wt"][q[:, 1], q[:, 0]].reshape(-1, len(ts)) > 0
            v = v.reshape(-1, len(ts))
            cross = (v[:, :-1] > 0) & (v[:, 1:] <= 0) & w[:, :-1] & w[:, 1:]
            k = np.argmax(cross, 1)
            ok = cross[np.arange(len(k)), k]
            a, b = v[np.arange(len(k)), k], v[np.arange(len(k)), k + 1]
            r = ts[k] + step * a / np.where(a - b == 0, 1, a - b)
        else:
            mx, my, nx, ny, lok = M["lines"]
            L = lok[q[:, 1], q[:, 0]].reshape(-1, len(ts))
            px, py = p[..., 0].reshape(-1), p[..., 1].reshape(-1)
            sd = (nx[q[:, 1], q[:, 0]] * (px - mx[q[:, 1], q[:, 0]]) + ny[q[:, 1], q[:, 0]] * (py - my[q[:, 1], q[:, 0]]))
            sd = np.where(L.reshape(-1), sd, np.nan).reshape(-1, len(ts))
            occ = M["occ_bin"][q[:, 1], q[:, 0]].reshape(-1, len(ts))
            cross = (np.sign(sd[:, :-1]) != np.sign(sd[:, 1:])) & np.isfinite(sd[:, :-1]) & np.isfinite(sd[:, 1:]) & (occ[:, :-1] | occ[:, 1:])
            k = np.argmax(cross, 1)
            ok = cross[np.arange(len(k)), k]
            a, b = sd[np.arange(len(k)), k], sd[np.arange(len(k)), k + 1]
            r = ts[k] + step * a / np.where(a - b == 0, 1, a - b)
        out[sl] = np.where(ok, r, np.inf)
    return out


def residuals(M, rep, p):
    """Residual and its gradient w.r.t. the point, per point (nan = no information)."""
    g = M["grid"]
    if rep == "occ":
        v, gr = g.bilinear(M["occ"], p)
        return 1.0 - v, -gr
    if rep == "edf":
        return g.bilinear(M["edf"], p)
    if rep == "tsdf":
        v, gr = g.bilinear(M["tsdf"], p)
        q = g.idx(p)
        ok = (q[:, 0] >= 0) & (q[:, 1] >= 0) & (q[:, 0] < g.shape[1]) & (q[:, 1] < g.shape[0])
        q = np.clip(q, 0, [g.shape[1] - 1, g.shape[0] - 1])
        ok &= M["Wt"][q[:, 1], q[:, 0]] > 0
        return np.where(ok, v, np.nan), gr
    mx, my, nx, ny, lok = M["lines"]
    q = np.clip(g.idx(p), 0, [g.shape[1] - 1, g.shape[0] - 1])
    a, b = q[:, 1], q[:, 0]
    ok = lok[a, b]
    r = nx[a, b] * (p[:, 0] - mx[a, b]) + ny[a, b] * (p[:, 1] - my[a, b])
    return np.where(ok, r, np.nan), np.c_[nx[a, b], ny[a, b]]


def register(M, rep, local, x0, iters=30, huber=None):
    """Gauss-Newton on (x, y, th): points `local` (scan frame) -> world."""
    x = np.array(x0, float)
    hub = huber if huber is not None else (0.3 if rep == "occ" else 0.05)
    for _ in range(iters):
        c, s = np.cos(x[2]), np.sin(x[2])
        p = local @ np.array([[c, s], [-s, c]]) + x[:2]
        r, gr = residuals(M, rep, p)
        ok = np.isfinite(r) & np.all(np.isfinite(gr), 1)
        if ok.sum() < 20:
            break
        r, gr, lp = r[ok], gr[ok], local[ok]
        dpdth = np.c_[-s * lp[:, 0] - c * lp[:, 1], c * lp[:, 0] - s * lp[:, 1]]
        J = np.c_[gr, (gr * dpdth).sum(1)]
        w = np.where(np.abs(r) <= hub, 1.0, hub / np.maximum(np.abs(r), 1e-12))
        H = (J * w[:, None]).T @ J + 1e-9 * np.eye(3)
        dx = -np.linalg.solve(H, (J * w[:, None]).T @ r)
        x += dx
        if np.abs(dx[:2]).max() < 1e-5 and abs(dx[2]) < 1e-6:
            break
    return x


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mapsim")
    ap.add_argument("out")
    ap.add_argument("--res", type=float, nargs="+", default=[0.025, 0.05, 0.10])
    ap.add_argument("--scans", type=int, default=300)
    ap.add_argument("--exact", help="recording B with the ideal sensor (map_sim.py --ideal-sensor, same seed): exact "
                    "ranges for the ray-cast test")
    a = ap.parse_args()
    M0, out = Path(a.mapsim), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rec_a, rec_b = load_rec(M0 / "rec1"), load_rec(M0 / "rec2")
    truth = cKDTree(np.fromfile(M0 / "rec1" / "oracle.f32", "<f4").reshape(-1, 2))
    db, tgb, Gb = rec_b
    rec_x = load_rec(Path(a.exact)) if a.exact else rec_b
    rng = np.random.default_rng(0)
    test = np.sort(rng.choice(np.arange(20, len(db["t"]) - 20), a.scans, replace=False))
    res_all = {}
    for res in a.res:
        M = build(rec_a, res)
        g = M["grid"]
        for rep in ("occ", "tsdf", "edf", "lines"):
            R = {}
            sp = surface_points(M, rep)
            ds = truth.query(sp)[0]
            R["surface_cm_p50_p90"] = [float(np.percentile(ds, 50) * 100), float(np.percentile(ds, 90) * 100)]
            # raycast at true poses of B (60 scans) against the exact ranges (--exact) or the measured ones
            errs = []
            for i in test[:60]:
                o, u, r = beams(*rec_x, i, bstride=4)
                rc = raycast(M, rep, o, u)
                errs.append(rc - r)
            e = np.concatenate(errs)
            e = e[np.isfinite(e)]
            R["raycast_err_cm_p50_p90"] = [float(np.percentile(np.abs(e), 50) * 100),
                                                        float(np.percentile(np.abs(e), 90) * 100)]
            for name, (dt_, dr_) in (("small", (0.05, np.radians(1))), ("large", (0.25, np.radians(5)))):
                fe = []
                for i in test:
                    o, u, r = beams(db, tgb, Gb, i, bstride=2)
                    t0 = np.interp(db["t"][i], tgb, Gb[:, 0]), np.interp(db["t"][i], tgb, Gb[:, 1]), np.interp(db["t"][i], tgb, Gb[:, 2])
                    xt = np.array(t0)
                    c, s = np.cos(xt[2]), np.sin(xt[2])
                    W = o + u * r[:, None]  # world points (deskewed with the truth)
                    local = (W - xt[:2]) @ np.array([[c, -s], [s, c]])
                    ang = rng.uniform(0, 2 * np.pi)
                    x0 = xt + np.array([dt_ * np.cos(ang), dt_ * np.sin(ang), dr_ * rng.choice([-1, 1])])
                    xe = register(M, rep, local, x0)
                    fe.append([np.hypot(*(xe[:2] - xt[:2])), abs((xe[2] - xt[2] + np.pi) % (2 * np.pi) - np.pi)])
                fe = np.array(fe)
                R[f"match_{name}_cm_p50_p90"] = [float(np.percentile(fe[:, 0], 50) * 100), float(np.percentile(fe[:, 0], 90) * 100)]
                R[f"match_{name}_success_pct"] = float(np.mean((fe[:, 0] < 0.02) & (fe[:, 1] < np.radians(0.2))) * 100)
            cells = int(M["Wt"].astype(bool).sum()) if rep == "tsdf" else (int((M["hits"] > 0).sum()) if rep != "lines" else int(M["lines"][4].sum()))
            per = {"occ": 1, "edf": 1, "tsdf": 2, "lines": 4}[rep]  # values per cell: p | d | d,w | mean x,y + normal
            R["stored_cells"] = cells
            R["memory_kb_dense_grid"] = float(g.shape[0] * g.shape[1] * 4 * per / 1024)
            R["memory_kb_sparse"] = float(cells * 4 * per / 1024)
            res_all[f"{rep}@{res * 100:g}cm"] = R
            print(f"{NAMES[rep]:24s} {res * 100:4.1f} cm | surface {R['surface_cm_p50_p90'][0]:5.2f}/{R['surface_cm_p50_p90'][1]:5.2f} cm"
                  f" | raycast {R['raycast_err_cm_p50_p90'][0]:5.2f}/{R['raycast_err_cm_p50_p90'][1]:6.2f} cm"
                  f" | match 5cm/1deg {R['match_small_cm_p50_p90'][0]:5.2f}/{R['match_small_cm_p50_p90'][1]:6.2f} cm ok {R['match_small_success_pct']:3.0f}%"
                  f" | 25cm/5deg {R['match_large_cm_p50_p90'][0]:5.2f}/{R['match_large_cm_p50_p90'][1]:6.2f} cm ok {R['match_large_success_pct']:3.0f}%"
                  f" | {R['memory_kb_sparse']:.0f} kB sparse", flush=True)
    (out / "sdf_vs_grid.json").write_text(json.dumps(res_all, indent=1))
    plot(res_all, a.res, out / "sdf_vs_grid.png")


def plot(R, resl, path):
    fig, axs = plt.subplots(1, 4, figsize=(17, 4))
    metrics = [("surface_cm_p50_p90", "surface error p50 (cm)"), ("raycast_err_cm_p50_p90", "ray-cast range error p50 (cm)"),
               ("match_small_cm_p50_p90", "match error p50, 5 cm / 1 deg start (cm)"), ("match_large_success_pct", "match success, 25 cm / 5 deg start (%)")]
    x = np.array(resl) * 100
    for ax, (m, lab) in zip(axs, metrics, strict=True):
        for rep in ("occ", "tsdf", "edf", "lines"):
            y = [R[f"{rep}@{r * 100:g}cm"][m] for r in resl]
            y = [v[0] if isinstance(v, list) else v for v in y]
            ax.plot(x, y, "o--" if rep == "edf" else "o-", color=SERIES[rep], lw=1.5, ms=5, label=NAMES[rep])
        ax.set_xlabel("cell / voxel size (cm)", fontsize=8, color=INK2)
        ax.set_title(lab, fontsize=9, loc="left", color=INK)
        ax.grid(True, color="#e6e6e6", lw=0.6)
        ax.tick_params(colors=INK2, labelsize=7)
    axs[0].legend(fontsize=7, frameon=False, title="occupancy grid = distance field\nin the first two panels (same cells)",
                  title_fontsize=6)
    fig.tight_layout()
    fig.savefig(path, dpi=140)


if __name__ == "__main__":
    main()
