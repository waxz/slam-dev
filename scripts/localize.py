"""Localize a recording against a prior map (a point-cloud map or an occupancy grid) with one of four localizers.

    python3 localize.py <scans_odom_imu_bt.bin> <map> <out.tum> --method ours|gicp|icp|amcl
                        (--init X Y YAW_DEG | --init-tum ref.tum) [--gt gt.tum] [--every 1] [--threads 4]

<map>   a map_export.py output directory (map.pcd for the point-cloud methods, map.yaml + map.pgm for amcl), or one
        file: .pcd, .f32 (float32 x y pairs, map frame), .yaml (map_server grid)
--init  the start pose in the map frame (as AMCL's initial pose); --init-tum takes the first pose of a trajectory

Methods
  ours  our continuous-time scan-to-map matcher in localization mode (`ct_frontend --loc-map`): a frozen voxel map
        (GICP-style voxel covariances), the odometry prior, per-beam deskew. The point map is read as is
  gicp  small_gicp (Koide, 2024) GICP of every scan against the point map, started from the odometry prediction,
        0.3 m correspondences; a poor fit (share of points within 10 cm of the map < 0.6)
        is retried from heading seeds +-5 ... 30 deg (odometry heading errors in fast turns), the best fit kept.
        The 2-D points are extruded to three layers (z = 0, +-1.5 x the point spacing) so that walls are planes with
        horizontal normals; the 3-D result is projected to (x, y, yaw). A scan whose best fit stays under --min-fit
        keeps the prediction (counted as lost). In a corridor (the match's translation information weak / strong
        < --degen-ratio, 0.02) the position along the weak direction comes from the odometry: GICP has no motion
        prior and slid 5.7 m along an aces corridor without it (40 cm with it). Per scan (fit, lost, rescued,
        degeneracy, remapped, time): <out.tum>.scans.npz
  icp   the same with small_gicp's point-to-plane ICP, coarse to fine (1 m then 0.3 m correspondences)
  amcl  Monte Carlo localization on the occupancy grid: the algorithm of ROS AMCL / nav2_amcl, reimplemented without
        ROS with nav2's default parameters: differential odometry motion model (alpha1-4 = 0.2), likelihood-field
        sensor model with AMCL's p += pz^3 combination (sigma_hit 0.2, z_hit 0.5, z_rand 0.5, max distance 2 m,
        60 beams), KLD-adaptive particle count (500-2000, err 0.05, z 0.99), low-variance resampling, filter updates
        after 0.25 m / 0.2 rad of motion; between updates the pose follows the odometry. Recovery (alpha_slow/fast)
        off, as nav2's default. Pose = the weighted mean of the best cluster (0.5 m / 10 deg bins, as pf_kdtree)

Output: <out.tum> (the laser pose per scan, map frame) and <out.tum>.json (method, timing per scan, lost scans and,
with --gt, eval_loc.score: global / rigid-aligned / relative error against the ground truth).
--progress FILE: JSON lines while it runs (the viewer's Loc tab): pose, scan and AMCL's particles about 400 times per
run; for ours ct_frontend's --events stream.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
FRONTEND = HERE.parent / "cpp_frontend" / "build" / "ct_frontend"


# ---- input ----------------------------------------------------------------------------------------------------------
def read_scans(path):
    """The SLAM input file (run_cpp.export): stamps, beam angles and times, ranges, odometry (laser pose, relative to
    the first reading)."""
    with open(path, "rb") as f:
        n, nb = (int(v) for v in np.fromfile(f, "<i4", 2))
        np.fromfile(f, "<f8", 1)  # scan period
        t = np.fromfile(f, "<f8", n)
        ang = np.fromfile(f, "<f8", nb)
        bt = np.fromfile(f, "<f8", nb)
        scans = np.fromfile(f, "<f4", n * nb).reshape(n, nb)
        odom = np.fromfile(f, "<f8", n * 3).reshape(n, 3)
    return {"t": t, "angles": ang, "beam_time": bt, "scans": scans, "odom": odom}


def read_pcd(path):
    """x y (z) float32 from a PCD (binary or ascii)."""
    raw = Path(path).read_bytes()
    head_end = raw.index(b"DATA ") + raw[raw.index(b"DATA ") :].index(b"\n") + 1
    head = raw[:head_end].decode()
    fields = next(ln.split()[1:] for ln in head.splitlines() if ln.startswith("FIELDS"))
    npts = int(next(ln.split()[1] for ln in head.splitlines() if ln.startswith("POINTS")))
    if "DATA binary" in head:
        a = np.frombuffer(raw, "<f4", npts * len(fields), head_end).reshape(npts, len(fields))
    else:
        a = np.loadtxt(raw[head_end:].decode().splitlines(), ndmin=2)
    return a[:, [fields.index("x"), fields.index("y")]].astype(float)


def read_grid(yaml_path):
    """map_server grid: occupied mask (row 0 = bottom), resolution, origin (x, y)."""
    meta = {}
    for ln in Path(yaml_path).read_text().splitlines():
        if ":" in ln:
            k, v = ln.split(":", 1)
            meta[k.strip()] = v.strip()
    img_path = Path(yaml_path).parent / meta["image"]
    raw = img_path.read_bytes()
    tok, pos = [], 0
    while len(tok) < 4:  # P5 width height maxval (comments allowed)
        while raw[pos : pos + 1].isspace():
            pos += 1
        if raw[pos : pos + 1] == b"#":
            pos = raw.index(b"\n", pos) + 1
            continue
        end = pos
        while not raw[end : end + 1].isspace():
            end += 1
        tok.append(raw[pos:end].decode())
        pos = end
    pos += 1
    w, h = int(tok[1]), int(tok[2])
    img = np.frombuffer(raw, np.uint8, w * h, pos).reshape(h, w)
    occ_th = float(meta.get("occupied_thresh", 0.65))
    negate = int(meta.get("negate", 0))
    p = img / 255.0 if negate else (255 - img.astype(float)) / 255.0
    origin = [float(v) for v in meta["origin"].strip("[]").split(",")]
    return {"occ": np.flipud(p > occ_th), "res": float(meta["resolution"]), "origin": origin[:2]}


def resolve_map(m, kind):
    m = Path(m)
    if m.is_dir():
        return m / ("map.yaml" if kind == "grid" else "map.pcd")
    return m


def load_points(path):
    path = Path(path)
    if path.suffix == ".f32":
        return np.fromfile(path, "<f4").reshape(-1, 2).astype(float)
    return read_pcd(path)


# ---- SE(2) ----------------------------------------------------------------------------------------------------------
def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])])


def between(a, b):
    """a^-1 b."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])


def write_tum(path, t, P):
    with open(path, "w") as f:
        f.writelines(
            f"{ti:.6f} {x:.6f} {y:.6f} 0 0 0 {math.sin(th / 2):.12f} {math.cos(th / 2):.12f}\n"
            for ti, (x, y, th) in zip(t, P, strict=True)
        )


def scan_points(d, i, max_range):
    r = d["scans"][i].astype(float)
    ok = np.isfinite(r) & (r > 0.05) & (r < max_range)
    a = d["angles"][ok]
    return np.c_[r[ok] * np.cos(a), r[ok] * np.sin(a)], ok


class Progress:
    """--progress FILE: JSON lines for a live viewer, about 400 per run: k (index), n, t, pose [x, y, yaw], path (every
    pose since the previous line, cm, flattened x y: the live trajectory at full resolution), the scan in the map frame
    (every 4th point, cm, flattened x y) and, for amcl, the particles (up to 300; cm, flattened x y). The last line is
    {"done": true}."""

    def __init__(self, path, n):
        self.f = open(path, "w") if path else None  # noqa: SIM115  closed by done()
        self.n, self.step = n, max(1, n // 400)
        self.path: list[int] = []

    def __call__(self, k, t, pose, X=None, S=None):
        if self.f is None:
            return
        self.path += [round(100 * float(pose[0])), round(100 * float(pose[1]))]
        if k % self.step and k != self.n - 1:
            return
        rec = {
            "k": int(k),
            "n": int(self.n),
            "t": float(t),
            "pose": [round(float(v), 4) for v in pose],
            "path": self.path,
        }
        self.path = []
        if X is not None and len(X):
            c, s = math.cos(pose[2]), math.sin(pose[2])
            W = X[::4]
            W = np.c_[pose[0] + c * W[:, 0] - s * W[:, 1], pose[1] + s * W[:, 0] + c * W[:, 1]]
            rec["scan"] = np.round(W * 100).astype(int).ravel().tolist()
        if S is not None and len(S):
            rec["parts"] = np.round(S[:: max(1, len(S) // 300), :2] * 100).astype(int).ravel().tolist()
        self.f.write(json.dumps(rec) + "\n")
        self.f.flush()

    def done(self, info=None):
        if self.f is not None:
            self.f.write(json.dumps({"done": True, **(info or {})}) + "\n")
            self.f.close()
            self.f = None


# ---- ours: ct_frontend --loc-map ------------------------------------------------------------------------------------
def run_ours(scans_bin, map_path, out, init, extra):
    map_path = Path(map_path)
    with tempfile.TemporaryDirectory() as td:
        if map_path.suffix != ".f32":  # the frontend reads float32 x y pairs
            f32 = Path(td) / "map.f32"
            load_points(map_path).astype("<f4").tofile(f32)
            map_path = f32
        cmd = [
            str(FRONTEND),
            str(scans_bin),
            str(out),
            "--loc-map",
            str(map_path),
            "--loc-init",
            *(f"{v:.9f}" for v in init),
            "--cov-out",
            str(out) + ".cov",
            *extra,
        ]
        t0 = time.perf_counter()
        r = subprocess.run(cmd, check=False, capture_output=True, text=True)
        el = time.perf_counter() - t0
    if r.returncode != 0:
        sys.exit(f"ct_frontend failed ({r.returncode}):\n{r.stderr[-2000:]}")
    return {"wall_s": el, "cmd": " ".join(cmd)}


# ---- gicp / icp: small_gicp ------------------------------------------------------------------------------------------
def extrude(X):
    """Three layers z = -dz, 0, +dz with dz = 1.5 x the median point spacing: a point's 20 nearest neighbours then
    span the layers, so the estimated surface is the vertical plane through the wall. With layers much farther apart
    than the spacing the neighbours are collinear and the normal can point along z (point-to-plane ICP diverged on a
    2 cm map with dz = 0.2 m)."""
    from scipy.spatial import cKDTree

    dz = 0.05
    if len(X) > 2:
        dd, _ = cKDTree(X).query(X[:: max(1, len(X) // 2000)], k=2)
        dz = max(0.01, 1.5 * float(np.median(dd[:, 1])))
    return np.vstack([np.c_[X, np.full(len(X), z)] for z in (-dz, 0.0, dz)])


RESCUE_YAW_DEG = (5, -5, 10, -10, 15, -15, 20, -20, 30, -30)


def run_small_gicp(
    d,
    map_path,
    init,
    reg,
    every,
    threads,
    max_range,
    max_corr,
    min_fit,
    progress=None,
    rescue_fit=0.6,
    fit_tol=0.1,
    scan_log=None,
    coarse_corr=None,
    degen_ratio=None,
):
    """Scan-to-map registration of every scan from the odometry prediction: for point-to-plane ICP coarse
    (correspondences within max(1 m, 2 x max_corr)) then fine (max_corr); GICP fine only. Each result is judged by
    its fit, the share of the scan's points
    within fit_tol of a map point. Below rescue_fit the scan is registered again from heading seeds around the
    prediction (+-5 ... 30 deg: odometry heading errors in fast turns, as aces' spins) and the best fit is kept; below
    min_fit the scan keeps the prediction (lost)."""
    import small_gicp
    from scipy.spatial import cKDTree

    M = load_points(map_path)
    target = small_gicp.PointCloud(extrude(M))
    ttree = small_gicp.KdTree(target, num_threads=threads)
    small_gicp.estimate_normals_covariances(target, ttree, num_neighbors=20, num_threads=threads)
    mtree = cKDTree(M)
    # point-to-plane ICP: coarse then fine; GICP: fine only (with correspondences up to 1 m its per-point covariances
    # pulled it into wrong minima on aces: 30 % of scans > 0.3 m off against 0.4 % with one 0.3 m stage)
    if coarse_corr is None:
        coarse_corr = max(1.0, 2 * max_corr) if reg == "PLANE_ICP" else max_corr
    coarse = coarse_corr

    def fit(pose, X):
        c, s_ = math.cos(pose[2]), math.sin(pose[2])
        W = np.c_[pose[0] + c * X[:, 0] - s_ * X[:, 1], pose[1] + s_ * X[:, 0] + c * X[:, 1]]
        dd, _ = mtree.query(W, distance_upper_bound=fit_tol)
        return float(np.mean(np.isfinite(dd)))

    last_H = [np.eye(6)]

    def register(src, seed):
        T = np.eye(4)
        c, s_ = math.cos(seed[2]), math.sin(seed[2])
        T[:2, :2] = [[c, -s_], [s_, c]]
        T[:2, 3] = seed[:2]
        for corr in (coarse, max_corr) if coarse > max_corr else (max_corr,):
            r = small_gicp.align(
                target,
                src,
                ttree,
                T,
                registration_type=reg,
                max_correspondence_distance=corr,
                num_threads=threads,
                max_iterations=30,
            )
            T = r.T_target_source
        last_H[0] = np.asarray(r.H)
        return np.array([T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0])])

    def degeneracy(pose):
        """The match's translation information (small_gicp's H, tangent [rx ry rz tx ty tz], body frame): the ratio
        of its eigenvalues (1: a corner, near 0: a corridor) and the weak direction in the map frame."""
        Ht = last_H[0][3:5, 3:5]
        ev, V = np.linalg.eigh(0.5 * (Ht + Ht.T))
        ratio = float(max(ev[0], 0.0) / max(ev[1], 1e-12))
        c, s_ = math.cos(pose[2]), math.sin(pose[2])
        v = V[:, 0]
        return ratio, np.array([c * v[0] - s_ * v[1], s_ * v[0] + c * v[1]])

    n = len(d["t"])
    idx = np.arange(0, n, every)
    P = np.zeros((len(idx), 3))
    lost = np.zeros(len(idx), bool)
    rescued = np.zeros(len(idx), bool)
    remapped = np.zeros(len(idx), bool)
    ratios = np.ones(len(idx))
    fits = np.zeros(len(idx))
    ms = np.zeros(len(idx))
    pose, od_prev = np.asarray(init, float), d["odom"][idx[0]]
    for k, i in enumerate(idx):
        pred = compose(pose, between(od_prev, d["odom"][i]))
        od_prev = d["odom"][i]
        X, _ = scan_points(d, i, max_range)
        t0 = time.perf_counter()
        if len(X) < 10:
            pose, lost[k] = pred, True
        else:
            src = small_gicp.PointCloud(extrude(X))
            stree = small_gicp.KdTree(src, num_threads=threads)
            small_gicp.estimate_normals_covariances(src, stree, num_neighbors=20, num_threads=threads)
            best = register(src, pred)
            f = fit(best, X)
            if f < rescue_fit or (d.get("odom_flags") is not None and d["odom_flags"][i]):  # also a doubtful increment
                for dy in RESCUE_YAW_DEG:
                    q = register(src, np.array([pred[0], pred[1], pred[2] + math.radians(dy)]))
                    fq = fit(q, X)
                    if fq > f + 0.02:
                        best, f, rescued[k] = q, fq, True
            fits[k] = f
            ratios[k], wdir = degeneracy(best)
            if f < min_fit:
                pose, lost[k] = pred, True
            else:
                pose = best
                if degen_ratio and ratios[k] < degen_ratio:  # a corridor: along it the odometry decides
                    dxy = pose[:2] - pred[:2]
                    pose = np.r_[pose[:2] - (dxy @ wdir) * wdir, pose[2]]
                    remapped[k] = True
        ms[k] = 1000 * (time.perf_counter() - t0)
        P[k] = pose
        if progress:
            progress(k, d["t"][i], pose, X)
    if scan_log:  # per scan: stamp, fit, lost, rescued, time (the viewer colours the trajectory with it)
        np.savez_compressed(
            scan_log, t=d["t"][idx], fit=fits, lost=lost, rescued=rescued, ms=ms, degen=ratios, remapped=remapped
        )
    return (
        idx,
        P,
        {
            "lost": int(lost.sum()),
            "rescued": int(rescued.sum()),
            "remapped": int(remapped.sum()),
            "fit_p50": float(np.median(fits)),
            "fit_p05": float(np.percentile(fits, 5)),
            "ms_p50": float(np.median(ms)),
            "ms_p99": float(np.percentile(ms, 99)),
            "map_points": len(M),
        },
    )


# ---- amcl: Monte Carlo localization on the grid (nav2_amcl's algorithm, no ROS) --------------------------------------
NAV2 = {
    "alpha": (0.2, 0.2, 0.2, 0.2),
    "min_particles": 500,
    "max_particles": 2000,
    "pf_err": 0.05,
    "pf_z": 0.99,
    "sigma_hit": 0.2,
    "z_hit": 0.5,
    "z_rand": 0.5,
    "max_dist": 2.0,
    "max_beams": 60,
    "laser_max_range": 100.0,
    "update_min_d": 0.25,
    "update_min_a": 0.2,
    "init_cov": (0.5**2, 0.5**2, (math.pi / 12) ** 2),
}


class LikelihoodField:
    """Distance from every cell to the nearest occupied cell (clipped at max_dist); off the map = max_dist."""

    def __init__(self, grid, max_dist):
        from scipy.ndimage import distance_transform_edt

        self.res, self.org = grid["res"], np.asarray(grid["origin"], float)
        self.dist = np.minimum(distance_transform_edt(~grid["occ"]) * self.res, max_dist)
        self.max_dist = max_dist

    def __call__(self, X, Y):
        u = np.floor((X - self.org[0]) / self.res).astype(np.int64)
        v = np.floor((Y - self.org[1]) / self.res).astype(np.int64)
        h, w = self.dist.shape
        ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        out = np.full(X.shape, self.max_dist)
        out[ok] = self.dist[v[ok], u[ok]]
        return out


def kld_limit(k, err, z, nmin, nmax):
    if k <= 1:
        return nmax
    a = 2.0 / (9.0 * (k - 1))
    return int(min(nmax, max(nmin, math.ceil((k - 1) / (2 * err) * (1 - a + math.sqrt(a) * z) ** 3))))


def bins(S):
    return np.c_[np.floor(S[:, 0] / 0.5), np.floor(S[:, 1] / 0.5), np.floor(S[:, 2] / math.radians(10))].astype(
        np.int64
    )


class AMCL:
    def __init__(self, grid, init, p, rng):
        self.p, self.rng = p, rng
        self.field = LikelihoodField(grid, p["max_dist"])
        n = p["max_particles"]
        sd = np.sqrt(p["init_cov"])
        self.S = np.c_[
            init[0] + rng.normal(0, sd[0], n),
            init[1] + rng.normal(0, sd[1], n),
            wrap(init[2] + rng.normal(0, sd[2], n)),
        ]
        self.w = np.full(n, 1.0 / n)
        from scipy.stats import norm

        self.zq = float(norm.ppf(p["pf_z"]))

    def motion(self, old, new):
        """nav2 DifferentialMotionModel: sample rot1, trans, rot2 with alpha1-4."""
        a1, a2, a3, a4 = self.p["alpha"]
        dx, dy = new[0] - old[0], new[1] - old[1]
        trans = math.hypot(dx, dy)
        rot1 = 0.0 if trans < 0.01 else wrap(math.atan2(dy, dx) - old[2])
        rot2 = wrap(wrap(new[2] - old[2]) - rot1)
        n1 = min(abs(wrap(rot1)), abs(wrap(rot1 - math.pi)))
        n2 = min(abs(wrap(rot2)), abs(wrap(rot2 - math.pi)))
        N, r = len(self.S), self.rng
        r1 = rot1 - r.normal(0, math.sqrt(a1 * n1**2 + a2 * trans**2), N)
        tr = trans - r.normal(0, math.sqrt(a3 * trans**2 + a4 * n1**2 + a4 * n2**2), N)
        r2 = rot2 - r.normal(0, math.sqrt(a1 * n2**2 + a2 * trans**2), N)
        th = self.S[:, 2]
        self.S[:, 0] += tr * np.cos(th + r1)
        self.S[:, 1] += tr * np.sin(th + r1)
        self.S[:, 2] = wrap(th + r1 + r2)

    def sensor(self, rng_, ang):
        p = self.p
        ok = np.isfinite(rng_) & (rng_ > 0.05) & (rng_ < p["laser_max_range"])
        sel = np.unique(np.round(np.linspace(0, len(rng_) - 1, p["max_beams"])).astype(int))
        sel = sel[ok[sel]]
        r, a = rng_[sel].astype(float), ang[sel]
        S = self.S
        c, s = np.cos(S[:, 2:3] + a), np.sin(S[:, 2:3] + a)
        d = self.field(S[:, 0:1] + r * c, S[:, 1:2] + r * s)
        pz = p["z_hit"] * np.exp(-(d**2) / (2 * p["sigma_hit"] ** 2)) + p["z_rand"] / p["laser_max_range"]
        self.w = self.w * (1.0 + np.sum(pz**3, axis=1))
        self.w /= self.w.sum()

    def resample(self):
        """Low-variance resampling, KLD-adaptive size: draw in random order until n >= kld(k(n))."""
        p, N = self.p, self.p["max_particles"]
        u = (self.rng.random() + np.arange(N)) / N
        cand = self.S[np.minimum(np.searchsorted(np.cumsum(self.w), u), len(self.w) - 1)]
        cand = cand[self.rng.permutation(N)]
        _, first = np.unique(bins(cand), axis=0, return_index=True)
        k_of_n = np.cumsum(np.isin(np.arange(N), first))
        n = N
        for m in range(p["min_particles"], N + 1, 10):
            if m >= kld_limit(int(k_of_n[m - 1]), p["pf_err"], self.zq, p["min_particles"], N):
                n = m
                break
        self.S, self.w = cand[:n].copy(), np.full(n, 1.0 / n)

    def estimate(self):
        """Weighted mean of the heaviest cluster (connected 0.5 m / 10 deg bins, as pf_kdtree)."""
        B = bins(self.S)
        keys, inv = np.unique(B, axis=0, return_inverse=True)
        inv = inv.ravel()
        wb = np.bincount(inv, self.w)
        lut = {tuple(k): j for j, k in enumerate(keys)}
        label = -np.ones(len(keys), int)
        best, best_w = 0, -1.0
        for j0 in np.argsort(-wb):
            if label[j0] >= 0:
                continue
            stack, members = [j0], []
            label[j0] = j0
            while stack:
                j = stack.pop()
                members.append(j)
                kx, ky, kt = keys[j]
                for ox in (-1, 0, 1):
                    for oy in (-1, 0, 1):
                        for ot in (-1, 0, 1):
                            q = lut.get((kx + ox, ky + oy, kt + ot))
                            if q is not None and label[q] < 0:
                                label[q] = j0
                                stack.append(q)
            cw = wb[members].sum()
            if cw > best_w:
                best, best_w = j0, cw
        m = label[inv] == best
        w = self.w[m] / self.w[m].sum()
        S = self.S[m]
        return np.array([w @ S[:, 0], w @ S[:, 1], math.atan2(w @ np.sin(S[:, 2]), w @ np.cos(S[:, 2]))])


def run_amcl(d, grid, init, every, seed, params, progress=None, max_range=25.0):
    p = {**NAV2, **params}
    f = AMCL(grid, init, p, np.random.default_rng(seed))
    n = len(d["t"])
    idx = np.arange(0, n, every)
    P = np.zeros((len(idx), 3))
    ms, nparts = [], []
    od_last_upd = d["odom"][idx[0]]
    od_filter = d["odom"][idx[0]]  # the odometry the particles were last moved to
    est, od_est = np.asarray(init, float), d["odom"][idx[0]]
    first = True
    for k, i in enumerate(idx):
        od = d["odom"][i]
        moved = between(od_last_upd, od)
        if first or math.hypot(moved[0], moved[1]) >= p["update_min_d"] or abs(moved[2]) >= p["update_min_a"]:
            t0 = time.perf_counter()
            if not first:
                f.motion(od_filter, od)
            f.sensor(d["scans"][i], d["angles"])
            f.resample()
            est, od_est = f.estimate(), od
            od_filter = od_last_upd = od
            ms.append(1000 * (time.perf_counter() - t0))
            nparts.append(len(f.S))
            first = False
            P[k] = est
        else:
            P[k] = compose(est, between(od_est, od))  # between updates: the last estimate moved by the odometry
        if progress:
            progress(k, d["t"][i], P[k], scan_points(d, i, max_range)[0], f.S)
    return (
        idx,
        P,
        {
            "updates": len(ms),
            "ms_per_update_p50": float(np.median(ms)),
            "ms_per_update_p99": float(np.percentile(ms, 99)),
            "particles_p50": float(np.median(nparts)),
            "map_cells": list(grid["occ"].shape),
            "params": {k: p[k] for k in NAV2},
        },
    )


# ---- main -----------------------------------------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scans")
    ap.add_argument("map")
    ap.add_argument("out")
    ap.add_argument("--method", choices=("ours", "gicp", "icp", "amcl"), required=True)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--init", type=float, nargs=3, metavar=("X", "Y", "YAW_DEG"))
    g.add_argument("--init-tum")
    ap.add_argument("--gt", help="ground truth (map frame) for scoring with eval_loc.score")
    ap.add_argument("--every", type=int, default=1, help="gicp / icp / amcl: use every k-th scan")
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--max-range", type=float, default=25.0)
    ap.add_argument(
        "--max-corr", type=float, default=0.3, help="gicp / icp: fine correspondence distance (m; coarse: max(1, 2x))"
    )
    ap.add_argument(
        "--min-fit",
        type=float,
        default=0.3,
        help="gicp / icp: share of scan points within 10 cm of the map below which a scan is lost",
    )
    ap.add_argument(
        "--rescue-fit",
        type=float,
        default=0.6,
        help="gicp / icp: below this fit the scan is registered again from heading seeds (+-5 ... 30 deg)",
    )
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--amcl", default="{}", help="amcl parameter overrides as JSON, e.g. '{\"max_beams\": 180}'")
    ap.add_argument("--frontend-args", default="", help="ours: extra ct_frontend options")
    ap.add_argument("--progress", help="JSON lines for a live viewer (ours: ct_frontend's --events stream)")
    ap.add_argument(
        "--odom",
        choices=("embedded", "module"),
        default="embedded",
        help="gicp / icp / amcl: the pose embedded in each scan, or the shared odometry module (odometry.py: "
        "the stamped stream at t + tau, fused with the gyro when --odom-data has one, flagged increments "
        "start a heading rescue)",
    )
    ap.add_argument("--odom-data", help="data.npz with the gyro (imu_t, imu_gyro) for --odom module")
    ap.add_argument(
        "--degen-ratio",
        type=float,
        default=0.02,
        help="gicp / icp: below this ratio of the match's translation information (weak / strong: a "
        "corridor) the position along the weak direction comes from the odometry (0: off)",
    )
    ap.add_argument("--odom-tau", type=float, default=0.0, help="odometry-to-scan time offset (s) for --odom module")
    a = ap.parse_args()

    if a.init_tum:
        r = np.loadtxt(a.init_tum, ndmin=2)
        r = r[np.argsort(r[:, 0])]
        init = np.array([r[0, 1], r[0, 2], 2 * math.atan2(r[0, 6], r[0, 7])])
    else:
        init = np.array([a.init[0], a.init[1], math.radians(a.init[2])])
    out = Path(a.out)
    info = {"method": a.method, "scans": a.scans, "map": a.map, "init": init.tolist()}
    t0 = time.perf_counter()
    if a.method == "ours":
        extra = a.frontend_args.split() + (["--events", a.progress] if a.progress else [])
        info.update(run_ours(a.scans, resolve_map(a.map, "points"), out, init, extra))
    else:
        d = read_scans(a.scans)
        if a.odom == "module":  # the shared odometry module: stream at t + tau, gyro fusion, checks
            import odometry as OD

            od, _ = OD.from_files(a.scans, a.odom_data, a.odom_tau, use_gyro=True)
            d["odom"] = od.at(d["t"])
            _, _, fl = od.increments(d["t"])
            d["odom_flags"] = (fl & ~OD.FLAGS["embedded"]) != 0
            info["odometry"] = od.report()
        prog = Progress(a.progress, len(range(0, len(d["t"]), a.every)))
        if a.method == "amcl":
            idx, P, st = run_amcl(
                d, read_grid(resolve_map(a.map, "grid")), init, a.every, a.seed, json.loads(a.amcl), prog, a.max_range
            )
        else:
            reg = "GICP" if a.method == "gicp" else "PLANE_ICP"
            idx, P, st = run_small_gicp(
                d,
                resolve_map(a.map, "points"),
                init,
                reg,
                a.every,
                a.threads,
                a.max_range,
                a.max_corr,
                a.min_fit,
                prog,
                a.rescue_fit,
                scan_log=str(out) + ".scans.npz",
                degen_ratio=a.degen_ratio or None,
            )
        write_tum(out, d["t"][idx], P)
        info.update(st)
        prog.done()
    info["wall_s"] = time.perf_counter() - t0
    if a.gt:
        sys.path.insert(0, str(HERE))
        from eval_loc import score

        with tempfile.TemporaryDirectory() as td:  # eval_loc.score reads <seq>/gt.tum
            (Path(td) / "gt.tum").write_bytes(Path(a.gt).read_bytes())
            info["score"] = score(Path(td), out)
        s = info["score"]
        if s:
            print(
                f"{a.method:5s} global p50/p95/max {s['global_cm_p50_p95_max'][0]:.2f} / "
                f"{s['global_cm_p50_p95_max'][1]:.2f}"
                f" / {s['global_cm_p50_p95_max'][2]:.1f} cm | yaw p50 {s['global_yaw_deg_p50_p95'][0]:.3f} deg | "
                f"lost(>0.5 m) {s['lost_pct']:.1f} % | "
                f"rel 1 s p50 {s.get('relative_1s_cm_p50_p95', [float('nan')])[0]:.2f} cm"
                f" | {info['wall_s']:.0f} s"
            )
    Path(str(out) + ".json").write_text(json.dumps(info, indent=1))


if __name__ == "__main__":
    main()
