"""Simulator built from a SLAM map: replay a path through the map with the measured Stata sensor and odometry models.

    python3 map_sim.py <world_bench.bin> <path.tum> <ref_seq_dir> <out_dir> [--seed 0]

world_bench.bin  map points: a bench_prep.py file (e.g. after map_clean.cc); the non-test scans form the world
path.tum         the robot's true path (laser poses), in the same frame as the world (e.g. the SLAM trajectory the
                 map was built with)
ref_seq_dir      the real sequence the path came from: stamps, beam angles and beam times are taken from it
out_dir          a sequence in the reader's layout: data.npz (sensor data only), gt.tum (the exact truth), world.f32
                 (the source points), oracle.f32 (the noise-free surface the simulator renders: the perfect map)

Sensor: sim_stata.py's measured lidar model (range and incidence noise, grazing dropouts, base dropouts, mixed pixels,
spikes, 1 mm quantisation) on the true ranges from the world model: a TSDF (map_sim_tsdf.cc, default; integrated
from the map points and the positions they were seen from, with free-space carving) or the per-cell line grid
(map_sim.cc, --model grid). Odometry and IMU: sim_stata.py's wheel and gyro error
models driven by the true path. Different seeds give different "recordings" of the same world. The truth is exact by
construction; the world contains the map's own errors (it is the map, not the building).
"""

from __future__ import annotations

import os
import argparse
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(Path(os.environ.get("IRSIM_ROOT", HERE.parents[1] / "ir-sim")) / "irsim_devices" / "src"))
import sim_stata as ss  # noqa: E402

BIN = HERE / "cpp_frontend" / "build" / "map_sim"
BIN_TSDF = HERE / "cpp_frontend" / "build" / "map_sim_tsdf"


def load_bench(path):
    out = []
    with open(path, "rb") as f:
        n = int(np.fromfile(f, "<i4", 1)[0])
        for _ in range(n):
            p = np.fromfile(f, "<f8", 3)
            test, m = np.fromfile(f, "<i4", 2)
            xy = np.fromfile(f, "<f4", 2 * m).reshape(-1, 2)
            out.append((p, int(test), xy))
    return out


def world_points(bench):
    pts = []
    for p, test, xy in bench:
        if test:
            continue
        c, s = np.cos(p[2]), np.sin(p[2])
        pts.append(xy @ np.array([[c, s], [-s, c]]) + p[:2])
    return np.vstack(pts).astype("<f4")


def world_rays(bench):
    """Map points with the sensor position each was seen from (the scan's pose): (origins, points)."""
    org, pts = [], []
    for p, test, xy in bench:
        if test:
            continue
        c, s = np.cos(p[2]), np.sin(p[2])
        pts.append(xy @ np.array([[c, s], [-s, c]]) + p[:2])
        org.append(np.repeat(p[None, :2], len(xy), 0))
    return np.vstack(org).astype("<f4"), np.vstack(pts).astype("<f4")


def make_changes(W, path_xy, n, rng, org=None):
    """A changed world for lifelong tests: n removed chunks (stored structure gone: furniture moved, a door opened) and
    n added boxes (new furniture), all near the path but off it. Returns the new points, the change list and (with org,
    the points' sensor origins) the new origins: a box's outline points are seen from 0.45 m off its centre, so a TSDF
    gets a surface and carves only the empty space around the box."""
    from scipy.spatial import cKDTree

    tp_ = cKDTree(path_xy)
    dpath, _ = tp_.query(W)
    keep = np.ones(len(W), bool)
    removed, added, boxes = [], [], []
    cand = np.flatnonzero((dpath > 1.0) & (dpath < 5.0))
    tw = cKDTree(W)
    for _ in range(50 * n):
        if len(removed) >= n:
            break
        c = W[rng.choice(cand)]
        if any(np.hypot(*(c - np.array([r["x"], r["y"]]))) < 1.5 for r in removed):
            continue
        idx = tw.query_ball_point(c, 0.5)
        keep[idx] = False
        removed.append({"x": float(c[0]), "y": float(c[1]), "r": 0.5, "points": len(idx)})
    for _ in range(200 * n):
        if len(added) >= n:
            break
        p0 = path_xy[rng.integers(len(path_xy))]
        a, dist = rng.uniform(0, 2 * np.pi), rng.uniform(0.9, 3.0)
        c = p0 + dist * np.array([np.cos(a), np.sin(a)])
        if tp_.query(c)[0] < 0.7 or tw.query(c)[0] < 0.5 or any(
                np.hypot(c[0] - b["x"], c[1] - b["y"]) < 1.5 for b in added + removed):
            continue
        yaw, h = rng.uniform(0, np.pi), 0.2  # 0.4 m x 0.4 m box outline, 1 cm spacing
        u = np.linspace(-h, h, 41)
        sq = np.vstack([np.c_[u, -h + 0 * u], np.c_[u, h + 0 * u], np.c_[-h + 0 * u, u], np.c_[h + 0 * u, u]])
        cy, sy = np.cos(yaw), np.sin(yaw)
        boxes.append(sq @ np.array([[cy, sy], [-sy, cy]]) + c)
        added.append({"x": float(c[0]), "y": float(c[1]), "size": 0.4, "yaw": float(yaw)})
    Wn = np.vstack([W[keep], *boxes]).astype("<f4") if boxes else W[keep]
    On, n_obj = None, sum(len(b) for b in boxes)
    if org is not None:
        borg = []
        for b, ad in zip(boxes, added, strict=True):
            c = np.array([ad["x"], ad["y"]])
            v = b - c
            borg.append(c + 0.45 * v / np.linalg.norm(v, axis=1, keepdims=True))
        On = np.vstack([org[keep], *borg]).astype("<f4") if boxes else org[keep]
    n_obj = sum(len(b) for b in boxes)  # the last n_obj points / origins are the added objects
    return Wn, {"removed": removed, "added": added}, On, n_obj


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def apply_sensor(r, ci, rng, ideal=False):
    """Measured Stata lidar model on true ranges r with incidence cosines ci (sim_stata.lidar's post-processing).
    ideal: exact ranges (no noise, dropouts, mixed pixels, spikes or quantisation)."""
    if ideal:
        return np.where(np.isfinite(r), r, np.inf).astype(np.float32)
    hit = np.isfinite(r)
    inc = np.degrees(np.arccos(np.clip(ci, 0, 1)))
    sig = np.interp(np.where(hit, r, 0), *ss.NOISE_R) * np.interp(inc, *ss.NOISE_INC)
    out = np.where(hit, r + rng.normal(0, 1, r.shape) * sig, np.inf)
    pg = np.clip((inc - ss.GRAZING_DROP_DEG[0]) / (ss.GRAZING_DROP_DEG[1] - ss.GRAZING_DROP_DEG[0]), 0, 1)
    lost = hit & ((rng.random(r.shape) < pg) | (rng.random(r.shape) < ss.DROP_BASE))
    out[lost] = np.inf
    for i in range(out.shape[0]):  # mixed pixels and spikes, per scan
        o = out[i]
        fin = np.isfinite(o)
        j = np.flatnonzero(fin[:-1] & fin[1:] & (np.abs(np.diff(np.where(fin, o, 0))) > 0.3))
        j = j[rng.random(len(j)) < ss.MIXED_P]
        if len(j):
            pick = j + (rng.random(len(j)) < 0.5)
            lo, hi = np.minimum(o[j], o[j + 1]), np.maximum(o[j], o[j + 1])
            o[pick] = lo + rng.random(len(j)) * (hi - lo)
        sp = np.isfinite(o) & (rng.random(len(o)) < ss.SPIKE_P)
        o[sp] = rng.uniform(0.3, 1.0, sp.sum()) * o[sp]
    return np.where(np.isfinite(out), np.round(out / ss.QUANTUM) * ss.QUANTUM, np.inf).astype(np.float32)


def odometry(t, G, rng, ideal=False):
    """Wheel and wheel+gyro odometry (laser frame) from the true laser path G (n, 3), sim_stata's error models."""
    from irsim_devices.estimation import DiffEncoderOdometry, ImuEncoderOdometry

    mount = ss.MOUNT
    # base pose = laser pose * inverse(mount)
    c, s = np.cos(G[:, 2]), np.sin(G[:, 2])
    base = np.c_[G[:, 0] - (c * mount[0] - s * mount[1]), G[:, 1] - (s * mount[0] + c * mount[1]), G[:, 2]]
    wheel = DiffEncoderOdometry(ss.TRACK, base[0])
    fused = ImuEncoderOdometry(ss.TRACK, stationary_eps=-1.0, pose=base[0])
    scale = rng.normal(*ss.WHEEL_SCALE)
    k = 0.0 if ideal else 1.0  # ideal: exact wheel and gyro increments
    scale *= k
    od, od2, imu_lo, imu_t, imu_g, imu_a = [base[0].copy()], [base[0].copy()], [], [], [], []
    for i in range(len(t) - 1):
        dt = t[i + 1] - t[i]
        cc, sn = np.cos(base[i, 2]), np.sin(base[i, 2])
        dxw, dyw = base[i + 1, 0] - base[i, 0], base[i + 1, 1] - base[i, 1]
        ds = cc * dxw + sn * dyw  # forward motion (the lateral part is zero for a differential drive)
        dth = (base[i + 1, 2] - base[i, 2] + np.pi) % (2 * np.pi) - np.pi
        moving = abs(ds) > 1e-6 or abs(dth) > 1e-6
        d_l = (ds - dth * ss.TRACK / 2) * (1 + scale - k * ss.WHEEL_DIFF / 2) + k * rng.normal(0, ss.WHEEL_NOISE) * moving
        d_r = (ds + dth * ss.TRACK / 2) * (1 + scale + k * ss.WHEEL_DIFF / 2) + k * rng.normal(0, ss.WHEEL_NOISE) * moving
        w = dth / dt
        g = w * (1 + k * ss.GYRO_SCALE) + k * ss.GYRO_BIAS + k * rng.normal(0, ss.GYRO_NOISE, ss.IMU_SUB)
        a = np.array([0.0, ds / dt * w]) + k * rng.normal(0, ss.ACC_NOISE, (ss.IMU_SUB, 2))
        for q in range(ss.IMU_SUB):
            imu_t.append(t[i] + (q + 1) * dt / ss.IMU_SUB)
            imu_g.append((0.0, 0.0, g[q]))
            imu_a.append((a[q, 0], a[q, 1], 9.81))
        imu_lo.append((g.mean(), *a.mean(0)))
        od.append(wheel.update(dt, d_l, d_r).copy())
        od2.append(fused.update(dt, d_l, d_r, gyro_z=float(g.mean())).copy())
    imu_lo.append(imu_lo[-1])
    to_laser = lambda P: ss.comp(np.asarray(P, float), mount[None])  # noqa: E731
    return to_laser(od), to_laser(od2), np.array(imu_lo), np.array(imu_t), np.array(imu_g), np.array(imu_a)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("world")
    ap.add_argument("path")
    ap.add_argument("ref")
    ap.add_argument("out")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--ideal-sensor", action="store_true", help="exact ranges (error attribution)")
    ap.add_argument("--ideal-odom", action="store_true", help="exact wheel / gyro increments (error attribution)")
    ap.add_argument("--changes", type=int, default=0, help="lifelong tests: N removed chunks + N added boxes")
    ap.add_argument("--change-seed", type=int, default=100, help="the same seed = the same changed world")
    ap.add_argument("--model", choices=("tsdf", "grid"), default="tsdf",
                    help="world model: tsdf (map_sim_tsdf.cc, default) or the per-cell line grid (map_sim.cc)")
    ap.add_argument("--clear-radius", type=float, default=0.3,
                    help="world points within this distance of the true laser path are removed: the robot body swept "
                    "that space, so anything there (a door seen closed at another time, a person) cannot be there now")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(a.seed)
    ref = np.load(Path(a.ref) / "data.npz")
    Org, W = world_rays(load_bench(a.world))
    tp, Pp = load_tum(a.path)
    n_world = len(W)
    s_len = np.r_[0, np.cumsum(np.hypot(*np.diff(Pp[:, :2], axis=0).T))]
    ss_ = np.arange(0, s_len[-1], 0.02)
    path2 = np.c_[np.interp(ss_, s_len, Pp[:, 0]), np.interp(ss_, s_len, Pp[:, 1])]  # path every 2 cm
    if a.clear_radius > 0:
        from scipy.spatial import cKDTree

        d, _ = cKDTree(path2).query(W, distance_upper_bound=a.clear_radius)
        Org, W = Org[~np.isfinite(d)], W[~np.isfinite(d)]
    changes, n_obj = None, 0
    if a.changes > 0:
        s_len = np.r_[0, np.cumsum(np.hypot(*np.diff(Pp[:, :2], axis=0).T))]
        ss_ = np.arange(0, s_len[-1], 0.05)
        path_xy = np.c_[np.interp(ss_, s_len, Pp[:, 0]), np.interp(ss_, s_len, Pp[:, 1])]
        W, changes, Org, n_obj = make_changes(W, path_xy, a.changes, np.random.default_rng(a.change_seed), Org)
        (out / "changes.json").write_text(json.dumps(changes, indent=1))
    W.tofile(out / "world.f32")
    t = ref["t"]
    keep = (t >= tp[0]) & (t + ref["beam_time"][-1] <= tp[-1])
    t = t[keep]
    ang, bt = ref["angles"], ref["beam_time"]
    # per-beam laser poses along the true path
    with open(out / "rays.bin", "wb") as f:
        np.array([len(t), len(ang)], "<i4").tofile(f)
        ang.astype("<f8").tofile(f)
        for ti in t:
            tb = ti + bt
            np.c_[np.interp(tb, tp, Pp[:, 0]), np.interp(tb, tp, Pp[:, 1]), np.interp(tb, tp, Pp[:, 2])].astype("<f8").tofile(f)
    if a.model == "tsdf":
        R4 = np.c_[Org, W].astype("<f4")
        R4[: len(R4) - n_obj].tofile(out / "world_rays.f32")
        path2.astype("<f4").tofile(out / "path_free.f32")
        cmd = [str(BIN_TSDF), str(out / "world_rays.f32"), str(out / "rays.bin"), str(out / "true.bin"),
               "--free", str(out / "path_free.f32"), str(a.clear_radius)]
        if n_obj:  # added objects: integrated after the carving, they override the old free space
            R4[len(R4) - n_obj :].tofile(out / "object_rays.f32")
            cmd += ["--objects", str(out / "object_rays.f32")]
    else:
        cmd = [str(BIN), str(out / "world.f32"), str(out / "rays.bin"), str(out / "true.bin")]
    r = subprocess.run(cmd, capture_output=True, text=True, check=True)
    info = json.loads(r.stdout)
    raw = np.fromfile(out / "true.bin", "<f4")
    n, nb = len(t), len(ang)
    R, CI = raw[: n * nb].reshape(n, nb), raw[n * nb :].reshape(n, nb)
    scans = apply_sensor(R.astype(float), CI.astype(float), rng, a.ideal_sensor)
    # oracle map: the noise-free surface the simulator renders, seen from the true per-beam poses (every 5th scan)
    orc = []
    for i in range(0, n, 5):
        tb = t[i] + bt
        px, py, pth = np.interp(tb, tp, Pp[:, 0]), np.interp(tb, tp, Pp[:, 1]), np.interp(tb, tp, Pp[:, 2])
        ok = np.isfinite(R[i]) & (R[i] < 30)
        th = pth + ang
        orc.append(np.c_[px + R[i] * np.cos(th), py + R[i] * np.sin(th)][ok])
    np.vstack(orc).astype("<f4").tofile(out / "oracle.f32")
    G = np.c_[np.interp(t, tp, Pp[:, 0]), np.interp(t, tp, Pp[:, 1]), np.interp(t, tp, Pp[:, 2])]
    od, od2, imu_lo, imu_t, imu_g, imu_a = odometry(t, G, rng, a.ideal_odom)
    np.savez_compressed(out / "data.npz", t=t, scans=scans, angles=ang, beam_time=bt, scan_period=float(ref["scan_period"]),
                        skew=True, odom=od, odom_imu=od2, imu=imu_lo, imu_t=imu_t, imu_gyro=imu_g, imu_acc=imu_a,
                        base_T_laser=ss.MOUNT, profile="map_sim")
    z = np.zeros(len(t))
    np.savetxt(out / "gt.tum", np.c_[t, G[:, 0], G[:, 1], z, z, z, np.sin(G[:, 2] / 2), np.cos(G[:, 2] / 2)], fmt="%.9f")
    (out / "rays.bin").unlink()
    for f in ("world_rays.f32", "path_free.f32", "object_rays.f32"):
        (out / f).unlink(missing_ok=True)
    (out / "true.bin").unlink()
    info.update({"world_points": len(W), "world_points_cleared_on_path": int(n_world - len(W)), "seed": a.seed, "valid_beams_pct": float(np.isfinite(scans).mean() * 100)})
    (out / "meta.json").write_text(json.dumps(info, indent=2))
    print(json.dumps(info))


if __name__ == "__main__":
    main()
