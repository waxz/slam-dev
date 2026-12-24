#!/usr/bin/env python3
"""Find why a lidar-inertial estimate fails, from the outside (docs/glim_lessons.md: the stairs diagnosis).

    python lio/tools/diagnose.py audit   REC.lid [--gt GT] [--pairs 400] [--inject-imu-shift S] [--inject-gyro-rot DEG]
    python lio/tools/diagnose.py scene   REC.lid [--gt GT | --traj TUM] [--every 5] [--out scene.npz]
    python lio/tools/diagnose.py explain REC.lid GT EST [EST ...] [--state state.csv ...] [--scene scene.npz]
                                         [--win 2] [--json out.json] [--plot out.png]

audit    the recording, before any estimator:
         - timing: per-point times, frame spacing and contiguity, IMU rate and order, IMU coverage of every sweep;
         - IMU health: saturation (a flat top at an axis's extreme), gravity;
         - clocks and frames, measured from the lidar's own rotation rate (scan-to-scan GICP, small_gicp): the IMU-lidar
           time offset and rotation, against the metadata's extrinsic; with --gt, the ground truth's clock as well.
         --inject-*: corrupt the IMU in memory first (a time shift, a rotation about z), to test that the checks find it.
scene    per frame, from the scan alone: points, median range, planar points (PCA normals over a 0.1 m voxel cloud),
         and the translation information sum(n n^T) of their normals: its weakest / strongest eigenvalue, the
         share along the vertical, in the world frame when an orientation comes from --gt or --traj (else the sensor's z).
explain  each estimate against the ground truth:
         - drift per window (--win s), split into horizontal, vertical (world z), heading and tilt;
         - failure windows: a component over 3x its median on the first 20 s (at least a floor);
         - for each failing component, the descriptors (scene, motion, IMU, the front end's own state.csv) ranked
           by how much they differ in the failure windows from the rest, with their correlation;
         - a timeline figure (--plot).
The aim is a root cause stated as a measurable condition ("vertical information share 0.06 where the vertical error
grows"), which is then checked by acting on it.
"""
from __future__ import annotations

import argparse
import json
import struct
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ate  # noqa: E402
import lid  # noqa: E402


# ---------------------------------------------------------------- common
def log_r(R):
    a = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))
    if a < 1e-9:
        return np.zeros(3)
    return a / (2 * np.sin(a)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def rot_from_rpy_deg(v):
    """a rotation vector in degrees (as audit's R_lidar_imu_measured_rpy_deg) -> R (Rodrigues)"""
    w = np.radians(np.asarray(v, float))
    a = np.linalg.norm(w)
    if a < 1e-12:
        return np.eye(3)
    k = w / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def rot_z(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def read_imu(L):
    A = np.array([struct.unpack_from("<d3d3d", p) for k, _s, _t, p in L.records() if k == lid.IMU])
    return A[:, 0], A[:, 1:4], A[:, 4:7]


def frame_xyz(L, i, rmin=0.5, rmax=60.0):
    st, te, P = L.frame(i)
    X = np.c_[P["x"], P["y"], P["z"]].astype(np.float64)
    r = np.linalg.norm(X, axis=1)
    return st, te, X[(r > rmin) & (r < rmax)], r


def best_offset(t, w, tq, f, rng):
    """o maximising corr(|w(t)|, |f(t + o)|)"""
    best = (-2.0, 0.0)
    for o in rng:
        fi = np.c_[[np.interp(t + o, tq, f[:, k]) for k in range(3)]].T
        c = np.corrcoef(np.linalg.norm(w, axis=1), np.linalg.norm(fi, axis=1))[0, 1]
        best = max(best, (c, float(o)))
    return best


def kabsch(A, B):
    """R minimising |B - A R^T| (B ~ R A)"""
    U, _, Vt = np.linalg.svd(A.T @ B)
    D = np.diag([1, 1, np.linalg.det(Vt.T @ U.T)])
    return Vt.T @ D @ U.T


# ---------------------------------------------------------------- audit
def lidar_rates(L, pairs):
    """the lidar's own rotation between consecutive scans (scan-to-scan GICP), as a mean angular velocity (sensor
    frame) over the interval between the two sweeps' midpoints: (ta, tb, w)"""
    import small_gicp

    n = len(L.lidar_offsets)
    idx = np.arange(min(n, pairs + 1))
    ta, tb, wl, prev = [], [], [], None
    for i in idx:
        st, te, X, _ = frame_xyz(L, i, 0.6)
        if prev is not None:
            r = small_gicp.align(prev[1], X, registration_type="GICP", downsampling_resolution=0.15,
                                 max_correspondence_distance=1.0, num_threads=8)
            t1 = st + 0.5 * te
            wl.append(log_r(r.T_target_source[:3, :3]) / (t1 - prev[2]))
            ta.append(prev[2]), tb.append(t1)
        prev = (st, X, st + 0.5 * te)
    return np.array(ta), np.array(tb), np.array(wl)


def gyro_mean(ti, gy, ta, tb):
    """the gyro's mean over each interval [ta, tb] (trapezoid integral)"""
    cum = np.r_[np.zeros((1, 3)), np.cumsum(0.5 * (gy[1:] + gy[:-1]) * np.diff(ti)[:, None], axis=0)]
    Ga = np.c_[[np.interp(ta, ti, cum[:, k]) for k in range(3)]].T
    Gb = np.c_[[np.interp(tb, ti, cum[:, k]) for k in range(3)]].T
    return (Gb - Ga) / (tb - ta)[:, None]


def audit(a):
    L = lid.LidFile(a.rec)
    ti, gy, ac = read_imu(L)
    if a.inject_imu_shift:
        ti = ti + a.inject_imu_shift
    if a.inject_gyro_rot:
        R = rot_z(a.inject_gyro_rot)
        gy, ac = gy @ R.T, ac @ R.T
    rep = {"recording": str(a.rec), "injected": {"imu_shift_s": a.inject_imu_shift, "gyro_rot_deg": a.inject_gyro_rot}}
    # timing
    n = len(L.lidar_offsets)
    st, tmin, tmax = np.zeros(n), np.zeros(n), np.zeros(n)
    for i in range(n):
        s, te, P = L.frame(i)
        st[i], tmin[i], tmax[i] = s, float(P["t"].min()), float(P["t"].max())
    gap, cont = np.diff(st), (st[:-1] + tmax[:-1]) - st[1:]
    di = np.diff(ti)
    k1 = np.searchsorted(ti, st + tmax, "left")
    after = ti[np.clip(k1, None, len(ti) - 1)] - (st + tmax)
    rep["timing"] = {"frames": n, "imu": len(ti), "point_t_ms": [1e3 * tmin.min(), 1e3 * tmax.max()],
                     "frame_gap_ms": [1e3 * gap.min(), 1e3 * np.median(gap), 1e3 * gap.max()],
                     "sweep_end_minus_next_start_ms": [1e3 * cont.min(), 1e3 * cont.max()],
                     "imu_dt_ms": [1e3 * di.min(), 1e3 * np.median(di), 1e3 * di.max()], "imu_non_increasing": int((di <= 0).sum()),
                     "sweeps_without_imu_after_end": int((after < 0).sum()), "imu_after_end_max_ms": 1e3 * float(after.max())}
    # IMU health
    def flat_top(x):
        return [int(np.sum(np.abs(np.abs(x[:, k]) - np.abs(x[:, k]).max()) < 1e-9)) for k in range(3)]
    an = np.linalg.norm(ac, axis=1)
    still = np.linalg.norm(gy, axis=1) < 0.05
    rep["imu"] = {"acc_norm_mean": float(an.mean()), "acc_norm_p999": float(np.percentile(an, 99.9)),
                  "acc_axis_max": np.abs(ac).max(0).tolist(), "acc_samples_at_max": flat_top(ac),
                  "gyro_axis_max": np.abs(gy).max(0).tolist(), "gyro_samples_at_max": flat_top(gy),
                  "gravity_at_rest": ac[still].mean(0).tolist() if still.any() else None}
    # clocks and frames from the lidar's own motion
    ta, tb, wl = lidar_rates(L, a.pairs)
    m = np.linalg.norm(wl, axis=1) > 0.05
    ta, tb, wl = ta[m], tb[m], wl[m]
    c1, o1 = -2.0, 0.0
    for o in np.arange(-0.15, 0.1501, 0.002):  # the IMU's clock: its mean over the same interval, shifted
        c = np.corrcoef(np.linalg.norm(wl, axis=1), np.linalg.norm(gyro_mean(ti, gy, ta + o, tb + o), axis=1))[0, 1]
        c1, o1 = max((c1, o1), (c, float(o)))
    # its precision: bootstrap over the scan pairs, the search around the estimate
    rng0 = np.random.default_rng(1)
    offs = np.arange(o1 - 0.04, o1 + 0.0401, 0.002)
    gm = [np.linalg.norm(gyro_mean(ti, gy, ta + o, tb + o), axis=1) for o in offs]
    lw = np.linalg.norm(wl, axis=1)
    ob = []
    for _ in range(100):
        q = rng0.integers(0, len(lw), len(lw))
        ob.append(offs[int(np.argmax([np.corrcoef(lw[q], g[q])[0, 1] for g in gm]))])
    clock_prec = float(np.percentile(np.abs(np.array(ob) - o1), 95))
    gi = gyro_mean(ti, gy, ta + o1, tb + o1)
    R_li = kabsch(gi, wl)  # lidar rate ~ R_li gyro: the rotation of the IMU frame into the lidar frame
    rng = np.random.default_rng(0)  # its precision: bootstrap over the scan pairs
    boot = [np.degrees(np.linalg.norm(log_r(R_li.T @ kabsch(gi[q], wl[q])))) for q in
            (rng.integers(0, len(wl), len(wl)) for _ in range(200))]
    T_il = np.asarray((L.meta.get("extrinsics") or {}).get("T_imu_lidar") or np.eye(4).ravel(), float).reshape(4, 4)
    R_meta = T_il[:3, :3].T  # R_lidar_imu from the metadata
    dR = np.degrees(np.linalg.norm(log_r(R_meta.T @ R_li)))
    rep["clocks"] = {"imu_vs_lidar_ms": 1e3 * o1, "corr": c1, "scan_pairs": int(m.sum()), "clock_precision_ms_p95": 1e3 * clock_prec,
                     "R_lidar_imu_measured_deg_from_meta": float(dR), "R_precision_deg_p95": float(np.percentile(boot, 95)),
                     "R_lidar_imu_measured_rpy_deg": np.degrees(log_r(R_li)).tolist()}
    if a.gt:
        tg, Tg = ate.load(Path(a.gt))
        wg = np.array([log_r(Tg[k][:3, :3].T @ Tg[k + 1][:3, :3]) / (tg[k + 1] - tg[k]) for k in range(len(tg) - 1)])
        c2, o2 = best_offset(0.5 * (ta + tb), wl, 0.5 * (tg[1:] + tg[:-1]), wg, np.arange(-0.15, 0.1501, 0.002))
        rep["clocks"].update({"gt_vs_lidar_ms": 1e3 * o2, "gt_corr": c2})
    # verdicts
    v = []
    if rep["timing"]["imu_non_increasing"] or rep["timing"]["sweeps_without_imu_after_end"] > 1:
        v.append("IMU order or coverage broken")
    if max(rep["imu"]["acc_samples_at_max"] + rep["imu"]["gyro_samples_at_max"]) > 3:
        v.append("IMU saturation (a flat top at an axis's extreme)")
    if abs(rep["clocks"]["imu_vs_lidar_ms"]) > max(25.0, 2 * rep["clocks"]["clock_precision_ms_p95"]):
        v.append(f"IMU clock {rep['clocks']['imu_vs_lidar_ms']:+.0f} ms off the lidar's (precision {rep['clocks']['clock_precision_ms_p95']:.0f} ms)")
    if dR > max(2.0, 2 * rep["clocks"]["R_precision_deg_p95"]):
        v.append(f"IMU rotation {dR:.1f} deg off the metadata's extrinsic (precision {rep['clocks']['R_precision_deg_p95']:.1f} deg)")
    if a.gt and abs(rep["clocks"]["gt_vs_lidar_ms"]) > 25:
        v.append(f"ground truth stamped {rep['clocks']['gt_vs_lidar_ms']:+.0f} ms off the lidar (scoring only)")
    rep["verdict"] = v or ["no problem found"]
    if not getattr(a, "quiet", False):
        print(json.dumps(rep, indent=1))
    return rep


# ---------------------------------------------------------------- scene
RANGE_SHARES = (0.5, 1.0, 2.0, 4.0, 6.0)  # scene: the share of returns within these ranges (to judge range cut-offs)


def frame_info(X, R_world_sensor):
    from scipy.spatial import cKDTree

    v = np.floor(X / 0.1).astype(np.int64)
    _, k = np.unique(v, axis=0, return_index=True)
    X = X[k]
    if len(X) < 20:
        return {"planar": 0, "vert": np.nan, "ratio": np.nan}
    _, nb = cKDTree(X).query(X, 10)
    Q = X[nb] - X[nb].mean(1, keepdims=True)
    w, V = np.linalg.eigh(np.einsum("nki,nkj->nij", Q, Q))
    planar = w[:, 0] < 0.05 * w[:, 1]
    N = V[planar, :, 0] @ R_world_sensor.T
    if len(N) < 10:
        return {"planar": int(len(N)), "vert": np.nan, "ratio": np.nan}
    Info = N.T @ N / len(N)
    ev = np.linalg.eigvalsh(Info)
    return {"planar": int(len(N)), "vert": float(Info[2, 2]), "ratio": float(ev[0] / ev[-1])}


def orientation_source(a):
    src = a.gt or a.traj
    return ate.load(Path(src)) if src else None


def scene(a, quiet=False):
    L = lid.LidFile(a.rec)
    ori = orientation_source(a)
    t0 = L.frame(0)[0]
    rows = []
    for i in range(0, len(L.lidar_offsets), a.every):
        st, te, X, r = frame_xyz(L, i)
        R = np.eye(3)
        if ori is not None:
            k = int(np.clip(np.searchsorted(ori[0], st + 0.5 * te), 0, len(ori[0]) - 1))
            R = ori[1][k][:3, :3]
        d = frame_info(X, R)
        r = r[r > 0]
        rows.append([st + 0.5 * te, len(X), float(np.median(r)), d["planar"], d["vert"], d["ratio"]] +
                    [float(np.mean(r < x)) for x in RANGE_SHARES])
    S = np.array(rows)
    names = ["t", "points", "median_range_m", "planar_points", "vertical_info_share", "weak_strong_ratio"] + \
        [f"share_within_{x:g}m" for x in RANGE_SHARES]
    if a.out:
        np.savez(a.out, S=S, names=names, world=ori is not None)
    if not quiet:
        print(f"{len(S)} frames ({'world' if ori is not None else 'sensor'} frame); medians: " +
              ", ".join(f"{n} {np.nanmedian(S[:, k]):.3g}" for k, n in enumerate(names) if k))
    return S, names


# ---------------------------------------------------------------- explain
def world_from_estimate(t, G, E, smooth):
    """Rotation from the estimate's world to the truth's at each instant, and the truth's body tilt B (G ~ W E B). The truth's own orientation is not
    usable as it is: on Newer College its body is mounted 0.5-1 deg off the IMU and it scatters by 0.3-0.7 deg, which over a 2 m step looks like
    centimetres of vertical drift. The constant part is estimated, the scatter averaged over +-smooth s; the estimate's slow drift stays in W."""
    def mean(Q):
        U, _, V = np.linalg.svd(Q.sum(0))
        return U @ np.diag([1, 1, np.sign(np.linalg.det(U @ V))]) @ V
    B = np.eye(3)
    a, b = np.searchsorted(t, t - smooth), np.searchsorted(t, t + smooth, side="right")
    for _ in range(8):
        Q = np.concatenate([np.zeros((1, 3, 3)), np.cumsum(G @ B.T @ np.swapaxes(E, 1, 2), 0)])
        W = np.array([mean((Q[q] - Q[p])[None]) for p, q in zip(a, b)])
        B = mean(np.swapaxes(W @ E, 1, 2) @ G)
    return W, B


def decompose(est, gt, win, smooth=10.0):
    """Drift per window. smooth=0: the measure used until 24 December 2026, in the truth's own orientation."""
    tg, Tg = gt
    ig, Ta = ate.associate(tg, *est, 0.02, True)
    t, G = tg[ig], Tg[ig].copy()
    if smooth > 0:
        W, B = world_from_estimate(t, G[:, :3, :3], Ta[:, :3, :3], smooth)
        G[:, :3, :3] = G[:, :3, :3] @ B.T  # heading and tilt: against the truth, without its mounting angle
    j = np.searchsorted(t, t + win)
    ok = j < len(t)
    i, j = np.flatnonzero(ok), j[ok]
    rows = []
    for p, q in zip(i, j):
        dG, dE = np.linalg.inv(G[p]) @ G[q], np.linalg.inv(Ta[p]) @ Ta[q]
        e_w = (W[p] @ (Ta[q][:3, 3] - Ta[p][:3, 3]) - (G[q][:3, 3] - G[p][:3, 3]) if smooth > 0
               else G[p][:3, :3] @ (dE[:3, 3] - dG[:3, 3]))
        R = dG[:3, :3].T @ dE[:3, :3]
        Rw = G[p][:3, :3] @ R @ G[p][:3, :3].T
        yaw = abs(np.degrees(np.arctan2(Rw[1, 0], Rw[0, 0])))
        rows.append([0.5 * (t[p] + t[q]), np.hypot(*e_w[:2]), abs(e_w[2]), yaw, max(np.degrees(np.linalg.norm(log_r(R))) - yaw, 0.0)])
    return np.array(rows), ["t", "horizontal_m", "vertical_m", "heading_deg", "tilt_deg"]


def motion(gt, ti, gy, ac, t):
    tg, Tg = gt
    j = np.clip(np.searchsorted(tg, tg + 1.0), 0, len(tg) - 1)
    rate = np.array([np.degrees(np.linalg.norm(log_r(Tg[a][:3, :3].T @ Tg[b][:3, :3]))) / max(tg[b] - tg[a], 1e-3)
                     for a, b in zip(range(len(tg)), j)])
    speed = np.linalg.norm(Tg[j, :3, 3] - Tg[:, :3, 3], axis=1) / np.maximum(tg[j] - tg, 1e-3)
    vz = np.abs(Tg[j, 2, 3] - Tg[:, 2, 3]) / np.maximum(tg[j] - tg, 1e-3)
    an = np.abs(np.linalg.norm(ac, axis=1) - 9.81)
    # the IMU's specific-force excursion over 1 s windows (impacts, footsteps)
    k = np.searchsorted(ti, t)
    jolt = np.array([an[max(0, q - 50):q + 50].max() if len(an) else np.nan for q in k])
    return {"turn_rate_deg_s": np.interp(t, tg, rate), "speed_m_s": np.interp(t, tg, speed),
            "vertical_speed_m_s": np.interp(t, tg, vz), "imu_jolt_m_s2": jolt}


def explain(a):
    L = lid.LidFile(a.rec)
    gt = ate.load(Path(a.gt))
    ti, gy, ac = read_imu(L)
    if a.scene and Path(a.scene).exists():
        z = np.load(a.scene)
        S, snames = z["S"], list(z["names"])
    else:
        sa = argparse.Namespace(rec=a.rec, gt=a.gt, traj=None, every=a.every, out=a.scene)
        S, snames = scene(sa, quiet=True)
    report = {"recording": str(a.rec), "gt": str(a.gt), "window_s": a.win, "estimates": {}}
    figs = []
    for e_i, ef in enumerate(a.est):
        E, enames = decompose(ate.load(Path(ef)), gt, a.win)
        t = E[:, 0]
        desc = {n: np.interp(t, S[:, 0], S[:, k]) for k, n in enumerate(snames) if k}
        desc.update(motion(gt, ti, gy, ac, t))
        if a.state and e_i < len(a.state) and a.state[e_i]:
            st = np.genfromtxt(a.state[e_i], delimiter=",", names=True)
            for col in ("points_in", "points_down", "effective"):
                if col in st.dtype.names:
                    desc[f"frontend_{col}"] = np.interp(t, st["stamp"], st[col])
        calm = t < t[0] + 20
        out = {"components": {}}
        for k, cn in enumerate(enames[1:], 1):
            x = E[:, k]
            floor = {"horizontal_m": 0.05, "vertical_m": 0.05, "heading_deg": 1.0, "tilt_deg": 1.0}[cn]
            thr = max(3 * np.median(x[calm]), floor)
            bad = x > thr
            comp = {"threshold": float(thr), "share_failing": float(bad.mean()), "mean": float(x.mean()), "max": float(x.max())}
            if bad.any():
                comp["onset_s"] = float(t[np.argmax(bad)] - gt[0][0])
                # in which seconds it fails, merged into intervals
                b = np.flatnonzero(bad)
                cuts = np.flatnonzero(np.diff(t[b]) > 2 * a.win)
                comp["intervals_s"] = [[float(t[b[s0]] - gt[0][0]), float(t[b[s1]] - gt[0][0])] for s0, s1 in
                                       zip(np.r_[0, cuts + 1], np.r_[cuts, len(b) - 1])][:8]
                ranked = []
                for dn, dv in desc.items():
                    ok = np.isfinite(dv)
                    if ok.sum() < 10 or bad[ok].all() or not bad[ok].any():
                        continue
                    va, vb = dv[ok & bad], dv[ok & ~bad]
                    pooled = np.sqrt(0.5 * (va.var() + vb.var())) + 1e-12
                    eff = (va.mean() - vb.mean()) / pooled  # standardised difference (Cohen's d)
                    corr = float(np.corrcoef(dv[ok], x[ok])[0, 1])
                    ranked.append({"descriptor": dn, "failing": float(va.mean()), "elsewhere": float(vb.mean()),
                                   "effect": float(eff), "corr": corr})
                ranked.sort(key=lambda r: -abs(r["effect"]))
                comp["candidates"] = ranked[:6]
            out["components"][cn] = comp
        main = max(out["components"].items(), key=lambda kv: kv[1]["share_failing"] * (kv[1]["max"] / kv[1]["threshold"]))
        out["dominant"] = main[0]
        report["estimates"][str(ef)] = out
        figs.append((ef, E, enames, desc))
        print(f"== {ef}")
        for cn, c in out["components"].items():
            line = f"  {cn:13s} failing {100 * c['share_failing']:5.1f} % of windows (> {c['threshold']:.3g}, max {c['max']:.3g})"
            if "onset_s" in c:
                line += f", from {c['onset_s']:.0f} s"
            print(line)
        c = out["components"][main[0]]
        print(f"  dominant: {main[0]}")
        for r in c.get("candidates", [])[:4]:
            print(f"    {r['descriptor']:22s} {r['failing']:9.3g} where it fails vs {r['elsewhere']:9.3g} elsewhere "
                  f"(effect {r['effect']:+.1f}, corr {r['corr']:+.2f})")
    if a.json:
        Path(a.json).write_text(json.dumps(report, indent=1))
    if a.plot:
        plot_timeline(figs, S, snames, gt, a.plot)
    return report


def plot_timeline(figs, S, snames, gt, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t0 = gt[0][0]
    fig, ax = plt.subplots(4, 1, figsize=(12, 9), sharex=True)
    for ef, E, enames, desc in figs:
        pp = Path(ef).parent
        lab = f"{pp.parent.name}/{pp.name}" if pp.name.startswith("run") else pp.name or Path(ef).name
        ax[0].semilogy(E[:, 0] - t0, np.maximum(100 * E[:, 2], 0.1), lw=0.8, label=lab)
        ax[1].semilogy(E[:, 0] - t0, np.maximum(100 * E[:, 1], 0.1), lw=0.8, label=lab)
    ax[0].set_ylabel("vertical drift\n(cm / window, log)"), ax[0].legend(fontsize=8)
    ax[1].set_ylabel("horizontal drift\n(cm / window, log)")
    k = snames.index("vertical_info_share")
    ax[2].plot(S[:, 0] - t0, S[:, k], color="k", lw=0.8, label="vertical information share")
    ax[2].plot(S[:, 0] - t0, S[:, snames.index("weak_strong_ratio")], color="#dc2626", lw=0.8, label="weakest / strongest")
    ax[2].axhline(1 / 3, color="0.6", ls=":", lw=0.8)
    ax[2].set_ylabel("scan geometry"), ax[2].legend(fontsize=8)
    ax[3].plot(gt[0] - t0, gt[1][:, 2, 3], color="#16a34a", lw=1)
    ax[3].set_ylabel("height (GT, m)"), ax[3].set_xlabel("s")
    fig.tight_layout()
    fig.savefig(path, dpi=100)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sp = ap.add_subparsers(dest="cmd", required=True)
    p = sp.add_parser("audit")
    p.add_argument("rec"), p.add_argument("--gt"), p.add_argument("--pairs", type=int, default=400)
    p.add_argument("--inject-imu-shift", type=float, default=0.0), p.add_argument("--inject-gyro-rot", type=float, default=0.0)
    p = sp.add_parser("scene")
    p.add_argument("rec"), p.add_argument("--gt"), p.add_argument("--traj"), p.add_argument("--every", type=int, default=5)
    p.add_argument("--out")
    p = sp.add_parser("explain")
    p.add_argument("rec"), p.add_argument("gt"), p.add_argument("est", nargs="+")
    p.add_argument("--state", nargs="*", help="the front ends' state.csv, in the order of EST ('' for none)")
    p.add_argument("--scene", help="a scene .npz (made and saved here when missing)")
    p.add_argument("--every", type=int, default=5), p.add_argument("--win", type=float, default=2.0)
    p.add_argument("--json"), p.add_argument("--plot")
    a = ap.parse_args(argv)
    {"audit": audit, "scene": scene, "explain": explain}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
