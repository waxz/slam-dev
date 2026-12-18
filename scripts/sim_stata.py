"""Simulator profile fitted to the MIT Stata Center data (PR2 + Hokuyo UTM-30LX), see SIM_REALISM.md.

Used by ``sim_generate.py --profile stata``. Every number below is a measurement from
``stata_realism.py`` on 2012-01-27-07-37-01.bag unless marked otherwise.

Output (data.npz) has the same layout as ``stata_reader.py``: scans with per-beam timing (``beam_time``), odometry
and ground truth as LASER poses (the laser is 0.275 m ahead of the base), IMU at 100 Hz in the body frame, and the
per-scan ``imu`` array (mean gyro z, acc x, acc y) the older exporters read.
"""

from __future__ import annotations

import os
import numpy as np

# lidar (UTM-30LX as recorded): 1040 beams, -130 deg + 0.25 deg steps, 17.36 us per beam (18 ms sweep), 20 Hz
N_BEAMS = 1040
ANGLE_MIN = np.radians(-130.0)
ANGLE_INC = np.radians(0.25)
T_INC = 1.7361111e-5
RANGE_MAX = 30.0  # sensor spec; the longest real return was 36.5 m, 95 % are under 8.2 m
MOUNT = np.array([0.275, 0.0, 0.0])  # laser in the body frame (/tf)
# range noise: median robust per-beam spread vs range (m -> mm), and an incidence factor (deg -> x)
NOISE_R = (np.array([0.5, 1.5, 3.0, 6.0, 11.5, 22.5]), np.array([4.4, 4.4, 5.9, 8.2, 11.9, 14.1]) * 1e-3)
NOISE_INC = (np.array([0.0, 15.0, 45.0, 67.5, 82.5, 90.0]), np.array([1.0, 1.0, 1.23, 1.68, 2.25, 2.4]))
QUANTUM = 1e-3
GRAZING_DROP_DEG = (80.0, 88.0)  # no return: probability ramps from 0 to 1 over this incidence range (assumed)
DROP_BASE = 0.014  # beams lost for other reasons (assumed; calibrated to the measured 1.8 % invalid overall)
CHAIR_FRAC = 0.15  # share of clutter pieces that are chairs (four thin legs)
MIXED_P = 0.12  # mixed pixel at a depth edge (12 % of edges > 0.5 m)
SPIKE_P = 0.05e-3  # injected spikes per beam (thin clutter such as chair legs adds most of the measured 0.23 per 1 000)
STAMP_JITTER = 0.7e-3  # s per stamp (the measured 0.98 ms is the spread of stamp differences, sqrt(2) x this)
DROP_SCAN_P = 3 / 8142  # scans lost
# motion (teleoperation)
SPEED = (0.3, 0.75)  # m/s, drawn per route leg
W_MAX = 0.5  # rad/s
ACC_V, ACC_W = 0.4, 1.0  # m/s^2, rad/s^2
STOP_P, STOP_S = 0.3, (1.0, 15.0)  # chance of a stop at a waypoint, its duration
# odometry and IMU
TRACK = 0.5
WHEEL_SCALE = (-0.015, 0.005)  # mean and per-run sigma of the common wheel scale error
WHEEL_DIFF = -0.0028  # right-minus-left scale difference: -0.32 deg/m heading drift with a 0.5 m track
WHEEL_NOISE = 2e-4  # m per step and wheel (simulator default)
IMU_SUB = 5  # 100 Hz with 20 Hz scans
GYRO_BIAS, GYRO_NOISE, ACC_NOISE = -0.0025, 0.0041, 0.055
GYRO_SCALE = -0.013  # the real wheel+IMU heading error grows with the turn: -1.3 % per radian turned


def comp(a, b):
    a, b = np.atleast_2d(a), np.atleast_2d(b)
    c, s = np.cos(a[:, 2]), np.sin(a[:, 2])
    return np.c_[a[:, 0] + c * b[:, 0] - s * b[:, 1], a[:, 1] + s * b[:, 0] + c * b[:, 1], a[:, 2] + b[:, 2]]


def raycast(poses, segs, angles):
    """Per-beam laser poses (N, 3) -> true ranges and the index of the hit segment (-1: none within RANGE_MAX)."""
    ox, oy = poses[:, 0:1], poses[:, 1:2]
    th = poses[:, 2] + angles
    dx, dy = np.cos(th)[:, None], np.sin(th)[:, None]
    x3, y3, x4, y4 = (segs[:, k][None] for k in range(4))
    ex, ey = x4 - x3, y4 - y3
    den = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        t = ((x3 - ox) * ey - (y3 - oy) * ex) / den
        u = ((x3 - ox) * dy - (y3 - oy) * dx) / den
    ok = (np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1)
    t = np.where(ok, t, np.inf)
    k = t.argmin(1)
    r = t[np.arange(len(t)), k]
    k = np.where(r <= RANGE_MAX, k, -1)
    return np.where(k >= 0, r, np.inf), k


def lidar(poses, segs, angles, rng):
    """One scan with the measured sensor model."""
    r, k = raycast(poses, segs, angles)
    hit = k >= 0
    th = poses[:, 2] + angles
    seg = segs[np.maximum(k, 0)]
    tx, ty = seg[:, 2] - seg[:, 0], seg[:, 3] - seg[:, 1]
    cos_i = np.abs(-ty * np.cos(th) + tx * np.sin(th)) / np.maximum(np.hypot(tx, ty), 1e-12)
    inc = np.degrees(np.arccos(np.clip(cos_i, 0, 1)))
    sig = np.interp(r, *NOISE_R) * np.interp(inc, *NOISE_INC)
    out = np.where(hit, r + rng.normal(0, 1, len(r)) * sig, np.inf)
    # no return at grazing incidence, and a few beams lost anyway
    pg = np.clip((inc - GRAZING_DROP_DEG[0]) / (GRAZING_DROP_DEG[1] - GRAZING_DROP_DEG[0]), 0, 1)
    lost = hit & ((rng.random(len(r)) < pg) | (rng.random(len(r)) < DROP_BASE))
    out[lost] = np.inf
    # mixed pixels: one beam at a depth edge returns a range between the two surfaces
    fin = np.isfinite(out)
    j = np.flatnonzero(fin[:-1] & fin[1:] & (np.abs(np.diff(np.where(fin, out, 0))) > 0.3))
    j = j[rng.random(len(j)) < MIXED_P]
    if len(j):
        pick = j + (rng.random(len(j)) < 0.5)
        lo, hi = np.minimum(out[j], out[j + 1]), np.maximum(out[j], out[j + 1])
        out[pick] = lo + rng.random(len(j)) * (hi - lo)
    # isolated spikes (dust, an earlier return): shorter than the surface
    sp = np.isfinite(out) & (rng.random(len(r)) < SPIKE_P)
    out[sp] = rng.uniform(0.3, 1.0, sp.sum()) * out[sp]
    return np.where(np.isfinite(out), np.round(out / QUANTUM) * QUANTUM, np.inf).astype(np.float32)


def add_clutter(segs, route, n, rng, world_wh, clearance=0.9):
    """n pieces of furniture (desks, cabinets, chair legs) away from the route polyline and inside the world."""
    W, H = world_wh

    def dist_route(p):
        a, b = route[:-1], route[1:]
        ab = b - a
        u = np.clip(((p - a) * ab).sum(1) / np.maximum((ab**2).sum(1), 1e-9), 0, 1)
        return np.min(np.hypot(*(a + u[:, None] * ab - p).T))

    def box(cx, cy, w, h, ang):
        c = np.array([[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]])
        R = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]])
        c = c @ R.T + [cx, cy]
        return [(*c[i], *c[(i + 1) % 4]) for i in range(4)]

    extra, tries = [], 0
    while len(extra) < n and tries < 50 * n:
        tries += 1
        p = rng.uniform([0.5, 0.5], [W - 0.5, H - 0.5])
        kind = rng.random()
        size = 0.45 if kind < CHAIR_FRAC else rng.uniform(0.5, 1.6)
        if dist_route(p) < clearance + size:
            continue
        ang = rng.uniform(0, np.pi)
        if kind < CHAIR_FRAC:  # chair: four legs at the corners of a 0.45 m square
            R = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]])
            piece = []
            for q in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                c = p + R @ (np.array(q) * 0.2)
                piece += box(c[0], c[1], 0.04, 0.04, ang)
        else:  # desk or cabinet
            piece = box(p[0], p[1], size, rng.uniform(0.4, 0.9), ang)
        extra.append(piece)
    return np.vstack([segs, *[np.array(e) for e in extra]]) if extra else segs


def simulate(duration, dt, seed, wp, segs):
    """Returns the arrays written by sim_generate.py (stata layout)."""
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(os.environ.get("IRSIM_ROOT", Path(__file__).resolve().parents[2] / "ir-sim")) / "irsim_devices" / "src"))
    from irsim_devices.estimation import DiffEncoderOdometry, ImuEncoderOdometry

    rng = np.random.default_rng(seed)
    angles = ANGLE_MIN + ANGLE_INC * np.arange(N_BEAMS)
    beam_time = T_INC * np.arange(N_BEAMS)
    n = int(duration / dt)
    pose = np.r_[wp[0], np.arctan2(*(wp[1] - wp[0])[::-1])]
    wheel = DiffEncoderOdometry(TRACK, pose)
    # the PR2's wheel+IMU filter keeps the gyro bias (its heading drift, -0.30 deg/m at 0.5 m/s, equals the
    # measured bias), so no zero-velocity bias update here
    fused = ImuEncoderOdometry(TRACK, stationary_eps=-1.0, pose=pose)
    scale = rng.normal(*WHEEL_SCALE)
    k, speed, stop_until, rest_s = 1, rng.uniform(*SPEED), -1.0, 3.0
    v = w = 0.0
    gt, od, od2, imu_lo, imu_t, imu_g, imu_a, ts = [], [], [], [], [], [], [], []
    for i in range(n):
        t = i * dt
        tgt = wp[k % len(wp)]
        if np.linalg.norm(tgt - pose[:2]) < 0.6:
            k += 1
            tgt = wp[k % len(wp)]
            speed = rng.uniform(*SPEED)
            if rng.random() < STOP_P:
                stop_until = t + rng.uniform(*STOP_S)
        err = np.arctan2(tgt[1] - pose[1], tgt[0] - pose[0]) - pose[2]
        err = np.arctan2(np.sin(err), np.cos(err))
        w_cmd = np.clip(1.5 * err, -W_MAX, W_MAX)
        v_cmd = speed * max(0.0, np.cos(err)) ** 2
        if t < rest_s or t < stop_until:
            v_cmd = w_cmd = 0.0
        v = v + np.clip(v_cmd - v, -ACC_V * dt, ACC_V * dt)
        w = w + np.clip(w_cmd - w, -ACC_W * dt, ACC_W * dt)
        pose = pose + dt * np.array([v * np.cos(pose[2] + 0.5 * w * dt), v * np.sin(pose[2] + 0.5 * w * dt), w])
        moving = abs(v) > 1e-6 or abs(w) > 1e-6
        d_l = (v - w * TRACK / 2) * dt * (1 + scale - WHEEL_DIFF / 2) + rng.normal(0, WHEEL_NOISE) * moving
        d_r = (v + w * TRACK / 2) * dt * (1 + scale + WHEEL_DIFF / 2) + rng.normal(0, WHEEL_NOISE) * moving
        g = w * (1 + GYRO_SCALE) + GYRO_BIAS + rng.normal(0, GYRO_NOISE, IMU_SUB)
        acc = np.array([(v - (gt[-1][3] if gt else v)) / dt, v * w])
        a = acc + rng.normal(0, ACC_NOISE, (IMU_SUB, 2))
        for q in range(IMU_SUB):
            imu_t.append(t - dt + (q + 1) * dt / IMU_SUB)
            imu_g.append((0.0, 0.0, g[q]))
            imu_a.append((a[q, 0], a[q, 1], 9.81))
        imu_lo.append((g.mean(), *a.mean(0)))
        od.append(wheel.update(dt, d_l, d_r).copy())
        od2.append(fused.update(dt, d_l, d_r, gyro_z=float(g.mean())).copy())
        gt.append((*pose, v))
        ts.append(t)
    G = np.array(gt)[:, :3]
    # scans: beam j of scan i at t_i + beam_time[j]; body pose interpolated, laser pose = body * MOUNT
    scans = np.empty((n, N_BEAMS), np.float32)
    f = (beam_time / dt)[:, None]
    for i in range(n):
        nxt = G[i + 1] if i + 1 < n else G[i] + (G[i] - G[max(i - 1, 0)])
        body = G[i] + f * (nxt - G[i])
        scans[i] = lidar(comp(body, MOUNT[None]), segs, angles, rng)
    to_laser = lambda P: comp(np.asarray(P, float), MOUNT[None])  # noqa: E731
    stamps = np.array(ts) + rng.normal(0, STAMP_JITTER, n)
    keep = rng.random(n) >= DROP_SCAN_P
    keep[0] = True
    imu_t = np.array(imu_t)
    return {
        "t": stamps[keep],
        "gt": to_laser(G)[keep],
        "odom": to_laser(od)[keep],
        "odom_imu": to_laser(od2)[keep],
        "imu": np.array(imu_lo)[keep],
        "scans": scans[keep],
        "angles": angles,
        "beam_time": beam_time,
        "imu_t": imu_t,
        "imu_gyro": np.array(imu_g),
        "imu_acc": np.array(imu_a),
        "base_T_laser": MOUNT,
        "wheel_scale": scale,
    }
