"""A 2-D lidar + odometry simulator driven by files: an environment (walls, obstacles, a route) and a configuration
(laser, robot, odometry). Self-contained (numpy only).

    sim2d.py <env.json> <out_dir> [--config cfg.json] [--set lidar.fov_deg=180 odom.freeze_prob=0.01 ...]

Environment (sim_envs/*.json):
    {"name": "...", "walls": [[x0, y0, x1, y1], ...],      # structure: the ground truth for wall extraction
     "obstacles": [[x0, y0, x1, y1], ...],                 # clutter (boxes, columns): seen, not structure
     "arcs": [[cx, cy, r, a0_deg, a1_deg], ...],            # curved walls: counter-clockwise from a0 to a1 (structure)
     "route": [[x, y], ...], "laps": 1}                     # waypoints the robot drives through, in order
Configuration (all optional; DEFAULTS below):
    lidar:  fov_deg, beams, range, sigma (m), rate_hz, sweep (fraction of the scan period the sweep takes),
            dropout (fraction of beams lost), outlier (fraction at a random range)
    robot:  speed (m/s), turn_rate_deg (deg/s), start_heading_deg (null: towards the first waypoint)
    odom:   sigma_trans (m per sqrt m), sigma_rot (rad per sqrt rad), sigma_rot_per_m (rad per sqrt m),
            scale_error, gyro_bias_deg_s, jitter_ms (odometry stamped late/early), freeze_prob (per scan: the
            translation freezes for 2-4 scans, then catches up, as in the mit-csail log)
    seed, laps (overrides the environment's)

Writes to out_dir: scans_odom_imu_bt.bin (the SLAM input, the format cpp_frontend/run_cpp.py exports), gt.tum (the
true pose at each scan stamp, world frame), env.json, config.json, meta.json (sizes, path length, duration).
The SLAM front end starts at the zero pose; the ground truth's first pose is the world frame of that origin.
"""
from __future__ import annotations

import argparse
import copy
import json
import math
from pathlib import Path

import numpy as np

DEFAULTS = {
    "lidar": {"fov_deg": 270.0, "beams": 541, "range": 20.0, "sigma": 0.01, "rate_hz": 10.0, "sweep": 0.75,
              "dropout": 0.0, "outlier": 0.0},
    "robot": {"speed": 0.6, "turn_rate_deg": 45.0, "start_heading_deg": None},
    "odom": {"sigma_trans": 0.02, "sigma_rot": 0.03, "sigma_rot_per_m": 0.01, "scale_error": 0.0,
             "gyro_bias_deg_s": 0.0, "jitter_ms": 0.0, "freeze_prob": 0.0},
    "seed": 1,
    "laps": None,
}
DT = 0.01  # integration step (s)


def merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        out[k] = merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def set_path(cfg: dict, assignment: str):
    key, val = assignment.split("=", 1)
    d = cfg
    parts = key.split(".")
    for p in parts[:-1]:
        d = d.setdefault(p, {})
    try:
        d[parts[-1]] = json.loads(val)
    except json.JSONDecodeError:
        d[parts[-1]] = val


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def raycast(poses: np.ndarray, angles: np.ndarray, segs: np.ndarray, max_r: float) -> np.ndarray:
    """Range of each beam (one pose per beam) to the nearest segment; inf beyond max_r."""
    ox, oy = poses[:, 0:1], poses[:, 1:2]
    th = poses[:, 2] + angles
    dx, dy = np.cos(th)[:, None], np.sin(th)[:, None]
    x3, y3, x4, y4 = (segs[:, k][None] for k in range(4))
    ex, ey = x4 - x3, y4 - y3
    den = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        t = ((x3 - ox) * ey - (y3 - oy) * ex) / den
        u = ((x3 - ox) * dy - (y3 - oy) * dx) / den
    ok = (np.abs(den) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1)
    r = np.where(ok, t, np.inf).min(1)
    return np.where(r > max_r, np.inf, r)


def raycast_arcs(poses: np.ndarray, angles: np.ndarray, arcs: np.ndarray, max_r: float) -> np.ndarray:
    """Range of each beam to the nearest arc (circle pieces, counter-clockwise from a0 to a1 degrees); inf if none."""
    if not len(arcs):
        return np.full(len(poses), np.inf)
    th = poses[:, 2] + angles
    dx, dy = np.cos(th)[:, None], np.sin(th)[:, None]
    cx, cy, r = arcs[:, 0][None], arcs[:, 1][None], arcs[:, 2][None]
    a0, a1 = np.radians(arcs[:, 3])[None], np.radians(arcs[:, 4])[None]
    ox, oy = poses[:, 0:1] - cx, poses[:, 1:2] - cy
    b = dx * ox + dy * oy
    c = ox * ox + oy * oy - r * r
    disc = b * b - c
    best = np.full(disc.shape, np.inf)
    with np.errstate(invalid="ignore"):
        sq = np.sqrt(np.where(disc >= 0, disc, np.nan))
    for t in (-b - sq, -b + sq):
        px, py = ox + t * dx, oy + t * dy
        ang = np.mod(np.arctan2(py, px) - a0, 2 * np.pi)
        span = np.mod(a1 - a0, 2 * np.pi)
        span = np.where(span == 0, 2 * np.pi, span)
        ok = (t > 1e-6) & (ang <= span) & np.isfinite(t)
        best = np.where(ok & (t < best), t, best)
    rr = best.min(1)
    return np.where(rr > max_r, np.inf, rr)


def drive(route: np.ndarray, laps: int, speed: float, wmax: float, h0: float | None):
    """True trajectory at DT: turn in place towards the next waypoint, then drive at speed while steering onto it."""
    pts = np.concatenate([route] + [route[1:]] * (laps - 1)) if laps > 1 else route
    x, y = pts[0]
    th = math.atan2(pts[1, 1] - y, pts[1, 0] - x) if h0 is None else math.radians(h0)
    T = [(0.0, x, y, th)]
    t = 0.0
    for wx, wy in pts[1:]:
        for _ in range(200000):
            dxw, dyw = wx - x, wy - y
            dist = math.hypot(dxw, dyw)
            if dist < 0.05:
                break
            err = wrap(math.atan2(dyw, dxw) - th)
            if abs(err) > math.radians(15):  # turn in place
                w, v = math.copysign(wmax, err), 0.0
            else:
                w, v = float(np.clip(2.0 * err, -wmax, wmax)), min(speed, dist / DT)
            th = wrap(th + w * DT)
            x, y = x + v * DT * math.cos(th), y + v * DT * math.sin(th)
            t += DT
            T.append((t, x, y, th))
    return np.array(T)


def interp_pose(T: np.ndarray, tq: np.ndarray) -> np.ndarray:
    x = np.interp(tq, T[:, 0], T[:, 1])
    y = np.interp(tq, T[:, 0], T[:, 2])
    th = np.interp(tq, T[:, 0], np.unwrap(T[:, 3]))
    return np.c_[x, y, wrap(th)]


def odometry(T: np.ndarray, o: dict, rng) -> np.ndarray:
    """Noisy dead reckoning at DT from the true increments (body frame): scale error, random walk in translation and
    heading (variance proportional to the distance / angle travelled), a gyro bias."""
    n = len(T)
    od = np.zeros((n, 3))
    od[0] = T[0, 1:]
    bias = math.radians(o["gyro_bias_deg_s"])
    for k in range(1, n):
        c, s = math.cos(T[k - 1, 3]), math.sin(T[k - 1, 3])
        dx, dy = T[k, 1] - T[k - 1, 1], T[k, 2] - T[k - 1, 2]
        ds = c * dx + s * dy
        dth = wrap(T[k, 3] - T[k - 1, 3])
        ds_o = ds * (1 + o["scale_error"]) + rng.normal(0, o["sigma_trans"] * math.sqrt(abs(ds)))
        dth_o = (dth + rng.normal(0, o["sigma_rot"] * math.sqrt(abs(dth)) + o["sigma_rot_per_m"] * math.sqrt(abs(ds)))
                 + bias * (T[k, 0] - T[k - 1, 0]))
        th = od[k - 1, 2]
        od[k] = (od[k - 1, 0] + ds_o * math.cos(th + 0.5 * dth_o), od[k - 1, 1] + ds_o * math.sin(th + 0.5 * dth_o),
                 wrap(th + dth_o))
    return od


def simulate(env: dict, cfg: dict) -> dict:
    rng = np.random.default_rng(cfg["seed"])
    L, R, O = cfg["lidar"], cfg["robot"], cfg["odom"]
    walls = np.array(env.get("walls", []), float).reshape(-1, 4)
    obst = np.array(env.get("obstacles", []), float).reshape(-1, 4)
    segs = np.concatenate([walls, obst])
    arcs = np.array(env.get("arcs", []), float).reshape(-1, 5)
    laps = int(cfg["laps"] or env.get("laps", 1))
    T = drive(np.array(env["route"], float), laps, R["speed"], math.radians(R["turn_rate_deg"]), R["start_heading_deg"])
    period = 1.0 / L["rate_hz"]
    stamps = np.arange(0.0, T[-1, 0] - period, period)
    nb = int(L["beams"])
    fov = math.radians(L["fov_deg"])
    angles = -fov / 2 + fov * np.arange(nb) / max(nb - 1, 1)
    beam_time = L["sweep"] * period * np.arange(nb) / max(nb - 1, 1)
    scans = np.empty((len(stamps), nb), np.float32)
    for i, t0 in enumerate(stamps):
        P = interp_pose(T, t0 + beam_time)  # the robot moves during the sweep
        r = np.minimum(raycast(P, angles, segs, L["range"]), raycast_arcs(P, angles, arcs, L["range"]))
        hit = np.isfinite(r)
        r[hit] += rng.normal(0, L["sigma"], hit.sum())
        if L["outlier"] > 0:
            bad = rng.random(nb) < L["outlier"]
            r = np.where(bad, rng.uniform(0.3, L["range"], nb), r)
        if L["dropout"] > 0:
            r = np.where(rng.random(nb) < L["dropout"], np.inf, r)
        scans[i] = r
    od_dense = odometry(T, O, rng)
    # odometry at each stamp, possibly read with a timing error
    tq = stamps + (rng.normal(0, O["jitter_ms"] / 1e3, len(stamps)) if O["jitter_ms"] > 0 else 0.0)
    od = np.c_[np.interp(tq, T[:, 0], od_dense[:, 0]), np.interp(tq, T[:, 0], od_dense[:, 1]),
               wrap(np.interp(tq, T[:, 0], np.unwrap(od_dense[:, 2])))]
    if O["freeze_prob"] > 0:  # the translation freezes for a few scans, then the whole motion arrives at once
        k = 1
        while k < len(od) - 5:
            if rng.random() < O["freeze_prob"]:
                m = int(rng.integers(2, 5))
                od[k:k + m, :2] = od[k - 1, :2]
                k += m
            k += 1
    gt = interp_pose(T, stamps)
    return {"stamps": stamps, "angles": angles, "beam_time": beam_time, "scans": scans, "odom": od, "gt": gt,
            "period": period, "path_m": float(np.sum(np.hypot(np.diff(T[:, 1]), np.diff(T[:, 2])))),
            "duration_s": float(T[-1, 0]), "walls": walls, "obstacles": obst, "arcs": arcs}


def odom_relative(od: np.ndarray) -> np.ndarray:  # as cpp_frontend/run_cpp.py: the front end starts at zero
    c, s = np.cos(od[0, 2]), np.sin(od[0, 2])
    dx, dy = od[:, 0] - od[0, 0], od[:, 1] - od[0, 1]
    return np.c_[c * dx + s * dy, -s * dx + c * dy, wrap(od[:, 2] - od[0, 2])]


def write(out: Path, env: dict, cfg: dict, r: dict):
    out.mkdir(parents=True, exist_ok=True)
    n, nb = r["scans"].shape
    with open(out / "scans_odom_imu_bt.bin", "wb") as f:
        np.array([n, nb], "<i4").tofile(f)
        np.array([r["period"]], "<f8").tofile(f)
        r["stamps"].astype("<f8").tofile(f)
        r["angles"].astype("<f8").tofile(f)
        r["beam_time"].astype("<f8").tofile(f)
        r["scans"].astype("<f4").tofile(f)
        odom_relative(r["odom"]).astype("<f8").tofile(f)
    with open(out / "gt.tum", "w") as f:
        for t, (x, y, th) in zip(r["stamps"], r["gt"]):
            f.write(f"{t:.6f} {x:.6f} {y:.6f} 0 0 0 {math.sin(th / 2):.9f} {math.cos(th / 2):.9f}\n")
    (out / "env.json").write_text(json.dumps(env, indent=1))
    (out / "config.json").write_text(json.dumps(cfg, indent=1))
    meta = {"env": env.get("name"), "scans": n, "beams": nb, "path_m": round(r["path_m"], 2),
            "duration_s": round(r["duration_s"], 2), "walls": len(r["walls"]), "obstacles": len(r["obstacles"]),
            "arcs": len(r["arcs"])}
    (out / "meta.json").write_text(json.dumps(meta, indent=1))
    return meta


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("env")
    ap.add_argument("out")
    ap.add_argument("--config")
    ap.add_argument("--set", nargs="*", default=[])
    a = ap.parse_args()
    env = json.loads(Path(a.env).read_text())
    cfg = merge(DEFAULTS, json.loads(Path(a.config).read_text()) if a.config else {})
    for s in a.set:
        set_path(cfg, s)
    print(json.dumps(write(Path(a.out), env, cfg, simulate(env, cfg))))


if __name__ == "__main__":
    main()
