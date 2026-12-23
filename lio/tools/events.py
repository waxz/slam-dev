#!/usr/bin/env python3
"""Events in a lidar-inertial recording and a run on it: sudden changes and warnings, each with when, what, how much.

    python lio/tools/events.py REC.lid [--run RUN_DIR] [--gt GT] [--scene scene.npz] [--json out.json]

The diagnosis tools (diagnose.py, analyze.py) explain a failure after the fact; this lists the moments worth looking
at, for a viewer to jump to and replay from (viser-webui's Events tab). Every detector is an outside view with a robust
threshold: the median plus k times the median absolute deviation (MAD) of the same signal over the recording, with a
floor, so a calm recording yields few events and a rough one is judged against itself.

  source     kind                 what
  imu        jolt                 | |acc| - g | above its threshold (an impact, a footstep, a drop)
             fast_turn            |gyro| above its threshold
             imu_gap              two IMU samples more than 3x the median period apart
             imu_saturation       a sample at an axis's extreme, repeated (a flat top)
  lidar      frame_gap            two frames more than 1.5x the median period apart
             points_drop          a frame with under half the points of the last 5 s
             scene_change         the median range halves (or doubles) within a second (a door, a corridor, a stairwell)
             weak_geometry        (with a scene) the weakest direction under 10 % of the strongest, or the vertical share
                                  under 0.1: the scene cannot constrain the pose fully
  odom       odom_jump            a wheel-odometry step larger than its speed allows
             odom_stall           wheel odometry still while the IMU turns
             odom_gap             wheel-odometry messages far apart
  estimate   pose_jump            (with a run) the position departs from the constant-velocity prediction by > 0.2 m
             rotation_jump        the estimated turn between poses disagrees with the gyro's by > 5 deg
             speed_spike          estimated speed above its threshold
             flag_<name>          the front end's own flags (degenerate, few_matches, slow, no_points, diverging, imu_gap)
             sigma_jump           the position sigma jumps by 5x
  truth      drift_<component>    (with a run and a ground truth) the drift over 2 s windows (horizontal, vertical,
                                  heading) rises above 3x its first 20 s and a floor

Detections closer than 1 s of the same kind are merged into one event (start, end, peak). Severity: bad (a jump, a
gap, divergence, a drift onset), warn (the rest of the estimate's and the data's problems), info (fast turns, scene
changes).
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

SEVERITY = {"jolt": "warn", "fast_turn": "info", "imu_gap": "bad", "imu_saturation": "bad", "frame_gap": "bad",
            "points_drop": "warn", "scene_change": "info", "weak_geometry": "warn", "odom_jump": "bad", "odom_stall": "warn",
            "odom_gap": "warn", "pose_jump": "bad", "rotation_jump": "bad", "speed_spike": "warn", "sigma_jump": "warn",
            "flag_diverging": "bad", "flag_no_points": "bad", "flag_lost": "bad", "flag_degenerate": "warn", "flag_few_matches": "warn",
            "flag_slow": "info", "flag_imu_gap": "bad", "drift_horizontal_m": "bad", "drift_vertical_m": "bad",
            "drift_heading_deg": "bad"}


def robust(x, k, floor):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    if not len(x):
        return floor
    med = np.median(x)
    return max(med + k * 1.4826 * np.median(np.abs(x - med)), floor)


def merge(t, val, kind, source, thr, unit, desc, gap=1.0):
    """detections (stamps t, values val) -> events, one per run of detections closer than gap"""
    t, val = np.asarray(t, float), np.asarray(val, float)
    out = []
    if not len(t):
        return out
    o = np.argsort(t)
    t, val = t[o], val[o]
    cuts = np.flatnonzero(np.diff(t) > gap)
    for a, b in zip(np.r_[0, cuts + 1], np.r_[cuts, len(t) - 1]):
        k = a + int(np.argmax(np.abs(val[a:b + 1])))
        out.append({"t": float(t[a]), "t_end": float(t[b]), "t_peak": float(t[k]), "kind": kind, "source": source,
                    "severity": SEVERITY.get(kind, "warn"), "value": float(val[k]), "threshold": float(thr), "unit": unit,
                    "count": int(b - a + 1), "text": desc(float(val[k]))})
    return out


def read(L):
    imu, odom = [], []
    for kind, _s, _t, p in L.records():
        if kind == lid.IMU:
            imu.append(struct.unpack_from("<d3d3d", p))
        elif kind == lid.ODOM:
            odom.append(struct.unpack_from("<d3d4d", p))
    n = len(L.lidar_offsets)
    st, npts, mr = np.zeros(n), np.zeros(n), np.zeros(n)
    for i in range(n):
        s, _te, P = L.frame(i)
        st[i], npts[i] = s, len(P)
        k = P[:: max(1, len(P) // 2000)]
        mr[i] = float(np.median(np.sqrt(k["x"].astype(float) ** 2 + k["y"] ** 2 + k["z"] ** 2))) if len(k) else np.nan
    return np.array(imu), np.array(odom), st, npts, mr


def detect_imu(I):
    ev = []
    if not len(I):
        return ev
    t, g, a = I[:, 0], I[:, 1:4], I[:, 4:7]
    an = np.linalg.norm(a, axis=1)
    jolt = np.abs(an - np.median(an))
    thr = robust(jolt, 8, 3.0)
    m = jolt > thr
    ev += merge(t[m], jolt[m], "jolt", "imu", thr, "m/s²", lambda v: f"specific force off gravity by {v:.1f} m/s² (an impact)")
    gn = np.linalg.norm(g, axis=1)
    thr = robust(gn, 8, 1.5)
    m = gn > thr
    ev += merge(t[m], gn[m], "fast_turn", "imu", thr, "rad/s", lambda v: f"turning at {np.degrees(v):.0f}°/s")
    dt = np.diff(t)
    thr = 3 * np.median(dt)
    m = dt > thr
    ev += merge(t[1:][m], dt[m], "imu_gap", "imu", thr, "s", lambda v: f"no IMU for {1e3 * v:.0f} ms")
    for k, (x, name) in enumerate([(a[:, j], f"acc {'xyz'[j]}") for j in range(3)] + [(g[:, j], f"gyro {'xyz'[j]}") for j in range(3)]):
        ax = np.abs(x)
        top = ax.max()
        at = np.abs(ax - top) < 1e-9
        if at.sum() > 3 and top > 0:
            ev += merge(t[at], x[at], "imu_saturation", "imu", top, "", lambda v, name=name: f"{name} at its extreme {v:.2f} (a flat top)")
    return ev


def detect_lidar(st, npts, mr, S=None, snames=None):
    ev = []
    if len(st) < 3:
        return ev
    dt = np.diff(st)
    thr = 1.5 * np.median(dt)
    m = dt > thr
    ev += merge(st[1:][m], dt[m], "frame_gap", "lidar", thr, "s", lambda v: f"no lidar frame for {1e3 * v:.0f} ms")
    per = np.median(dt)
    w = max(3, int(round(5.0 / per)))
    ref = np.array([np.median(npts[max(0, i - w):i]) if i else npts[0] for i in range(len(npts))])
    ratio = npts / np.maximum(ref, 1)
    m = ratio < 0.5
    ev += merge(st[m], ratio[m], "points_drop", "lidar", 0.5, "× usual",
                lambda v: f"{100 * v:.0f} % of the points of the last 5 s")
    k = max(1, int(round(1.0 / per)))
    lr = np.log(np.maximum(mr, 1e-3))
    ch = np.r_[np.zeros(k), lr[k:] - lr[:-k]]
    m = np.abs(ch) > np.log(2)
    ev += merge(st[m], np.exp(ch[m]), "scene_change", "lidar", 2.0, "× range",
                lambda v: f"median range ×{v:.2f} within a second ({'a smaller' if v < 1 else 'a larger'} space)")
    if S is not None:
        t = S[:, 0]
        ratio = S[:, snames.index("weak_strong_ratio")]
        vert = S[:, snames.index("vertical_info_share")]
        bad = (ratio < 0.1) | (vert < 0.1)
        v = np.minimum(ratio, vert)
        ev += merge(t[bad], v[bad], "weak_geometry", "lidar", 0.1, "",
                    lambda x: f"the scene constrains one direction weakly (weakest/strongest or vertical share {x:.2f})", gap=2.0)
    return ev


def detect_odom(O, I):
    ev = []
    if len(O) < 3:
        return ev
    t, p = O[:, 0], O[:, 1:4]
    dt = np.diff(t)
    step = np.linalg.norm(np.diff(p, axis=0), axis=1)
    sp = step / np.maximum(dt, 1e-3)
    vmax = robust(sp, 8, 1.0)
    m = step > vmax * dt + 0.2
    ev += merge(t[1:][m], step[m], "odom_jump", "odom", 0.2, "m", lambda v: f"odometry jumped {v:.2f} m in one step")
    thr = max(5 * np.median(dt), 0.3)
    m = dt > thr
    ev += merge(t[1:][m], dt[m], "odom_gap", "odom", thr, "s", lambda v: f"no odometry for {v:.2f} s")
    if len(I):
        gz = np.interp(t[1:], I[:, 0], np.linalg.norm(I[:, 1:4], axis=1))
        m = (step < 1e-4) & (gz > 0.3)
        ev += merge(t[1:][m], gz[m], "odom_stall", "odom", 0.3, "rad/s", lambda v: f"odometry still while turning at {np.degrees(v):.0f}°/s", gap=0.5)
    return ev


def detect_estimate(run, I):
    ev = []
    run = Path(run)
    tj = run / "traj.tum"
    if tj.exists() and tj.stat().st_size:
        t, T = ate.load(tj)
        if len(t) > 5:
            P = T[:, :3, 3]
            dt = np.diff(t)
            v = np.diff(P, axis=0) / np.maximum(dt, 1e-3)[:, None]
            pred = P[1:-1] + v[:-1] * dt[1:, None]
            dev = np.linalg.norm(P[2:] - pred, axis=1)
            m = dev > 0.2
            ev += merge(t[2:][m], dev[m], "pose_jump", "estimate", 0.2, "m", lambda x: f"position {x:.2f} m off the constant-velocity prediction")
            sp = np.linalg.norm(v, axis=1)
            thr = robust(sp, 10, 3.0)
            m = sp > thr
            ev += merge(t[1:][m], sp[m], "speed_spike", "estimate", thr, "m/s", lambda x: f"estimated speed {x:.1f} m/s")
            if len(I):
                ang = np.array([ate.rot_angle(T[k][:3, :3].T @ T[k + 1][:3, :3]) for k in range(len(t) - 1)])
                cum = np.r_[0, np.cumsum(np.linalg.norm(I[1:, 1:4], axis=1) * np.diff(I[:, 0]))]
                gyro = np.degrees(np.interp(t[1:], I[:, 0], cum) - np.interp(t[:-1], I[:, 0], cum))
                dis = ang - gyro  # the estimate turned more than the gyro allows
                m = dis > 5.0
                ev += merge(t[1:][m], dis[m], "rotation_jump", "estimate", 5.0, "°", lambda x: f"turned {x:.1f}° more than the gyro between two poses")
    dj = run / "diag.jsonl"
    if dj.exists():
        D = [json.loads(s) for s in dj.read_text().splitlines() if s.strip()]
        if D:
            ts = np.array([d["stamp"] for d in D])
            for name in ("degenerate", "few_matches", "slow", "no_points", "diverging", "imu_gap", "lost"):
                m = np.array([name in d.get("flag_names", []) for d in D])
                if m.any():
                    ev += merge(ts[m], np.ones(m.sum()), f"flag_{name}", "estimate", 1, "",
                                lambda x, name=name: f"the front end flagged {name.replace('_', ' ')}", gap=1.0)
            sg = np.array([max(d.get("sigma_p", [0, 0, 0])) for d in D])
            ok = sg > 0
            if ok.sum() > 5:
                r = np.r_[1, sg[1:] / np.maximum(sg[:-1], 1e-9)]
                m = ok & (r > 5) & (sg < 0.9)  # not the initial prior
                ev += merge(ts[m], r[m], "sigma_jump", "estimate", 5, "×", lambda x: f"position sigma grew ×{x:.0f} in one scan")
    return ev


def detect_truth(run, gt):
    import diagnose  # noqa: E402  (here: only with a ground truth)

    ev = []
    tj = Path(run) / "traj.tum"
    if not tj.exists():
        return ev
    E, names = diagnose.decompose(ate.load(tj), ate.load(Path(gt)), 2.0)
    t = E[:, 0]
    calm = t < t[0] + 20
    floors = {"horizontal_m": 0.1, "vertical_m": 0.1, "heading_deg": 3.0}  # above the 10 Hz ground truth's own noise over 2 s
    for k, n in enumerate(names[1:4], 1):
        x = E[:, k]
        thr = max(3 * np.median(x[calm]), floors[n])
        m = x > thr
        unit = "°" if n.endswith("deg") else "m"
        ev += merge(t[m], x[m], f"drift_{n}", "truth", thr, unit,
                    lambda v, n=n, unit=unit: f"{n.split('_')[0]} drift {v:.2f} {unit} per 2 s against the ground truth", gap=2.0)
    return ev


def detect(rec, run=None, gt=None, scene=None):
    L = lid.LidFile(rec)
    I, O, st, npts, mr = read(L)
    S = snames = None
    if scene and Path(scene).exists():
        z = np.load(scene)
        S, snames = z["S"], list(z["names"])
    ev = detect_imu(I) + detect_lidar(st, npts, mr, S, snames) + detect_odom(O, I)
    if run:
        ev += detect_estimate(run, I)
        if gt:
            ev += detect_truth(run, gt)
    t0 = float(st[0]) if len(st) else (float(I[0, 0]) if len(I) else 0.0)
    ev.sort(key=lambda e: e["t"])
    for i, e in enumerate(ev):
        e["id"], e["t_rel"], e["t_end_rel"] = i, round(e["t"] - t0, 3), round(e["t_end"] - t0, 3)
    dur = float(st[-1] - st[0]) if len(st) > 1 else 0.0
    counts = {}
    for e in ev:
        counts[e["kind"]] = counts.get(e["kind"], 0) + 1
    return {"recording": str(rec), "run": str(run) if run else None, "gt": str(gt) if gt else None, "t0": t0,
            "duration_s": dur, "counts": counts, "events": ev,
            "sources": sorted({e["source"] for e in ev}), "has_scene": S is not None}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("rec"), ap.add_argument("--run"), ap.add_argument("--gt"), ap.add_argument("--scene"), ap.add_argument("--json")
    a = ap.parse_args(argv)
    r = detect(a.rec, a.run, a.gt, a.scene)
    if a.json:
        Path(a.json).write_text(json.dumps(r, indent=1))
    print(f"{len(r['events'])} events over {r['duration_s']:.0f} s: " + ", ".join(f"{k} {v}" for k, v in sorted(r["counts"].items())))
    for e in r["events"][:40]:
        print(f"  {e['t_rel']:7.2f}–{e['t_end_rel']:7.2f} s  {e['severity']:4s} {e['source']:8s} {e['kind']:20s} {e['text']}")


if __name__ == "__main__":
    sys.exit(main())
