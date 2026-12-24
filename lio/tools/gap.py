#!/usr/bin/env python3
"""Why does system A score worse than system B? A gap of a centimetre or two between two *working* systems (analyze.py explains failures).

    python lio/tools/gap.py lio/cases/gap_ncd_math_hard.json --out DIR [--a slam3d] [--b "GLIM full"] [--win 5]

The case names the recording's IMU, the ground truth and the systems, each with its runs. Steps, each guarding against a mistake we made:
  1 reference   what the ground truth is good for: its body tilt and orientation noise against the consensus of the systems. Only its positions
                are used afterwards; "world" orientation is the systems' consensus, laid on the truth by positions.
  2 stamps      every pose is brought to the truth's instants with the gyro. Linear interpolation of 10 Hz poses adds centimetres of false drift.
  3 noise       ATE of every run. Is the gap larger than what repeats of one system give?
  4 shared      error = shared + own. Shared: the mean error of the *other* systems (truth, sensor, calibration). Only the own part can be improved.
  5 episodes    A minus B in position, smoothed over 3 s: when is it larger than the run-to-run noise, in which component, and what share of the gap
                (in squared error, which adds up over time) falls there?
  6 tests       repair: A with B's positions inside the episode only; and the reverse, B spoiled with A's: a cause does both. Who else has it: the
                correlation of every other system's deviation there; a system that shares it shares the design property. Place or time: is the
                deviation the same when the robot comes back? Then the map is warped; otherwise the motion estimate drifts.
  7 mechanism   is a vertical cause carried by a wrong tilt (small angle times distance walked) or by the matching? Oracle: A's steps turned by the tilt
                between A and B; if the gap closes, tilt is the mechanism. And is that tilt visible in the accelerometer, which needs neither B nor
                the truth? Its noise decides whether it could repair it.
  8 conditions  what was different there (turn rate, IMU jolt; with a scene file: range, points, geometry).
  9 variants    --variant NAME=GLOB: runs of A with one thing changed, judged by the deviation inside the episodes, not by the total score alone.
Writes DIR/gap.json, gap.md, gap.png."""
from __future__ import annotations

import argparse
import glob
import json
import sys
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation as Rot

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ate  # noqa: E402

FLOOR = 0.003  # m: differences below this are not looked at
tr = lambda A: np.swapaxes(A, -1, -2)
logm = lambda R: Rot.from_matrix(R).as_rotvec()
rms = lambda e: float(np.sqrt((np.atleast_2d(e) ** 2).sum(-1).mean()))


def mean_rot(Q):
    U, _, V = np.linalg.svd(np.sum(Q, 0))
    return U @ np.diag([1, 1, np.sign(np.linalg.det(U @ V))]) @ V


# ---- 2: poses at given instants
class Gyro:
    """Rotation between any two instants from the gyro (biases are irrelevant over a tenth of a second)."""

    def __init__(self, t, w):
        self.t, dt = t, np.diff(t)
        q = Rot.from_rotvec(0.5 * (w[1:] + w[:-1]) * dt[:, None]).as_matrix()
        C = np.empty((len(t), 3, 3))
        C[0] = np.eye(3)
        for k in range(len(q)):
            C[k + 1] = C[k] @ q[k]
        self.C, self.w = C, w

    def at(self, t):
        k = np.clip(np.searchsorted(self.t, t, side="right") - 1, 0, len(self.t) - 2)
        return self.C[k] @ Rot.from_rotvec(self.w[k] * (t - self.t[k])[:, None]).as_matrix()


def at_stamps(est, t, gyro=None, max_gap=0.35):
    """(valid, positions, rotations) of a trajectory (IMU body) at the instants t. The gyro shapes the rotation between two poses; the poses hold
    its ends. Without a gyro: slerp."""
    te, Te = est
    k = np.clip(np.searchsorted(te, t, side="right") - 1, 0, len(te) - 2)
    ok = (t >= te[0] - 1e-6) & (t <= te[-1] + 1e-6) & (te[k + 1] - te[k] < max_gap)
    f = np.clip((t - te[k]) / (te[k + 1] - te[k]), 0, 1)
    A, B = Te[k][:, :3, :3], Te[k + 1][:, :3, :3]
    if gyro is None:
        R = A @ Rot.from_rotvec(f[:, None] * logm(tr(A) @ B)).as_matrix()
    else:
        Ca, Cb, C = gyro.at(te[k]), gyro.at(te[k + 1]), gyro.at(t)
        a, b = A @ tr(Ca) @ C, B @ tr(Cb) @ C
        R = a @ Rot.from_rotvec(f[:, None] * logm(tr(a) @ b)).as_matrix()
    return ok, CubicSpline(te, Te[:, :3, 3])(t), R


def align(p, R, G):
    W, s = ate.umeyama(p, G)
    return p @ W.T + s, W @ R


def load_systems(case, base, gt, gyro):
    """name -> [(p, R) per run], all at the same instants of the truth and laid on it by positions"""
    t, G = gt[0], gt[1][:, :3, 3]
    raw, ok = {}, np.ones(len(t), bool)
    for s in case["systems"]:
        files = sorted(f for g in s["files"] for f in glob.glob(str(base / Path(g).expanduser())))
        if not files:
            raise SystemExit(f"{s['name']}: no files match {s['files']}")
        raw[s["name"]] = []
        for f in files:
            v, p, R = at_stamps(ate.load(Path(f)), t, gyro)
            ok &= v
            raw[s["name"]].append((p, R))
    return ok, {n: [align(p[ok], R[ok], G[ok]) for p, R in v] for n, v in raw.items()}


# ---- 1
def consensus(S):
    """Orientation: the mean over systems (each system one vote, whatever its number of runs)."""
    per = [np.array([mean_rot(np.array([r[1][j] for r in v])) for j in range(len(v[0][0]))]) if len(v) > 1 else v[0][1] for v in S.values()]
    return np.array([mean_rot(np.array([p[j] for p in per])) for j in range(len(per[0]))])


def reference_check(Rc, Rg):
    B = mean_rot(tr(Rc) @ Rg)
    r = np.degrees(np.linalg.norm(logm(tr(Rc @ B) @ Rg), axis=1))
    return {"tilt_deg": float(np.degrees(np.linalg.norm(logm(B[None])[0]))), "tilt_vector_deg": np.degrees(logm(B[None])[0]).round(2).tolist(),
            "orientation_noise_deg": float(np.median(r))}


# ---- 4
def shared_own(S, G):
    """Error of each system split into what the others have too and its own part. A pair of systems of one family votes once: see `family`."""
    E = {n: np.mean([p for p, _ in v], 0) - G for n, v in S.items()}
    out = {}
    for n in E:
        others = [E[m] for m in E if m != n and family(m) != family(n)]
        if not others:
            continue
        s = np.mean(others, 0)
        out[n] = {"total_m": rms(E[n]), "shared_m": rms(s), "own_m": rms(E[n] - s), "own_horizontal_m": rms((E[n] - s)[:, :2]),
                  "own_vertical_m": rms((E[n] - s)[:, 2:]), "correlation": float((E[n] * s).sum() / np.sqrt((E[n] ** 2).sum() * (s**2).sum()))}
    return out


def family(name):
    return name.split()[0].lower()


# ---- 5
def drift(t, p, R, Rc, win):
    """Displacement over `win` s as the system saw it, in the consensus' axes at the window's start: its own accumulated heading does not count."""
    j = np.searchsorted(t, t + win - 1e-6)
    i = np.flatnonzero(j < len(t))
    i = i[t[j[i]] - t[i] < win + 0.25]
    return i, j[i], np.einsum("nij,nj->ni", Rc[i] @ tr(R[i]), p[j[i]] - p[i])


def ate_of(x, G):
    return rms(align(x[0], x[1], G)[0] - G)


def mean_error(v, G):
    return np.mean([p for p, _ in v], 0) - G


def onto(p, q, scale=0.01, iters=30):
    """p laid on q rigidly by the instants where they agree (Geman-McClure). An ordinary fit would spread one bump over the whole path."""
    w, x = np.ones(len(p)), p
    for _ in range(iters):
        a, b = w @ p / w.sum(), w @ q / w.sum()
        U, _, V = np.linalg.svd((q - b).T @ (w[:, None] * (p - a)))
        W = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ V))]) @ V
        x = (p - a) @ W.T + b
        w = 1 / (1 + ((x - q) ** 2).sum(1) / scale**2) ** 2 + 1e-6
    return x


def mean_path(v):
    return np.mean([p for p, _ in v], 0)


def smooth(t, x, win):
    """Centred moving average over `win` s"""
    c = np.concatenate([np.zeros((1, x.shape[1])), np.cumsum(x, 0)])
    a, b = np.searchsorted(t, t - win / 2), np.searchsorted(t, t + win / 2, side="right")
    return (c[b] - c[a]) / (b - a)[:, None]


PARTS = {"horizontal": [0, 1], "vertical": [2]}


def episodes(t, S, a, b, G, win=3.0, k=2.0, min_s=4.0):
    ea, eb = mean_error(S[a], G), mean_error(S[b], G)
    d = smooth(t, onto(mean_path(S[a]), mean_path(S[b])) - mean_path(S[b]), win)
    spread = np.sqrt(sum(smooth(t, np.array([p for p, _ in S[n]]).var(0, ddof=1), win) if len(S[n]) > 1 else 0 for n in (a, b)) + FLOOR**2 + 0 * d)
    total = float((ea**2).sum() - (eb**2).sum())
    out = []
    for part, c in PARTS.items():
        x, noise = np.linalg.norm(d[:, c], axis=1), np.linalg.norm(spread[:, c], axis=1)
        on = x > np.maximum(k * np.median(noise), np.maximum(k * noise, 0.01))
        q = 0
        while q < len(t):
            if not on[q]:
                q += 1
                continue
            e = q
            while e + 1 < len(t) and (on[e + 1] or on[e + 1:np.searchsorted(t, t[e] + 2.0)].any()):
                e += 1
            while not on[e]:
                e -= 1
            if t[e] - t[q] >= min_s:
                m = slice(q, e + 1)
                pk = q + int(np.argmax(x[m]))
                share = float((ea[m][:, c] ** 2).sum() - (eb[m][:, c] ** 2).sum())
                on_ = pk
                while on_ > 0 and x[on_] > 0.3 * x[pk]:
                    on_ -= 1
                out.append({"component": part, "from_s": float(t[q] - t[0]), "to_s": float(t[e] - t[0]), "i0": q, "i1": e + 1, "onset_s": float(t[on_] - t[0]),
                            "peak_s": float(t[pk] - t[0]), "peak_m": float(x[pk]), "peak_vector_m": d[pk].round(4).tolist(), "share_of_gap": share / total if total > 0 else None})
            q = e + 1
    return out, d, spread


# ---- 6
def worth(S, a, b, G, ev):
    A, B = S[a], S[b]
    pb = mean_path(B)
    pa = onto(mean_path(A), pb)

    def score(p):
        W, s = ate.umeyama(p, G)
        return rms(p @ W.T + s - G)
    base = score(pa), score(pb)

    def both(sel):
        x, y = pa.copy(), pb.copy()
        for e in sel:
            c, m = PARTS[e["component"]], slice(e["i0"], e["i1"])
            x[m, c[0]:c[-1] + 1], y[m, c[0]:c[-1] + 1] = pb[m, c[0]:c[-1] + 1], pa[m, c[0]:c[-1] + 1]
        return float(base[0] - score(x)), float(score(y) - base[1])
    for e in ev:
        e["repair_saves_m"], e["spoil_costs_m"] = both([e])
        e["is_cause"] = bool(min(e["repair_saves_m"], e["spoil_costs_m"]) > 0.05 * max(base[0] - base[1], 1e-9) and min(e["repair_saves_m"], e["spoil_costs_m"]) > 2e-4)
    causes = [e for e in ev if e["is_cause"]]
    return {"causes_repaired_saves_m": both(causes)[0], "causes_spoil_costs_m": both(causes)[1], "all_repaired_saves_m": both(ev)[0], "mean_run_gap_m": float(base[0] - base[1])} if ev else None


def who_else(t, S, a, b, G, ev, win=3.0):
    """Per episode: slope of the other system's deviation from B on A's (1: the same deviation, 0: nothing of it)"""
    pb = mean_path(S[b])
    D = {n: smooth(t, onto(mean_path(v), pb) - pb, win) for n, v in S.items() if n != b}
    da = D.pop(a)
    for e in ev:
        m, c = slice(e["i0"], e["i1"]), PARTS[e["component"]]
        x = da[m][:, c]
        e["also_in"] = {n: float((v[m][:, c] * x).sum() / (x**2).sum()) for n, v in D.items()}


def place_or_time(t, d, G, ev=None, near=1.5, apart=30.0):
    """At revisits (within `near` m, `apart` s later; with `ev`: at least one of the two instants inside a cause): rms change of the deviation, against that of unrelated instants. Small ratio: tied to the place."""
    s = np.arange(0, len(t), max(1, len(t) // 1200))
    D = np.linalg.norm(G[s][:, None] - G[s][None], axis=2)
    i, j = np.where((D < near) & (t[s][None] - t[s][:, None] > apart))
    if len(i) < 30:
        return None
    out = {}
    for part, c in PARTS.items():
        x, I, J = d[s][:, c], i, j
        if ev is not None:
            on = np.zeros(len(t), bool)
            for e in ev:
                if e["component"] == part:
                    on[e["i0"]:e["i1"]] = True
            g = on[s][i] | on[s][j]
            if g.sum() < 30:
                continue
            I, J = i[g], j[g]
        i_, j_ = I, J
        out[part] = float(rms(x[i_] - x[j_]) / (np.sqrt(2 * x.var(0).sum()) + 1e-12))
    return out


# ---- 7
def mean_rotations(v):
    return np.array([mean_rot(np.array([r[1][j] for r in v])) for j in range(len(v[0][0]))]) if len(v) > 1 else v[0][1]


def up_from_imu(t, p, R, imu, gyro, win):
    """Specific force in the estimate's world, averaged over `win` s, minus the estimate's own mean acceleration: the direction the IMU calls up"""
    ti, _, acc = imu
    ok = (ti > t[0] + 0.05) & (ti < t[-1] - 0.05)
    ti, acc = ti[ok], acc[ok]
    M = np.tile(np.eye(4), (len(t), 1, 1))
    M[:, :3, :3], M[:, :3, 3] = R, p
    F = np.einsum("nij,nj->ni", at_stamps((t, M), ti, gyro)[2], acc)
    dt = np.diff(ti, prepend=ti[0] - np.median(np.diff(ti)))
    C, T = np.r_[np.zeros((1, 3)), np.cumsum(F * dt[:, None], 0)], np.r_[0, np.cumsum(dt)]
    v = smooth(t, CubicSpline(t, smooth(t, p, 0.5))(t, 1), 0.5)
    lo, hi = np.clip(t - win / 2, t[0], t[-1]), np.clip(t + win / 2, t[0], t[-1])
    i, j = np.searchsorted(ti, lo), np.searchsorted(ti, hi)
    at = lambda x: np.array([np.interp(x, t, v[:, c]) for c in range(3)]).T
    return (C[j] - C[i] - (at(hi) - at(lo))) / (T[j] - T[i])[:, None]


def mechanism(t, S, a, b, G, ev, imu=None, gyro=None, win=20.0):
    pb, Rb = mean_path(S[b]), mean_rotations(S[b])
    p, R = S[a][0]
    q = onto(p, pb)
    R = ate.umeyama(p, q)[0] @ R
    D = Rb @ tr(R)
    st, sb = np.diff(q, axis=0), np.diff(pb, axis=0)
    turned = np.einsum("nij,nj->ni", D[:-1], st)
    tilt, rest = np.r_[0, np.cumsum((st - turned)[:, 2])], np.r_[0, np.cumsum((turned - sb)[:, 2])]
    for e in ev:
        if e["component"] == "vertical":
            i, j = np.searchsorted(t, t[0] + e["onset_s"]), np.searchsorted(t, t[0] + e["peak_s"])
            e["by_tilt_m"], e["by_matching_m"] = float(tilt[j] - tilt[i]), float(rest[j] - rest[i])
    ang = smooth(t, logm(D), 5.0)[:, :2]

    def turn(x):
        C = Rot.from_rotvec(np.c_[x, np.zeros(len(t))]).as_matrix()
        return ate_of((np.r_[q[:1], q[0] + np.cumsum(np.einsum("nij,nj->ni", C[:-1], st), 0)], R), G)
    out = {"tilt_rms_deg": np.degrees((ang - ang.mean(0)).std(0)).tolist(), "ate_m": ate_of((q, R), G), "ate_with_b_tilt_m": turn(ang), "ate_with_opposite_tilt_m": turn(-ang)}
    if imu is not None:
        u = up_from_imu(t, q, R, imu, gyro, win)
        M = np.stack([smooth(t, R[:, c], win) for c in (0, 1)], 1)
        A = np.concatenate([M.reshape(-1, 3), np.tile(np.eye(2), (len(t), 1))], 1)
        # a constant accelerometer bias, and the constant tilt of A's world. The bias is held to about 0.1 m/s^2: a free one along z times the attitude
        # imitates the tilt we look for. Independent windows count, not samples.
        w = np.sqrt((t[-1] - t[0]) / win / len(t)) / 0.02
        x = np.linalg.lstsq(np.r_[w * A, np.c_[10 * np.eye(3), np.zeros((3, 2))]], np.r_[w * u[:, :2].reshape(-1), np.zeros(3)], rcond=None)[0]
        r = (u[:, :2] - M @ x[:3] - x[3:]) / 9.81
        est, ref = np.c_[r[:, 1], -r[:, 0]], ang - ang.mean(0)
        out["imu"] = {"correlation": [float(np.corrcoef(est[:, c], ref[:, c])[0, 1]) for c in (0, 1)], "noise_deg": np.degrees((est - ref).std(0)).tolist(),
                      "ate_with_imu_tilt_m": turn(est)}
    return out


# ---- 8
def conditions(t, imu, scene, ev, d, win=3.0):
    tm = t
    ti, w, acc = imu
    rate, jolt = np.degrees(np.linalg.norm(w, axis=1)), np.abs(np.linalg.norm(acc, axis=1) - 9.81)

    def over(x, f):
        lo, hi = np.searchsorted(ti, tm - win / 2), np.searchsorted(ti, tm + win / 2)
        return np.array([f(x[a:b]) if b > a else np.nan for a, b in zip(lo, hi)])
    X = {"turn_rate_max_deg_s": over(rate, np.max), "turn_rate_mean_deg_s": over(rate, np.mean), "imu_jolt_mean_m_s2": over(jolt, np.mean)}
    if scene is not None:
        for c, n in enumerate(scene[1]):
            if c:
                X[n] = np.interp(tm, scene[0][:, 0], scene[0][:, c])
    inside = np.zeros(len(tm), bool)
    for e in ev:
        inside |= (tm - t[0] > e["onset_s"] - win) & (tm - t[0] < e["peak_s"])  # while it builds up, not while it lasts
    d = np.linalg.norm(np.gradient(d, axis=0), axis=1)
    out = []
    for n, x in X.items():
        g = np.isfinite(x)
        if inside[g].sum() < 3 or (~inside)[g].sum() < 3:
            continue
        rk = lambda v: np.argsort(np.argsort(v))
        out.append({"condition": n, "in_events": float(np.median(x[g & inside])), "elsewhere": float(np.median(x[g & ~inside])),
                    "effect": float((x[g & inside].mean() - x[g & ~inside].mean()) / (x[g].std() + 1e-12)),
                    "rank_correlation": float(np.corrcoef(rk(x[g]), rk(d[g]))[0, 1])})
    return sorted(out, key=lambda r: -abs(r["rank_correlation"]))


def read_imu(path):
    """t, gyro, acc from a .lid recording, a bag (the IMU topic alone) or a cached .npz"""
    path = Path(path)
    if path.suffix == ".npz":
        z = np.load(path)
        return z["t"], z["gyro"], z["acc"]
    if path.suffix == ".lid":
        import diagnose
        import lid
        return diagnose.read_imu(lid.LidFile(path))
    from rosbags.highlevel import AnyReader
    with AnyReader([path]) as r:
        c = [c for c in r.connections if c.msgtype.endswith("/Imu") and "os_" in c.topic] or [c for c in r.connections if c.msgtype.endswith("/Imu")]
        rows = []
        for k, _, raw in r.messages(connections=c[:1]):
            m = r.deserialize(raw, k.msgtype)
            rows.append([m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
                         m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
    a = np.array(rows)
    return a[:, 0], a[:, 1:4], a[:, 4:7]


def run(case, base, a, b, win=5.0, variants=None):
    gt = ate.load(base / Path(case["gt"]).expanduser())
    imu = read_imu(base / Path(case["imu"]).expanduser()) if case.get("imu") else None
    ok, S = load_systems(case, base, gt, Gyro(imu[0], imu[1]) if imu else None)
    t, G = gt[0][ok], gt[1][ok][:, :3, 3]
    Rc = consensus(S)
    rep = {"name": case["name"], "a": a, "b": b, "window_s": win, "instants": int(ok.sum()), "reference": reference_check(Rc, gt[1][ok][:, :3, :3])}
    rep["systems"] = {}
    for n, v in S.items():
        x = [ate_of(r, G) for r in v]
        i, j, _ = drift(t, *v[0], Rc, win)
        e = np.array([drift(t, p, R, Rc, win)[2] - (G[j] - G[i]) for p, R in v])
        rep["systems"][n] = {"runs": len(x), "ate_m": x, "ate_mean_m": float(np.mean(x)), "ate_spread_m": float(np.ptp(x)), "drift_horizontal_m": rms(e[..., :2].reshape(-1, 2)),
                             "drift_vertical_m": rms(e[..., 2:].reshape(-1, 1))}
    for n, v in shared_own(S, G).items():
        rep["systems"][n].update({k: x for k, x in v.items() if k != "total_m"})
    xa, xb = rep["systems"][a]["ate_m"], rep["systems"][b]["ate_m"]
    gap, noise = np.mean(xa) - np.mean(xb), max(np.ptp(xa), np.ptp(xb), FLOOR)
    rep["gap"] = {"gap_m": float(gap), "noise_m": float(noise), "verdict": "real" if min(xa) > max(xb) and gap > noise else ("inside the noise" if gap > 0 else "A is not worse")}
    ev, d, spread = episodes(t, S, a, b, G)
    rep["worth"] = worth(S, a, b, G, ev)
    who_else(t, S, a, b, G, ev)
    rep["episodes"] = ev
    rep["mechanism"] = mechanism(t, S, a, b, G, ev, imu, Gyro(imu[0], imu[1]) if imu else None)
    rep["place_or_time"] = place_or_time(t, d, G, [e for e in ev if e["is_cause"]])
    scene = None
    if case.get("scene") and (base / Path(case["scene"]).expanduser()).exists():
        z = np.load(base / Path(case["scene"]).expanduser())
        scene = (z["S"], list(z["names"]))
    rep["conditions"] = conditions(t, imu, scene, [e for e in ev if e["is_cause"]] or ev, d) if imu and ev else []
    rep["variants"] = []
    for name, files in (variants or {}).items():
        X = []
        for f in files:
            v, p, R = at_stamps(ate.load(Path(f)), gt[0], Gyro(imu[0], imu[1]) if imu else None)
            if v[ok].all():
                X.append(align(p[ok], R[ok], G))
        if not X:
            rep["variants"].append({"variant": name, "failed": "does not cover the recording"})
            continue
        pb = mean_path(S[b])
        dv = smooth(t, onto(mean_path(X), pb) - pb, 3.0)
        rep["variants"].append({"variant": name, "runs": len(X), "ate_m": float(np.mean([ate_of(x, G) for x in X])), "own_m": rms(mean_error(X, G) - np.mean([mean_error(v, G) for n, v in S.items() if family(n) != family(a)], 0)),
                                "episode_rms_m": [rms(dv[e["i0"]:e["i1"], PARTS[e["component"]][0]:PARTS[e["component"]][-1] + 1]) for e in ev if e["is_cause"]]})
    rep["episode_rms_a_m"] = [rms(d[e["i0"]:e["i1"], PARTS[e["component"]][0]:PARTS[e["component"]][-1] + 1]) for e in ev if e["is_cause"]]
    return rep, (t, G, S, d, spread)


def markdown(r):
    c = lambda x: f"{100 * x:.1f}"
    s, a, b = r["systems"], r["a"], r["b"]
    L = [f"# Gap report: {r['name']}", "", f"**{a}** against **{b}**, {r['instants']} instants, windows of {r['window_s']:g} s. All lengths in cm.", "",
         f"**Gap {c(r['gap']['gap_m'])}, noise {c(r['gap']['noise_m'])}: {r['gap']['verdict']}.**", "", "## Reference", "",
         f"The truth's body is tilted by {r['reference']['tilt_deg']:.2f} deg against the systems' consensus; its orientation scatters by {r['reference']['orientation_noise_deg']:.2f} deg (median). Only its positions are used.", "",
         "## Systems", "", "| | runs | ATE (min to max) | shared with the others | own | own horizontal / vertical | drift horizontal / vertical |", "|---|---|---|---|---|---|---|"]
    for n, v in s.items():
        o = (c(v["shared_m"]), c(v["own_m"]), f"{c(v['own_horizontal_m'])} / {c(v['own_vertical_m'])}") if "own_m" in v else ("", "", "")
        L.append(f"| {n} | {v['runs']} | {c(v['ate_mean_m'])} ({c(min(v['ate_m']))} to {c(max(v['ate_m']))}) | {o[0]} | {o[1]} | {o[2]} | {c(v['drift_horizontal_m'])} / {c(v['drift_vertical_m'])} |")
    L += ["", f"## Episodes: where {a} is away from {b}", ""]
    if r["episodes"]:
        others = list(r["episodes"][0]["also_in"])
        L += ["| time (s) | starts | component | peak | share of the gap | repair saves | spoiling costs | cause? | " + " | ".join(f"in {o}" for o in others) + " |", "|---" * (8 + len(others)) + "|"]
        for e in sorted(r["episodes"], key=lambda e: -e["repair_saves_m"]):
            L.append(f"| {e['from_s']:.0f} to {e['to_s']:.0f} | {e['onset_s']:.0f} | {e['component']} | {c(e['peak_m'])} | " + (f"{100 * e['share_of_gap']:.0f} %" if e["share_of_gap"] is not None else "") +
                     f" | {100 * e['repair_saves_m']:.2f} | {100 * e['spoil_costs_m']:.2f} | {'**yes**' if e['is_cause'] else 'no'} | " + " | ".join(f"{e['also_in'][o]:+.1f}" for o in others) + " |")
        w = r["worth"]
        L += ["", f"Gap of the mean trajectories {100 * w['mean_run_gap_m']:.2f}; repairing the causes saves {100 * w['causes_repaired_saves_m']:.2f}. \"In X\": 1 = X deviates in the same way, 0 = not at all."]
        if r["place_or_time"] is not None:
            v = r["place_or_time"]
            word = lambda x: "tied to the place: the map is warped" if x < 0.6 else ("tied to the time: motion drift" if x > 0.85 else "mixed")
            L += [""] + [f"When the robot comes back to a place of a {n} cause, the deviation changes by {x:.2f} of what unrelated instants differ by: {word(x)}." for n, x in v.items()]
    else:
        L.append("Nowhere by more than the noise.")
    if r["variants"]:
        L += ["", "## Variants", "", "| | ATE | own | deviation in the causes, one by one |", "|---|---|---|---|", f"| {a} as it is | {c(s[a]['ate_mean_m'])} | {c(s[a]['own_m'])} | {', '.join(c(x) for x in r['episode_rms_a_m'])} |"]
        L += [f"| {v['variant']} | " + (f"{c(v['ate_m'])} | {c(v['own_m'])} | {', '.join(c(x) for x in v['episode_rms_m'])} |" if "ate_m" in v else f"{v['failed']} | | |") for v in sorted(r["variants"], key=lambda v: v.get("ate_m", 9))]
    m = r["mechanism"]
    L += ["", "## Mechanism", ""]
    v = [e for e in r["episodes"] if "by_tilt_m" in e and e["is_cause"]]
    L += [f"- {e['onset_s']:.0f} to {e['peak_s']:.0f} s: {100 * (e['by_tilt_m'] + e['by_matching_m']):+.1f} in height = {100 * e['by_tilt_m']:+.1f} by tilt {100 * e['by_matching_m']:+.1f} by matching" for e in v]
    L.append(f"- ATE {100 * m['ate_m']:.2f}; with {b}'s tilt **{100 * m['ate_with_b_tilt_m']:.2f}**; with the opposite tilt {100 * m['ate_with_opposite_tilt_m']:.2f}. Tilt differs by {m['tilt_rms_deg'][0]:.3f}, {m['tilt_rms_deg'][1]:.3f} deg (x, y).")
    if "imu" in m:
        q = m["imu"]
        L.append(f"- Accelerometer (20 s means, constant bias fitted): correlation with that tilt {q['correlation'][0]:+.2f}, {q['correlation'][1]:+.2f}; its noise {q['noise_deg'][0]:.3f}, {q['noise_deg'][1]:.3f} deg; ATE with its tilt {100 * q['ate_with_imu_tilt_m']:.2f}.")
    if r["conditions"]:
        L += ["", "## Conditions while the causes build up", "", "| | then | elsewhere | effect | rank correlation |", "|---|---|---|---|---|"]
        L += [f"| {x['condition']} | {x['in_events']:.3g} | {x['elsewhere']:.3g} | {x['effect']:+.2f} | {x['rank_correlation']:+.2f} |" for x in r["conditions"][:8]]
    return "\n".join(L) + "\n"


def figure(r, data, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t, G, S, d, spread = data
    fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    for n, v in S.items():
        e = 100 * (np.mean([p for p, _ in v], 0) - G)
        kw = dict(lw=1.8 if n in (r["a"], r["b"]) else 0.8, label=n)
        ax[0].plot(t - t[0], np.hypot(e[:, 0], e[:, 1]), **kw), ax[1].plot(t - t[0], e[:, 2], **kw)
    for c, n in enumerate("xyz"):
        ax[2].plot(t - t[0], 100 * d[:, c], label=n, lw=1)
    for x, y in zip(ax, ("horizontal error (cm)", "vertical error (cm)", f"{r['a']}\n- {r['b']} (cm)")):
        x.set_ylabel(y), x.grid(alpha=.3), x.legend(fontsize=7, ncol=6)
        for e in r["episodes"]:
            x.axvspan(e["from_s"], e["to_s"], color="tab:red" if e.get("is_cause") else "0.6", alpha=.15, lw=0)
    ax[2].set_xlabel("time (s)"), ax[0].set_title(r["name"] + ": shaded where the two part (red: a cause of the gap)")
    fig.tight_layout(), fig.savefig(path, dpi=100)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("case"), ap.add_argument("--out", required=True), ap.add_argument("--a"), ap.add_argument("--b"), ap.add_argument("--win", type=float, default=5.0)
    ap.add_argument("--variant", action="append", default=[], help="NAME=GLOB of trajectories")
    z = ap.parse_args(argv)
    case = json.loads(Path(z.case).read_text())
    r, data = run(case, Path(case.get("data", ".")).expanduser(), z.a or case["a"], z.b or case["b"], z.win,
                  {v.split("=", 1)[0] if v.count("=") == 1 else v.rsplit("=", 1)[0]: sorted(glob.glob(str(Path(v.rsplit("=", 1)[1]).expanduser()))) for v in z.variant})
    out = Path(z.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "gap.json").write_text(json.dumps(r, indent=1)), (out / "gap.md").write_text(markdown(r))
    figure(r, data, out / "gap.png")
    print(markdown(r))


if __name__ == "__main__":
    main()
