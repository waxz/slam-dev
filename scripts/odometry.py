"""Shared odometry: the robot's own motion sensors turned into the motion that SLAM and localization use, with its
uncertainty and with checks. One module, so the SLAM front end, the localizers (ours, GICP / ICP, AMCL) and the viewer
all see the same odometry and the same warnings.

    python3 odometry.py <scans_odom_imu_bt.bin> [--data data.npz] [--tau S] [--ref ref.tum] [--json out.json]

Inputs
  wheel   the stamped odometry stream (the scan file's ODS1 block: every message with its own stamp), else the pose
          embedded in each scan (sample-and-hold: up to the odometry period old, 2.9 s across a log gap on aces)
  gyro    when the recording has an IMU (data.npz: imu_t, imu_gyro, body_R_imu): the yaw rate

Checks (report(); per wheel interval flags, see FLAGS)
  stream     rate, gaps (> max(0.5 s, 3 x the median interval)), stamps out of order
  frozen     an increment of exactly zero while the gyro turns (> 0.05 rad/s), or followed by a catch-up
  catch-up   speed > v_max (2 m/s) or turn rate > w_max (3 rad/s): a frozen reading released, a log gap
  slip       wheel and gyro yaw rate disagree by > 0.3 rad/s (wheel slip, a bump, a lifted wheel)
  gyro axis  the gyro's yaw rate against the wheels' (moving, unflagged intervals): the gain should be +1. A gain near
             -1 is a sign error in the mounting rotation; it is reported and corrected (Stata: the tf says the IMU is
             upside down, body_R_imu = diag(-1, 1, -1), but its raw z already matches the wheels: gain -0.99 with the
             tf, +0.99 without)
  gyro bias  the median yaw rate while the wheels report no motion for >= 1 s

Fusion (with a gyro): the heading is the integrated, bias-corrected gyro yaw rate (anchored at the first wheel
heading); the translation is the wheels' body-frame motion of each interval rotated by that heading. Without a gyro:
the wheel odometry as it is.

Query (at(tq), increments(tq)): the pose at tq + tau (tau: the odometry-to-sensor time offset, odom_sync.py), and per
query interval the increment, its 3x3 covariance (motion model: translation 5 % of the distance + 1 mm, heading
from the gyro 0.002 rad/s x dt + 1 % of the turn, or from the wheels 5 % of the turn + 0.02 rad/m; timing jitter
sigma_t x turn rate, sigma_t = 20 ms; x 25 in variance across a flagged interval) and the union of the flags.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

FLAGS = {"gap": 1, "frozen": 2, "catchup": 4, "slip": 8, "out_of_order": 16, "embedded": 32}
P = {
    "v_max": 2.0,
    "w_max": 3.0,
    "slip": 0.3,
    "frozen_gyro": 0.05,
    "still_s": 1.0,
    "sigma_t": 0.02,
    "trans_frac": 0.05,
    "trans_floor": 0.001,
    "gyro_rw": 0.002,
    "gyro_frac": 0.01,
    "wheel_rot_frac": 0.05,
    "wheel_rot_per_m": 0.02,
    "flag_inflate": 25.0,
}


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def read_scan_file(path):
    """The SLAM input file (run_cpp.export): scan stamps, the per-scan embedded odometry and, if present, the ODS1
    odometry stream (stamps, poses, optional per-message covariance)."""
    with open(path, "rb") as f:
        n, nb = (int(v) for v in np.fromfile(f, "<i4", 2))
        np.fromfile(f, "<f8", 1)
        t = np.fromfile(f, "<f8", n)
        f.seek(8 * (2 * nb) + 4 * n * nb, 1)
        odom = np.fromfile(f, "<f8", n * 3).reshape(n, 3)
        out = {"scan_t": t, "embedded": odom}
        if f.read(4) == b"ODS1":
            m, has_cov = (int(v) for v in np.fromfile(f, "<i4", 2))
            out["stream_t"] = np.fromfile(f, "<f8", m)
            out["stream"] = np.fromfile(f, "<f8", m * 3).reshape(m, 3)
            if has_cov:
                out["stream_cov"] = np.fromfile(f, "<f8", m * 6).reshape(m, 6)
    return out


def load_inputs(scans_bin, data_npz=None):
    """Wheel odometry (the stream if the scan file has one, else the embedded per-scan poses) and the gyro, if any."""
    s = read_scan_file(scans_bin)
    out = {"scan_t": s["scan_t"]}
    if "stream_t" in s and len(s["stream_t"]) > 1:
        out["wheel_t"], out["wheel"], out["source"] = s["stream_t"], s["stream"], "stream"
    else:
        out["wheel_t"], out["wheel"], out["source"] = s["scan_t"], s["embedded"], "embedded"
    out["embedded"] = s["embedded"]
    if data_npz and Path(data_npz).exists():
        with np.load(data_npz) as z:
            if "imu_t" in z.files and "imu_gyro" in z.files:
                out["gyro_t"] = np.asarray(z["imu_t"], float)
                R = np.asarray(z["body_R_imu"], float) if "body_R_imu" in z.files else np.eye(3)
                out["gyro_body"] = np.asarray(z["imu_gyro"], float) @ R.T  # as the mounting rotation says
                out["gyro_raw"] = np.asarray(z["imu_gyro"], float)
    return out


class Odometry:
    def __init__(self, wheel_t, wheel, gyro_t=None, gyro_z=None, tau=0.0, params=None, embedded=False):
        self.p = {**P, **(params or {})}
        self.tau = float(tau)
        wheel_t, wheel = np.asarray(wheel_t, float), np.asarray(wheel, float)
        self.n_out_of_order = int(np.sum(np.diff(wheel_t) < 0))
        o = np.argsort(wheel_t, kind="stable")
        wheel_t, wheel = wheel_t[o], wheel[o]
        keep = np.r_[True, np.diff(wheel_t) > 0]
        self.t, self.w = wheel_t[keep], wheel[keep].copy()
        self.w[:, 2] = np.unwrap(self.w[:, 2])
        self.embedded = embedded
        self.report_ = {
            "wheel_messages": int(len(self.t)),
            "out_of_order": self.n_out_of_order,
            "wheel_source": "embedded per scan" if embedded else "stream",
        }
        dt = np.diff(self.t)
        self.report_["wheel_rate_hz"] = float(1 / np.median(dt)) if len(dt) else None
        # per wheel interval: body-frame motion, speed, turn rate
        d = np.diff(self.w, axis=0)
        c, s = np.cos(self.w[:-1, 2]), np.sin(self.w[:-1, 2])
        self.db = np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]]  # body frame
        self.dth_w = d[:, 2]
        dist = np.hypot(*self.db.T)
        dtp = np.maximum(dt, 1e-6)
        flags = np.zeros(len(dt), np.int32)
        gap = dt > max(0.5, 3 * np.median(dt))
        flags[gap] |= FLAGS["gap"]
        catch = (dist / dtp > self.p["v_max"]) | (np.abs(self.dth_w) / dtp > self.p["w_max"])
        flags[catch] |= FLAGS["catchup"]
        zero = (dist == 0) & (self.dth_w == 0)
        frozen = zero & np.r_[catch[1:], False]  # the zero increments released by a catch-up: the whole run
        for k in range(len(dt) - 2, -1, -1):
            frozen[k] |= zero[k] and frozen[k + 1]
        if embedded:
            flags |= FLAGS["embedded"]
        self.gyro = None
        if gyro_t is not None and gyro_z is not None and len(gyro_t) > 10:
            gt_, gz = np.asarray(gyro_t, float), np.asarray(gyro_z, float)
            o = np.argsort(gt_, kind="stable")
            gt_, gz = gt_[o], gz[o]
            # the gyro's yaw rate over each wheel interval (mean of the samples inside it, by integration)
            cum = np.r_[0.0, np.cumsum(0.5 * (gz[1:] + gz[:-1]) * np.diff(gt_))]
            G = np.interp(self.t, gt_, cum)
            dth_g = np.diff(G)
            # gain and sign: the wheels' turn against the gyro's over 1 s windows that turn >= 0.1 rad and hold no
            # flagged interval (a per-interval test at 20 Hz sees too little turn)
            tw = np.arange(self.t[0], self.t[-1], 1.0)
            kw = np.searchsorted(self.t, tw)
            Ww = np.interp(tw, self.t, self.w[:, 2])
            Gw = np.interp(tw, self.t, G)
            dw, dg = np.diff(Ww), np.diff(Gw)
            nf = np.r_[0, np.cumsum(flags != 0)]
            clean = (nf[np.minimum(kw[1:], len(flags))] - nf[np.minimum(kw[:-1], len(flags))]) == 0
            ok = clean & (np.abs(dw) > 0.1) & (np.abs(dg) > 0.1)
            gain = float(np.sum(dw[ok] * dg[ok]) / max(np.sum(dg[ok] ** 2), 1e-12)) if ok.sum() >= 10 else float("nan")
            self.report_["gyro_gain_vs_wheels"] = gain
            self.report_["gyro_gain_windows"] = int(ok.sum())
            if not np.isfinite(gain):
                gain = 1.0  # too little turning to check: trust the mounting rotation
            sign = -1.0 if gain < 0 else 1.0
            if sign < 0:
                self.report_["gyro_sign_corrected"] = True
            # bias: the yaw rate while the wheels report no motion for >= still_s
            still = np.zeros(len(gt_), bool)
            zi = np.flatnonzero(zero)
            if len(zi):
                runs = np.split(zi, np.flatnonzero(np.diff(zi) > 1) + 1)
                for r in runs:
                    a, b = self.t[r[0]], self.t[r[-1] + 1]
                    if b - a >= self.p["still_s"]:
                        still |= (gt_ >= a) & (gt_ <= b)
            bias = float(np.median(sign * gz[still])) if still.sum() > 50 else 0.0
            self.report_["gyro_bias_rad_s"] = bias
            self.report_["gyro_still_samples"] = int(still.sum())
            rate = sign * gz - bias
            cum = np.r_[0.0, np.cumsum(0.5 * (rate[1:] + rate[:-1]) * np.diff(gt_))]
            self.gyro = (gt_, cum)
            dth_g = np.diff(np.interp(self.t, gt_, cum))
            frozen |= zero & (np.abs(dth_g) / dtp > self.p["frozen_gyro"])
            slip = np.abs(self.dth_w - dth_g) / dtp > self.p["slip"]
            flags[slip & ~gap] |= FLAGS["slip"]
            self.dth_g = dth_g
            self.report_["gyro_rate_hz"] = float(1 / np.median(np.diff(gt_)))
        flags[frozen] |= FLAGS["frozen"]
        self.flags = flags
        for k, v in FLAGS.items():
            self.report_[f"intervals_{k}"] = int(np.sum((flags & v) != 0))
        self.report_["intervals"] = int(len(flags))
        # the fused trajectory at the wheel stamps: heading from the gyro, translation from the wheels
        if self.gyro is not None:
            th = self.w[0, 2] + np.r_[0.0, np.cumsum(self.dth_g)]
            mid = th[:-1] + 0.5 * self.dth_g
            c, s = np.cos(mid), np.sin(mid)
            # the body motion was measured in the wheel frame: its direction relative to the wheel heading change
            dbx = self.db[:, 0] * np.cos(-0.5 * self.dth_w) - self.db[:, 1] * np.sin(-0.5 * self.dth_w)
            dby = self.db[:, 0] * np.sin(-0.5 * self.dth_w) + self.db[:, 1] * np.cos(-0.5 * self.dth_w)
            x = self.w[0, 0] + np.r_[0.0, np.cumsum(c * dbx - s * dby)]
            y = self.w[0, 1] + np.r_[0.0, np.cumsum(s * dbx + c * dby)]
            self.f = np.c_[x, y, th]
            self.report_["fusion"] = "wheel translation + gyro heading"
        else:
            self.f = self.w.copy()
            self.report_["fusion"] = "wheel only"

    def report(self):
        return dict(self.report_)

    def at(self, tq):
        """Poses at tq + tau (interpolated; held at the ends)."""
        tq = np.asarray(tq, float) + self.tau
        return np.c_[
            np.interp(tq, self.t, self.f[:, 0]),
            np.interp(tq, self.t, self.f[:, 1]),
            np.interp(tq, self.t, self.f[:, 2]),
        ]

    def increments(self, tq):
        """Per query interval (tq[k-1] -> tq[k]; the first is zero): the increment in the earlier pose's frame, its
        covariance (3x3) and the union of the flags of the wheel intervals it spans (plus 'gap' when it
        extrapolates)."""
        tq = np.asarray(tq, float)
        X = self.at(tq)
        n = len(tq)
        inc = np.zeros((n, 3))
        cov = np.zeros((n, 3, 3))
        fl = np.zeros(n, np.int32)
        kq = np.searchsorted(self.t, tq + self.tau)
        p = self.p
        for k in range(1, n):
            a, b = X[k - 1], X[k]
            c, s = math.cos(a[2]), math.sin(a[2])
            dx, dy = b[0] - a[0], b[1] - a[1]
            inc[k] = (c * dx + s * dy, -s * dx + c * dy, b[2] - a[2])
            dist = math.hypot(dx, dy)
            dt = max(tq[k] - tq[k - 1], 1e-6)
            st = p["trans_frac"] * dist + p["trans_floor"]
            if self.gyro is not None:
                sr = p["gyro_rw"] * dt + p["gyro_frac"] * abs(inc[k, 2])
            else:
                sr = p["wheel_rot_frac"] * abs(inc[k, 2]) + p["wheel_rot_per_m"] * dist
            sr = math.hypot(sr, p["sigma_t"] * abs(inc[k, 2]) / dt)
            C = np.diag([st * st, st * st, sr * sr])
            lo, hi = max(kq[k - 1] - 1, 0), min(kq[k], len(self.flags))
            f = int(np.bitwise_or.reduce(self.flags[lo:hi])) if hi > lo else 0
            if tq[k] + self.tau > self.t[-1] or tq[k - 1] + self.tau < self.t[0]:
                f |= FLAGS["gap"]
            if f & ~FLAGS["embedded"]:
                C = C * p["flag_inflate"]
            inc[k, 2] = float(wrap(inc[k, 2]))
            cov[k], fl[k] = C, f
        return inc, cov, fl


def from_files(scans_bin, data_npz=None, tau=0.0, use_gyro=True, params=None):
    I = load_inputs(scans_bin, data_npz)
    gz = None
    if use_gyro and "gyro_t" in I:
        # the mounting rotation's z; Odometry checks its sign against the wheels
        gz = I["gyro_body"][:, 2]
    return Odometry(
        I["wheel_t"],
        I["wheel"],
        I.get("gyro_t") if gz is not None else None,
        gz,
        tau,
        params,
        embedded=I["source"] == "embedded",
    ), I


def quality(t, Q, tr, R, dt=1.0):
    """Q (at stamps t) against a reference R (at tr): the error of the motion over dt (heading deg, translation cm;
    p50 / p95), which is what a matcher uses odometry for, and the heading drift per metre travelled."""
    m = (t >= tr[0] + dt) & (t <= tr[-1] - dt)
    k = np.clip(np.searchsorted(tr, t), 1, len(tr) - 1)
    m &= np.minimum(np.abs(tr[k] - t), np.abs(tr[k - 1] - t)) < 0.1  # the reference has a sample near (gaps skipped)
    t = t[m]
    Q = Q[m]
    Rr = np.c_[np.interp(t, tr, R[:, 0]), np.interp(t, tr, R[:, 1]), np.interp(t, tr, R[:, 2])]
    j = np.searchsorted(t, t + dt)
    ok = j < len(t)
    i, j = np.flatnonzero(ok), j[ok]

    def rel(X):
        c, s = np.cos(X[i, 2]), np.sin(X[i, 2])
        dx, dy = X[j, 0] - X[i, 0], X[j, 1] - X[i, 1]
        return np.c_[c * dx + s * dy, -s * dx + c * dy, X[j, 2] - X[i, 2]]

    ok2 = (t[j] - t[i]) < 1.5 * dt  # both ends inside one stretch of the reference
    i, j = i[ok2], j[ok2]
    a, b = rel(Q), rel(Rr)
    eh = np.degrees(np.abs(wrap(a[:, 2] - b[:, 2])))
    et = np.hypot(a[:, 0] - b[:, 0], a[:, 1] - b[:, 1]) * 100
    dist = np.hypot(b[:, 0], b[:, 1])
    mv = dist > 0.05
    return {
        "heading_deg_p50": float(np.percentile(eh, 50)),
        "heading_deg_p95": float(np.percentile(eh, 95)),
        "heading_deg_max": float(eh.max()),
        "trans_cm_p50": float(np.percentile(et, 50)),
        "trans_cm_p95": float(np.percentile(et, 95)),
        "heading_deg_per_m": float(np.sum(eh[mv]) / max(np.sum(dist[mv]), 1e-9)),
        "pairs": int(len(i)),
    }


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scans")
    ap.add_argument("--data", help="data.npz (the gyro)")
    ap.add_argument("--tau", type=float, default=0.0, help="odometry-to-scan time offset (s)")
    ap.add_argument("--no-gyro", action="store_true")
    ap.add_argument("--ref", help="a reference trajectory (TUM, same frame origin as the scans' first pose) to score")
    ap.add_argument("--json")
    a = ap.parse_args()
    od, I = from_files(a.scans, a.data, a.tau, not a.no_gyro)
    rep = od.report()
    if a.ref:
        tr, R = load_tum(a.ref)
        t = I["scan_t"]
        rep["quality_vs_ref"] = quality(t, od.at(t), tr, R)
    print(json.dumps(rep, indent=1))
    if a.json:
        Path(a.json).write_text(json.dumps(rep, indent=1))


if __name__ == "__main__":
    main()
