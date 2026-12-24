#!/usr/bin/env python3
"""Is this recording fit for lidar-inertial SLAM? One command before any tuning (cookbook, chapter 30).

    python lio/tools/checkup.py REC.lid [--json OUT] [--plant DEFECT ...]

It needs no ground truth and no SLAM. Every line is a test with its measured number: ok, warn, FAIL, or "cannot tell" when the
recording does not contain the motion that the test needs. The exit code is 1 when something failed.

--plant puts a known defect into the data first, to see whether the check finds it:
    acc_g  gyro_deg  no_gravity  clock:MS  rotation:DEG  time_unit  no_time  sweep_gap:S  imu_gap:S  imu_burst  clock_back:S
"""
from __future__ import annotations

import argparse
import json
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import diagnose  # noqa: E402
import lid  # noqa: E402

G = 9.81
OK, WARN, FAIL, UNKNOWN = "ok", "warn", "FAIL", "cannot tell"


class Recording:
    """What the check reads of a recording, in memory except for the points; `plant` damages it."""

    def __init__(self, path, plant=()):
        self.L = lid.LidFile(path)
        A = np.array([struct.unpack_from("<d3d3d", p) for k, _s, _t, p in self.L.records() if k == lid.IMU]).reshape(-1, 7)
        self.ti, self.gy, self.ac = A[:, 0], A[:, 1:4], A[:, 4:7]
        n = len(self.L.lidar_offsets)
        self.idx = np.arange(n)
        self.stamp = np.array([lid.LIDAR_HEAD.unpack_from(self.L.buf, int(o) + 16)[4] for o in self.L.lidar_offsets])
        self.tscale = 1.0
        T = (self.L.meta.get("extrinsics") or {}).get("T_imu_lidar")
        self.R_li = np.asarray(T, float).reshape(4, 4)[:3, :3].T if T else None  # lidar <- IMU
        for d in plant:
            self.plant(*d.split(":"))

    def plant(self, kind, value=None):
        v = float(value) if value else None
        mid = self.stamp[len(self.stamp) // 2]
        if kind == "acc_g":
            self.ac = self.ac / G
        elif kind == "gyro_deg":
            self.gy = np.degrees(self.gy)
        elif kind == "no_gravity":
            self.ac = self.ac - self.ac.mean(0)
        elif kind == "clock":
            self.ti = self.ti + 1e-3 * v
        elif kind == "rotation":
            R = diagnose.rot_z(v)
            self.gy, self.ac = self.gy @ R.T, self.ac @ R.T
        elif kind == "time_unit":
            self.tscale = 1e-3
        elif kind == "no_time":
            self.tscale = 0.0
        elif kind == "sweep_gap":
            k = (self.stamp < mid) | (self.stamp >= mid + v)
            self.stamp, self.idx = self.stamp[k], self.idx[k]
        elif kind == "imu_gap":
            k = (self.ti < mid) | (self.ti >= mid + v)
            self.ti, self.gy, self.ac = self.ti[k], self.gy[k], self.ac[k]
        elif kind == "imu_burst":  # five samples arrive together and are stamped on arrival
            q = np.arange(len(self.ti))
            self.ti = self.ti[np.minimum(q - q % 5 + 4, len(q) - 1)] + 1e-4 * (q % 5)
        elif kind == "clock_back":
            self.stamp = self.stamp - v * (self.stamp >= mid)
        else:
            raise ValueError(f"unknown defect {kind}")

    def frame(self, i):
        _s, te, P = self.L.frame(int(self.idx[i]))
        return self.stamp[i], te, P


class Part:
    """Sweeps a..b of a recording, for diagnose.lidar_rates."""

    def __init__(self, rec, a, b):
        self.rec, self.a, self.lidar_offsets = rec, a, range(b - a)

    def frame(self, i):
        return self.rec.frame(self.a + i)


def turning_part(R, n):
    """The n sweeps in a row in which the gyro turns most."""
    if len(R.stamp) <= n:
        return 0, len(R.stamp)
    k = np.searchsorted(R.ti, R.stamp)
    c = np.r_[0, np.cumsum(np.linalg.norm(R.gy - np.median(R.gy, 0), axis=1))]
    m = c[np.minimum(k[n:], len(R.ti))] - c[np.minimum(k[:-n], len(R.ti))]
    a = int(np.argmax(m))
    return a, a + n


def check(R, pairs=250):
    """[(name, state, what was measured, what to do)]"""
    out = []

    def add(name, state, text, do=""):
        out.append((name, state, text, do if state != OK else ""))

    # ---- lidar: clock and time per point
    n, ds = len(R.stamp), np.diff(R.stamp)
    P = float(np.median(ds))
    back = int((ds <= 0).sum())
    add("sweep stamps in order", FAIL if back else OK, f"{back} of {n} not after the one before",
        "two drivers, a restarted clock, or a looped replay: cut the recording there")
    miss, big = int(np.round(ds[ds > 1.5 * P] / P - 1).sum()), float(ds.max())
    add("sweeps missing", OK if not miss else WARN if big < 5 * P else FAIL, f"{miss} missing, largest gap {big:.2f} s, period {1e3 * P:.0f} ms",
        "network buffers, disk speed while recording, CPU load")
    q = np.linspace(0, n - 1, min(n, 60)).astype(int)
    span, count, near, med, empty = [], [], [], [], 0
    for i in q:
        X = R.frame(i)[2]
        if not len(X):
            empty += 1
            continue
        t = X["t"].astype(float) * R.tscale
        r = np.linalg.norm(np.c_[X["x"], X["y"], X["z"]].astype(float), axis=1)
        span.append(t.max() - t.min()), count.append(len(X)), near.append([(r < d).mean() for d in (1.0, 2.0, 4.0)]), med.append(np.median(r))
    s = float(np.median(span)) if span else 0.0
    if s <= 0:
        add("time per point", FAIL, "all points of a sweep have the same time", "the driver's time field is missing or not read: no deskewing possible")
    else:
        u = s / P
        k = round(P / s)
        if u < 0.7 and 0.04 < s < 0.21 and 2 <= k <= 20 and abs(P / s - k) < 0.05 * k:
            add("sweeps recorded", WARN, f"one of {k}: a sweep lasts {1e3 * s:.0f} ms, they come every {1e3 * P:.0f} ms", "record every sweep: the motion in between is lost")
            u = 1.0
        guess = next((f" (looks like a unit error of {k})" for k, f in (("1000", 1e3), ("1/1000", 1e-3), ("a million", 1e6), ("1/million", 1e-6)) if 0.7 < u / f < 1.3), "")
        add("time per point", OK if 0.7 < u < 1.1 else FAIL if guess else WARN, f"spans {1e3 * s:.4g} ms, sweeps come every {1e3 * P:.0f} ms{guess}",
            "check the field's unit: Ouster ns, Velodyne s, Livox and Hesai see chapter 30")
    c = np.array(count) if count else np.zeros(1)
    add("points per sweep", FAIL if np.median(c) < 500 else WARN if empty or c.min() < 0.3 * np.median(c) else OK, f"median {np.median(c):.0f}, least {c.min():.0f}, {empty} empty of {len(q)} looked at",
        "a covered sensor, a wrong decoder, or open sky")
    w = 100 * np.max(near, 0) if near else np.zeros(3)
    add("range settings", OK if w[2] < 85 else WARN, f"median range {np.median(med) if med else 0:.1f} m; at worst {w[0]:.0f} / {w[1]:.0f} / {w[2]:.0f} % of a sweep within 1 / 2 / 4 m",
        "narrow places: a blind zone of 4 m or a voxel of 0.5 m would starve the matching there")
    if len(R.ti) < 100:
        add("IMU", FAIL, f"{len(R.ti)} samples", "no IMU data: wrong topic?")
        return out

    # ---- IMU: clock
    di = np.diff(R.ti)
    dt = float((R.ti[-1] - R.ti[0]) / (len(R.ti) - 1))
    add("IMU stamps in order", FAIL if (di <= 0).any() else OK, f"{int((di <= 0).sum())} not after the one before", "sort, or fix the driver")
    add("IMU rate", OK if dt < 0.0101 and 10 * dt <= P * 1.01 else WARN, f"{1 / dt:.0f} Hz", "at least 100 Hz and ten samples per sweep")
    g = float(di.max())
    add("IMU gaps", OK if g < max(0.02, 3 * dt) else WARN if g < 0.05 else FAIL, f"largest {1e3 * g:.0f} ms", "lost messages: serial port, bus load, recording")
    burst = float((di < 0.3 * dt).mean())
    add("IMU jitter", OK if burst < 0.05 else WARN, f"{100 * burst:.0f} % of the samples come less than 0.3 periods after the last", "stamped on arrival, in bursts: use the sensor's own clock")
    lost = int(((R.stamp < R.ti[0] - 0.01) | (R.stamp + s > R.ti[-1] + 0.01)).sum())
    add("IMU covers the sweeps", OK if lost <= 3 else FAIL if lost > 0.2 * n else WARN, f"{lost} of {n} sweeps outside its time span", "different clocks, or one topic started late")

    # ---- IMU: units, at the calmest second
    w1 = max(int(1 / dt), 10)
    sm = lambda x: np.apply_along_axis(lambda a: np.convolve(a, np.ones(w1) / w1, "valid"), 0, x)  # noqa: E731
    ma = sm(R.ac)
    sd = np.sqrt(np.maximum(sm(R.ac**2) - ma**2, 0)).sum(1)
    j = int(np.argmin(sd / max(np.linalg.norm(R.ac, axis=1).mean(), 1e-6)))
    a0 = ma[j]
    N = float(np.linalg.norm(a0))
    calm = f"{N:.2f} at the calmest second, axis {'xyz'[int(np.argmax(np.abs(a0)))]} {'+' if a0[np.argmax(np.abs(a0))] > 0 else '-'}"
    if 0.9 < N < 1.1:
        add("accelerometer unit", FAIL, calm + ": this is g, not m/s^2", "multiply by 9.81")
    elif N < 3:
        add("accelerometer unit", FAIL, calm + ": gravity is missing", "use the raw acceleration, not the linear one")
    else:
        add("accelerometer unit", OK if 9.3 < N < 10.3 else WARN, calm + " m/s^2", "scale or bias: calibrate at rest in six positions")
    flat = max(int((np.abs(np.abs(x[:, k]) - np.abs(x[:, k]).max()) < 1e-9).sum()) for x in (R.ac, R.gy) for k in range(3))
    add("IMU saturation", OK if flat <= 3 else WARN, f"{flat} samples at an axis's extreme value", "a larger range setting, softer mounting")
    f = R.ti < R.ti[0] + 1.0
    still = float(np.linalg.norm(R.ac[f].std(0))) / max(N, 1e-6)
    add("starts at rest", OK if still < 0.08 else WARN, f"first second: acceleration varies by {100 * still:.1f} % of gravity", "stand still for 2 to 3 s, or use a system that can start in motion")

    # ---- IMU against the lidar's own rotation
    names = ("gyro unit", "clock offset", "rotation between IMU and lidar")
    if back or miss > 0.2 * n:
        for k in names:
            add(k, UNKNOWN, "the sweeps' clock must be repaired first")
        return out
    a, b = turning_part(R, min(pairs, n))
    ta, tb, wl = diagnose.lidar_rates(Part(R, a, b), pairs)
    ok = (np.linalg.norm(wl, axis=1) > 0.05) & (tb - ta < 1.5 * P)
    ta, tb, wl = ta[ok], tb[ok], wl[ok]
    if len(wl) < 30:
        for k in names:
            add(k, UNKNOWN, f"only {len(wl)} sweep pairs turn", "record some turns about all axes")
        return out
    lw, off = np.linalg.norm(wl, axis=1), np.arange(-0.15, 0.1501, 0.002)
    gm = np.array([diagnose.gyro_mean(R.ti, R.gy, ta + o, tb + o) for o in off])
    cor = lambda q: [np.corrcoef(lw[q], np.linalg.norm(g[q], axis=1))[0, 1] for g in gm]  # noqa: E731
    C = np.array(cor(slice(None)))
    best = int(np.argmax(C))
    rng = np.random.default_rng(0)
    qs = [rng.integers(0, len(lw), len(lw)) for _ in range(60)]
    prec = 1e3 * float(np.percentile([abs(off[int(np.argmax(cor(q)))] - off[best]) for q in qs], 95))
    if C[best] < 0.8:
        for k in names:
            add(k, UNKNOWN, f"gyro and lidar turn alike only to {C[best]:.2f} (correlation)", "more turning, or offsets beyond 150 ms: compare the stamps by eye")
        return out
    gi = gm[best]
    ratio = float(np.sum(np.linalg.norm(gi, axis=1) * lw) / np.sum(lw**2))
    add("gyro unit", OK if 0.9 < ratio < 1.1 else FAIL, f"{ratio:.3g} times the lidar's rate" + (": degrees, not radians" if 45 < ratio < 70 else ""), "rad/s are expected")
    o = 1e3 * float(off[best])
    add("clock offset", OK if abs(o) <= max(20, 2 * prec) else WARN if abs(o) <= 35 else FAIL, f"add {o:+.0f} ms to a lidar time to find it in the IMU's clock (precision {prec:.0f} ms)",
        "hardware or PTP synchronisation, or give the offset to the SLAM; 10 ms at 2 rad/s and 20 m are 40 cm")
    M = diagnose.kabsch(gi, wl)
    deg = lambda A, B: float(np.degrees(np.linalg.norm(diagnose.log_r(A.T @ B))))  # noqa: E731
    sv = np.linalg.svd(gi - 0, compute_uv=False)
    pr = float(np.percentile([deg(M, diagnose.kabsch(gi[q], wl[q])) for q in qs], 95))
    if sv[1] < 0.1 * sv[0]:
        add(names[2], UNKNOWN, "it turns about one axis only", "turn about two axes")
    elif R.R_li is None:
        add(names[2], WARN, f"not given; measured rpy {np.round(np.degrees(diagnose.log_r(M)), 1).tolist()} deg", "write it into the metadata")
    else:
        d, dinv = deg(R.R_li, M), deg(R.R_li.T, M)
        bad = d > max(3.0, 2 * pr)
        add(names[2], FAIL if bad else OK, f"{d:.1f} deg from the given one (precision {pr:.1f})" + (f"; its INVERSE fits: {dinv:.1f}" if bad and dinv < max(3.0, 2 * pr) else ""),
            "correct the extrinsic rotation (measured: lidar <- IMU, rotation vector " + str(np.round(np.degrees(diagnose.log_r(M)), 1).tolist()) + " deg)")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rec"), ap.add_argument("--json"), ap.add_argument("--plant", nargs="*", default=[])
    a = ap.parse_args(argv)
    res = check(Recording(a.rec, a.plant))
    for name, state, text, do in res:
        print(f"{state:12s}{name:32s}{text}" + (f"\n{'':44s}-> {do}" if do else ""))
    if a.json:
        Path(a.json).write_text(json.dumps([dict(zip(("test", "state", "measured", "do"), r)) for r in res], indent=1))
    return int(any(r[1] == FAIL for r in res))


if __name__ == "__main__":
    sys.exit(main())
