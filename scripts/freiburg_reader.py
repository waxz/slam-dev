"""Classic 2-D SLAM benchmark logs (Freiburg SLAM evaluation: Intel, FR079, ACES, MIT Killian Court, MIT CSAIL) ->
sequence directory in the reader's layout (data.npz), as stata_reader.py does for the Stata bags.

    python3 freiburg_reader.py <log.clf> <out_seq_dir> [--rmax 79.9]

CARMEN log: FLASER n r_1..r_n x y theta odom_x odom_y odom_theta ipc_timestamp host logger_timestamp. x y theta is the
laser pose by odometry (it includes the laser offset); it is used as the laser-frame odometry (odom, odom_imu: no IMU
in these logs). Stamps: ipc_timestamp (the relation files refer to it). Beams over 180 deg from -90 deg; 181 / 361
readings include both ends, 180 / 360 do not. Returns at or beyond --rmax (SICK max range) are no return (inf). The
Out-of-order stamps: sorted, unless the headings are smoother in file order; then the stamps are wrong and the clock is
rebuilt from the message count (intel: ODOM at exactly 10 Hz, stamped in bursts up to 2.9 s off; mit-killian: sorted).
The original scan stamps are kept as t_log, and --relations writes <out>/relations in the rebuilt stamps. The
SICK sweeps in ~13 ms; scans are treated as instantaneous (beam_time = 0, skew = False). Ground truth: none; the
.relations file (relative poses between stamps) is scored by eval_relations.py.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def rebuilt_clock(path):
    """(ODOM stamps, scan stamps) in file order from the message count, or None when the log's stamps can be sorted.

    A log whose stamps step back was either written out of order (sorting makes the headings smooth) or stamped wrongly
    (they are smooth as written). The second needs ODOM messages at a constant rate: stamp = offset + period x count.
    A scan comes a constant delay after the ODOM message before it (the median where the stamps are regular)."""
    kind, t, th, n0 = [], [], [], None
    with open(path, errors="replace") as f:
        for line in f:
            if line.startswith("ODOM "):
                p = line.split()
                kind.append(0), t.append(float(p[-3])), th.append(float(p[3]))
            elif line.startswith("FLASER"):
                p = line.split()
                n = int(p[1])
                n0 = n if n0 is None else n0
                if n == n0:
                    kind.append(1), t.append(float(p[8 + n])), th.append(float(p[4 + n]))
    kind, t, th = np.array(kind), np.array(t), np.array(th)
    o = kind == 0
    if o.sum() < 100 or not (np.diff(t[o]) < 0).any():
        return None

    def turning(h):
        return np.abs((np.diff(h) + np.pi) % (2 * np.pi) - np.pi).sum()

    if turning(th[o]) <= turning(th[o][np.argsort(t[o], kind="stable")]):
        count = np.cumsum(o) - 1.0
        period, offset = np.polyfit(count[o], t[o] - t[0], 1)
        d = t[1:] - t[:-1]
        d = d[(kind[1:] == 1) & (kind[:-1] == 0)]
        d = d[(d > 0.1 * period) & (d < period)]
        c = t[0] + offset + period * count
        return c[o], c[~o] + (float(np.median(d)) if len(d) else 0.0)
    return None


def read_odom_stream(path, laser_offset=(0.0, 0.0), stamps=None):
    """The ODOM messages (stamp, robot pose) as the laser's pose: (m,) stamps sorted, (m, 3) poses. Empty if none.
    stamps: the rebuilt ones (rebuilt_clock), in file order."""
    O = []
    with open(path, errors="replace") as f:
        for line in f:
            if line.startswith("ODOM "):
                p = line.split()
                O.append((float(p[-3]), float(p[1]), float(p[2]), float(p[3])))
    if not O:
        return np.zeros(0), np.zeros((0, 3))
    O = np.array(O)
    if stamps is not None:
        O[:, 0] = stamps
    O = O[np.argsort(O[:, 0], kind="stable")]
    c, s = np.cos(O[:, 3]), np.sin(O[:, 3])
    P = np.c_[O[:, 1] + c * laser_offset[0] - s * laser_offset[1], O[:, 2] + s * laser_offset[0] + c * laser_offset[1], O[:, 3]]
    return O[:, 0], P


def laser_offset(path):
    """The laser's position in the robot frame: FLASER's laser pose vs its odometry pose (median)."""
    d = []
    with open(path, errors="replace") as f:
        for line in f:
            if line.startswith("FLASER"):
                p = line.split()
                n = int(p[1])
                x, y, th, ox, oy, oth = (float(v) for v in p[2 + n : 8 + n])
                c, s = np.cos(oth), np.sin(oth)
                d.append((c * (x - ox) + s * (y - oy), -s * (x - ox) + c * (y - oy)))
    return np.median(np.array(d), 0) if d else np.zeros(2)


def read_clf(path, rmax, stamps=None):
    """stamps, scans, odometry, beams, the log's own stamps; `stamps`: the rebuilt ones (rebuilt_clock)"""
    t, scans, odo = [], [], []
    n0 = None
    with open(path, errors="replace") as f:
        for line in f:
            if not line.startswith("FLASER"):
                continue
            p = line.split()
            n = int(p[1])
            if n0 is None:
                n0 = n
            if n != n0:
                continue
            r = np.array(p[2 : 2 + n], float)
            x, y, th = (float(v) for v in p[2 + n : 5 + n])
            ts = float(p[8 + n])
            r = np.where((r >= rmax) | (r <= 0.01), np.inf, r)
            t.append(ts)
            scans.append(r.astype(np.float32))
            odo.append((x, y, th))
    t_log = np.array(t)
    t = t_log if stamps is None else stamps
    order = np.argsort(t, kind="stable")
    t, t_log, scans, odo = t[order], t_log[order], np.array(scans)[order], np.array(odo)[order]
    keep = np.r_[True, np.diff(t) > 1e-6]  # duplicate stamps
    return t[keep], scans[keep], odo[keep], n0, t_log[keep]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("clf")
    ap.add_argument("out")
    ap.add_argument("--rmax", type=float, default=79.9)
    ap.add_argument("--relations", help="the log's .relations file: with a rebuilt clock, written to <out>/relations in it")
    a = ap.parse_args()
    clock = rebuilt_clock(a.clf)
    t, scans, odo, n, t_log = read_clf(a.clf, a.rmax, clock[1] if clock else None)
    inc = np.pi / (n - 1) if n % 2 == 1 else np.pi / n
    ang = -np.pi / 2 + np.arange(n) * inc
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    odo[:, 2] = np.unwrap(odo[:, 2])
    dt = float(np.median(np.diff(t)))
    # the odometry stream with its own stamps (ODOM lines): the front end interpolates it at run time; odom /
    # odom_imu stay the scan-embedded odometry (the last ODOM before the scan: up to the odometry period stale)
    os_t, os_p = read_odom_stream(a.clf, laser_offset(a.clf), clock[0] if clock else None)
    extra = {"odom_stream_t": os_t, "odom_stream": os_p} if len(os_t) >= 2 else {}
    if clock:
        extra["t_log"] = t_log
        if a.relations:
            R = np.loadtxt(a.relations, ndmin=2)
            o = np.argsort(t_log)
            for c in (0, 1):
                k = np.clip(np.searchsorted(t_log[o], R[:, c]), 1, len(o) - 1)
                k = np.where(np.abs(t_log[o][k - 1] - R[:, c]) < np.abs(t_log[o][k] - R[:, c]), k - 1, k)
                hit = np.abs(t_log[o][k] - R[:, c]) < 1e-5
                R[:, c] = np.where(hit, t[o][k], -1.0)  # -1: no such scan (eval_relations skips and counts it)
            np.savetxt(out / "relations", R, fmt="%.6f")
        else:
            print("rebuilt clock: score with <out>/relations (--relations), not with the log's own file")
    np.savez_compressed(out / "data.npz", t=t, scans=scans, angles=ang, beam_time=np.zeros(n), scan_period=dt,
                        skew=False, odom=odo, odom_imu=odo, base_T_laser=np.zeros(3), profile="freiburg", **extra)
    meta = {"log": str(a.clf), "scans": len(t), "beams": int(n), "angle_inc_deg": float(np.degrees(inc)),
            "duration_s": float(t[-1] - t[0]), "scan_dt_median_s": dt, "valid_beam_frac": float(np.isfinite(scans).mean()),
            "range_p50_m": float(np.median(scans[np.isfinite(scans)])),
            "odom_path_m": float(np.hypot(*np.diff(odo[:, :2], axis=0).T).sum()), "odom_stream_msgs": int(len(os_t)), "clock_rebuilt": bool(clock)}
    (out / "meta.json").write_text(json.dumps(meta, indent=1))
    print(json.dumps(meta))


if __name__ == "__main__":
    main()
