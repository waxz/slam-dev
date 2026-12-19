"""Classic 2-D SLAM benchmark logs (Freiburg SLAM evaluation: Intel, FR079, ACES, MIT Killian Court, MIT CSAIL) ->
sequence directory in the reader's layout (data.npz), as stata_reader.py does for the Stata bags.

    python3 freiburg_reader.py <log.clf> <out_seq_dir> [--rmax 79.9]

CARMEN log: FLASER n r_1..r_n x y theta odom_x odom_y odom_theta ipc_timestamp host logger_timestamp. x y theta is the
laser pose by odometry (it includes the laser offset); it is used as the laser-frame odometry (odom, odom_imu: no IMU
in these logs). Stamps: ipc_timestamp (the relation files refer to it). Beams over 180 deg from -90 deg; 181 / 361
readings include both ends, 180 / 360 do not. Returns at or beyond --rmax (SICK max range) are no return (inf). The
SICK sweeps in ~13 ms; scans are treated as instantaneous (beam_time = 0, skew = False). Ground truth: none; the
.relations file (relative poses between stamps) is scored by eval_relations.py.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def read_odom_stream(path, laser_offset=(0.0, 0.0)):
    """The ODOM messages (stamp, robot pose) as the laser's pose: (m,) stamps sorted, (m, 3) poses. Empty if none."""
    O = []
    with open(path, errors="replace") as f:
        for line in f:
            if line.startswith("ODOM "):
                p = line.split()
                O.append((float(p[-3]), float(p[1]), float(p[2]), float(p[3])))
    if not O:
        return np.zeros(0), np.zeros((0, 3))
    O = np.array(O)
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


def read_clf(path, rmax):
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
    t = np.array(t)
    order = np.argsort(t, kind="stable")
    t, scans, odo = t[order], np.array(scans)[order], np.array(odo)[order]
    keep = np.r_[True, np.diff(t) > 1e-6]  # duplicate stamps
    return t[keep], scans[keep], odo[keep], n0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("clf")
    ap.add_argument("out")
    ap.add_argument("--rmax", type=float, default=79.9)
    a = ap.parse_args()
    t, scans, odo, n = read_clf(a.clf, a.rmax)
    inc = np.pi / (n - 1) if n % 2 == 1 else np.pi / n
    ang = -np.pi / 2 + np.arange(n) * inc
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    odo[:, 2] = np.unwrap(odo[:, 2])
    dt = float(np.median(np.diff(t)))
    # the odometry stream with its own stamps (ODOM lines): the front end interpolates it at run time; odom /
    # odom_imu stay the scan-embedded odometry (the last ODOM before the scan: up to the odometry period stale)
    os_t, os_p = read_odom_stream(a.clf, laser_offset(a.clf))
    extra = {"odom_stream_t": os_t, "odom_stream": os_p} if len(os_t) >= 2 else {}
    np.savez_compressed(out / "data.npz", t=t, scans=scans, angles=ang, beam_time=np.zeros(n), scan_period=dt,
                        skew=False, odom=odo, odom_imu=odo, base_T_laser=np.zeros(3), profile="freiburg", **extra)
    meta = {"log": str(a.clf), "scans": len(t), "beams": int(n), "angle_inc_deg": float(np.degrees(inc)),
            "duration_s": float(t[-1] - t[0]), "scan_dt_median_s": dt, "valid_beam_frac": float(np.isfinite(scans).mean()),
            "range_p50_m": float(np.median(scans[np.isfinite(scans)])),
            "odom_path_m": float(np.hypot(*np.diff(odo[:, :2], axis=0).T).sum()), "odom_stream_msgs": int(len(os_t))}
    (out / "meta.json").write_text(json.dumps(meta, indent=1))
    print(json.dumps(meta))


if __name__ == "__main__":
    main()
