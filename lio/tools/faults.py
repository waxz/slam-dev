#!/usr/bin/env python3
"""Fault injection: a LID1 recording with defects, as a stream on stdout (nothing is written to disk).

    python lio/tools/faults.py REC.lid --fault KIND:START:SECONDS[:VALUE] ... [--until S] | slam3d - ...

START and SECONDS count from the first sweep; the fault holds for the sweeps that begin in [START, START + SECONDS).
KIND     what happens to these records
  drop     the sweeps are missing (the IMU goes on)
  empty    the sweeps have no points
  sparse   a share VALUE (0.002) of the points remains
  blocked  something covers the sensor: a share VALUE (1) of the points, one sector, at 1 to 1.5 m
  noise    a share VALUE (1) of the points at a random range up to 20 m; 1: a scan of nowhere
  turned   the sweep is turned by VALUE (40) degrees about z, against the gyro
  double   every sweep is sent twice (same stamp)
  imu      the IMU samples are missing
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lid  # noqa: E402

DEFAULT = {"sparse": 0.002, "turned": 40.0, "noise": 1.0, "blocked": 1.0}
KINDS = ("drop", "empty", "sparse", "blocked", "noise", "turned", "double", "imu")


def parse(text):
    q = text.split(":")
    if q[0] not in KINDS or len(q) not in (3, 4):
        raise ValueError(f"{text}: KIND:START:SECONDS[:VALUE], KIND one of {', '.join(KINDS)}")
    return q[0], float(q[1]), float(q[2]), float(q[3]) if len(q) == 4 else DEFAULT.get(q[0], 0.0)


def damage(kind, value, payload, rng):
    """The lidar payloads that replace one."""
    v, seq, _n, sensor, stamp, t_end = lid.LIDAR_HEAD.unpack_from(payload)
    if kind == "drop":
        return []
    if kind == "double":
        return [payload, payload]
    p = lid.parse_lidar(payload)[2].copy()
    xyz = np.c_[p["x"], p["y"], p["z"]].astype(float)
    if kind == "empty":
        p = p[:0]
    elif kind == "sparse":
        p = p[rng.random(len(p)) < value]
    elif kind == "turned":
        c, s = np.cos(np.radians(value)), np.sin(np.radians(value))
        p["x"], p["y"] = c * xyz[:, 0] - s * xyz[:, 1], s * xyz[:, 0] + c * xyz[:, 1]
    else:
        r = rng.uniform(1.0, 1.5 if kind == "blocked" else 20.0, len(p)) / np.maximum(np.linalg.norm(xyz, axis=1), 1e-6)
        if value < 1 and kind == "noise":
            r[rng.random(len(p)) >= value] = 1.0
        elif value < 1:
            r[(np.arctan2(xyz[:, 1], xyz[:, 0]) / (2 * np.pi)) % 1.0 >= value] = 1.0
        p["x"], p["y"], p["z"] = (xyz * r[:, None]).T
    return [lid.LIDAR_HEAD.pack(v, seq, len(p), sensor, stamp, t_end) + p.tobytes()]


def stream(rec, faults, out, until=0.0, seed=0):
    """Writes the damaged recording; returns the number of sweeps touched."""
    f, rng = lid.LidFile(rec), np.random.default_rng(seed)
    out.write(bytes(f.buf[:f.first]))
    t0 = lid.LIDAR_HEAD.unpack_from(f.buf, int(f.lidar_offsets[0]) + 16)[4]
    touched = 0
    for kind, sensor, stamp, payload in f.records():
        t = stamp - t0
        if until and t > until:
            break
        hit = [q for q in faults if q[1] <= t < q[1] + q[2]]
        parts = [payload]
        if kind == lid.IMU and any(q[0] == "imu" for q in hit):
            continue
        if kind == lid.LIDAR:
            for q in hit:
                if q[0] != "imu":
                    parts = [r for p in parts for r in damage(q[0], q[3], p, rng)]
                    touched += 1
        for p in parts:
            out.write(lid.REC_HEAD.pack(kind, sensor, 0, len(p), stamp))
            out.write(p)
            out.write(b"\0" * (lid.pad8(len(p)) - len(p)))
    out.write(b"IDX1" + b"\0" * 8)
    out.flush()
    return touched


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rec"), ap.add_argument("--fault", action="append", default=[], type=parse)
    ap.add_argument("--until", type=float, default=0.0, help="stop after this many seconds")
    a = ap.parse_args()
    try:
        n = stream(a.rec, a.fault, sys.stdout.buffer, a.until)
    except BrokenPipeError:
        return 0
    print(f"{n} sweeps changed", file=sys.stderr)


if __name__ == "__main__":
    sys.exit(main())
