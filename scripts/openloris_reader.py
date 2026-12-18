"""OpenLORIS-Scene ROS1 bags -> the SLAM input (scans_odom_imu_bt.bin) and the ground truth.

    openloris_reader.py <sequence.bag> <out_dir> [--every 1]

Reads /scan (sensor_msgs/LaserScan, frame laser: a Hokuyo UTM-30LX at 40 Hz, 720 beams over 180 degrees), /odom
(nav_msgs/Odometry, base_odom -> base_link, 20 Hz), /gt (tf gt_map -> base_link at the scan stamps) and the static
base_link -> laser transform (rosbags, no ROS installation needed).

The front end estimates the laser's pose: the wheel odometry is interpolated at the scan stamps and carried to the
laser frame (odometry pose composed with base_link -> laser). The ground truth (offline laser SLAM on these scans,
labelled base_link) is written as given (gt.tum): our laser trajectories agree with it far better than with it moved by
the base_link -> laser mount (cafe1-1, front end: 5.5 cm against 22 cm), so it is in effect the laser's pose; the moved
version is kept (gt_mount.tum). Planar: x, y and the heading about z.
Each beam's time after its stamp is its index x the scan's time_increment; returns outside [range_min, range_max] are
no return (inf). --every N keeps every N-th scan (40 Hz -> 20 Hz with 2).
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def comp(a, b):
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([a[..., 0] + c * b[0] - s * b[1], a[..., 1] + s * b[0] + c * b[1], a[..., 2] + b[2]], -1)


def stamp(h) -> float:
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def read(bag: Path, every: int = 1):
    scans, st, odo, gt = [], [], [], []
    meta, base_laser = {}, None
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as r:
        con = {c.topic: c for c in r.connections}
        for c, _, raw in r.messages(connections=[con["/tf_static"]]):
            for tr in r.deserialize(raw, c.msgtype).transforms:
                if tr.header.frame_id == "base_link" and tr.child_frame_id == "laser":
                    v = tr.transform.translation
                    base_laser = (v.x, v.y, yaw_of(tr.transform.rotation))
        for c, _, raw in r.messages(connections=[con["/odom"]]):
            m = r.deserialize(raw, c.msgtype)
            p = m.pose.pose
            odo.append((stamp(m.header), p.position.x, p.position.y, yaw_of(p.orientation)))
        if "/gt" in con:
            for c, _, raw in r.messages(connections=[con["/gt"]]):
                for tr in r.deserialize(raw, c.msgtype).transforms:
                    v = tr.transform.translation
                    gt.append((stamp(tr.header), v.x, v.y, yaw_of(tr.transform.rotation)))
        for k, (c, _, raw) in enumerate(r.messages(connections=[con["/scan"]])):
            if k % every:
                continue
            m = r.deserialize(raw, c.msgtype)
            rr = np.asarray(m.ranges, np.float32)
            rr = np.where(np.isfinite(rr) & (rr >= m.range_min) & (rr <= m.range_max), rr, np.inf).astype(np.float32)
            scans.append(rr)
            st.append(stamp(m.header))
            if not meta:
                meta = {"angle_min": m.angle_min, "angle_increment": m.angle_increment, "beams": len(rr),
                        "time_increment": m.time_increment, "scan_time": m.scan_time, "range_max": m.range_max}
    if base_laser is None:
        raise SystemExit("no base_link -> laser in /tf_static")
    return np.array(st), np.array(scans), np.array(odo), np.array(gt), meta, base_laser


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("out")
    ap.add_argument("--every", type=int, default=1)
    a = ap.parse_args()
    st, scans, odo, gt, meta, bl = read(Path(a.bag), a.every)
    o = np.argsort(st)
    st, scans = st[o], scans[o]
    keep = (st >= odo[0, 0]) & (st <= odo[-1, 0])  # scans with odometry on both sides
    st, scans = st[keep], scans[keep]
    th = np.unwrap(odo[:, 3])
    od = np.c_[np.interp(st, odo[:, 0], odo[:, 1]), np.interp(st, odo[:, 0], odo[:, 2]), np.interp(st, odo[:, 0], th)]
    od_laser = comp(od, bl)  # the laser's odometry pose
    c0, s0 = math.cos(od_laser[0, 2]), math.sin(od_laser[0, 2])  # relative to the first (the front end starts at zero)
    dx, dy = od_laser[:, 0] - od_laser[0, 0], od_laser[:, 1] - od_laser[0, 1]
    od_rel = np.c_[c0 * dx + s0 * dy, -s0 * dx + c0 * dy, (od_laser[:, 2] - od_laser[0, 2] + np.pi) % (2 * np.pi) - np.pi]
    n, nb = scans.shape
    ang = meta["angle_min"] + meta["angle_increment"] * np.arange(nb)
    bt = meta["time_increment"] * np.arange(nb)
    period = float(np.median(np.diff(st)))
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "scans_odom_imu_bt.bin", "wb") as f:
        np.array([n, nb], "<i4").tofile(f)
        np.array([period], "<f8").tofile(f)
        st.astype("<f8").tofile(f)
        ang.astype("<f8").tofile(f)
        bt.astype("<f8").tofile(f)
        scans.astype("<f4").tofile(f)
        od_rel.astype("<f8").tofile(f)

    def tum(path, T):
        with open(path, "w") as f:
            for t, x, y, h in T:
                f.write(f"{t:.6f} {x:.6f} {y:.6f} 0 0 0 {math.sin(h / 2):.9f} {math.cos(h / 2):.9f}\n")

    if len(gt):
        gt = gt[np.argsort(gt[:, 0])]
        tum(out / "gt.tum", gt)
        g = comp(gt[:, 1:4], bl)
        tum(out / "gt_mount.tum", np.c_[gt[:, 0], g])
    path = float(np.sum(np.hypot(np.diff(od[:, 0]), np.diff(od[:, 1]))))
    info = {"bag": str(a.bag), "scans": int(n), "beams": int(nb), "period_s": round(period, 4),
            "duration_s": round(float(st[-1] - st[0]), 1), "odometry_path_m": round(path, 1), "ground_truth": int(len(gt)),
            "base_link_to_laser": [round(v, 4) for v in bl], **{k: (round(v, 6) if isinstance(v, float) else v) for k, v in meta.items()}}
    (out / "meta.json").write_text(json.dumps(info, indent=1))
    print(json.dumps(info))


if __name__ == "__main__":
    main()
