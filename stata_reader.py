"""MIT Stata Center data set (https://projects.csail.mit.edu/stata/) -> the 2-D SLAM input format used here.

    python3 stata_reader.py <bag> <out_dir> [--gt <*.gt.laser.poses> ...]

Reads a ROS1 bag without ROS (``rosbags``) and writes:

  out_dir/data.npz   sensor data only (what a SLAM front end may see):
      t            (n,)   scan stamp = time of the first beam (s, unix)
      scans        (n, N) ranges (m, float32), inf where invalid or outside [range_min, range_max]
      angles       (N,)   beam angles in the laser frame (rad)
      beam_time    (N,)   time of beam j after the stamp (j * time_increment, s)
      scan_period  ()     median time between scans (s)
      odom         (n, 3) wheel odometry (/base_odometry/odom) at t, as the LASER pose (x, y, yaw)
      odom_imu     (n, 3) wheel + IMU EKF (/robot_pose_ekf/odom_combined) at t, as the LASER pose
      imu_t, imu_gyro, imu_acc   IMU (/torso_lift_imu/data, 100 Hz) rotated into the body frame (full 3-D
                                 rotation from /tf: on the PR2 the IMU is mounted upside down)
      base_T_laser (3,)   laser pose in the odometry body frame (x, y, yaw), from /tf
      body_R_imu   (3, 3) rotation of the IMU frame in the body frame (from /tf)
  out_dir/gt.tum     ground-truth LASER poses (floor-plan frame) from the given .gt.laser.poses files
                     (evaluation only; never an input of a front end)
  out_dir/meta.json  topics, frames, counts, laser geometry, ground-truth coverage

The ground truth of this data set is the laser pose in the building's floor-plan frame, made by aligning scans to
the plan every ~4 s with scan matching in between (2-3 cm per pose, per the data set's page). Odometry is converted to
the laser frame so estimate and ground truth describe the same point.
"""

from __future__ import annotations

import argparse
import itertools
import json
from pathlib import Path

import numpy as np

TOPIC_SCAN = "/base_scan"
TOPIC_ODOM = "/base_odometry/odom"
TOPIC_EKF = "/robot_pose_ekf/odom_combined"
TOPIC_IMU = "/torso_lift_imu/data"
TOPIC_TF = "/tf"


def stamp(h) -> float:
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def yaw_q(q) -> float:
    return float(
        np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    )


def comp(a, b):
    """SE(2) a * b, rows broadcast."""
    a, b = np.atleast_2d(a), np.atleast_2d(b)
    c, s = np.cos(a[:, 2]), np.sin(a[:, 2])
    th = (a[:, 2] + b[:, 2] + np.pi) % (2 * np.pi) - np.pi
    return np.c_[
        a[:, 0] + c * b[:, 0] - s * b[:, 1], a[:, 1] + s * b[:, 0] + c * b[:, 1], th
    ]


def interp_pose(tq, ts, P):
    """Poses P (m, 3) at times ts interpolated at tq (yaw unwrapped)."""
    o = np.argsort(ts)
    ts, P = ts[o], P[o]
    yaw = np.unwrap(P[:, 2])
    out = np.c_[
        np.interp(tq, ts, P[:, 0]), np.interp(tq, ts, P[:, 1]), np.interp(tq, ts, yaw)
    ]
    out[:, 2] = (out[:, 2] + np.pi) % (2 * np.pi) - np.pi
    return out


def read_bag(bag: Path):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    ts = get_typestore(Stores.ROS1_NOETIC)
    scans, st, odom, ekf, imu, tf = [], [], [], [], [], {}
    geom = None
    with AnyReader([bag], default_typestore=ts) as r:
        want = {TOPIC_SCAN, TOPIC_ODOM, TOPIC_EKF, TOPIC_IMU, TOPIC_TF}
        conns = [c for c in r.connections if c.topic in want]
        for conn, _t, raw in r.messages(connections=conns):
            m = r.deserialize(raw, conn.msgtype)
            if conn.topic == TOPIC_SCAN:
                rr = np.array(
                    m.ranges, np.float32
                )  # copy: rosbags returns a read-only view
                bad = ~np.isfinite(rr) | (rr < m.range_min) | (rr > m.range_max)
                rr[bad] = np.inf
                g = (
                    len(rr),
                    float(m.angle_min),
                    float(m.angle_increment),
                    float(m.time_increment),
                    m.header.frame_id,
                    float(m.range_min),
                    float(m.range_max),
                    float(m.scan_time),
                )
                if geom is None:
                    geom = g
                if g[:5] != geom[:5]:
                    continue  # geometry change mid-bag: skip (counted in meta)
                scans.append(rr)
                st.append(stamp(m.header))
            elif conn.topic == TOPIC_ODOM:
                p = m.pose.pose
                odom.append(
                    (
                        stamp(m.header),
                        p.position.x,
                        p.position.y,
                        yaw_q(p.orientation),
                        m.header.frame_id,
                        m.child_frame_id,
                    )
                )
            elif conn.topic == TOPIC_EKF:
                p = m.pose.pose
                ekf.append(
                    (stamp(m.header), p.position.x, p.position.y, yaw_q(p.orientation))
                )
            elif conn.topic == TOPIC_IMU:
                imu.append(
                    (
                        stamp(m.header),
                        m.angular_velocity.x,
                        m.angular_velocity.y,
                        m.angular_velocity.z,
                        m.linear_acceleration.x,
                        m.linear_acceleration.y,
                        m.linear_acceleration.z,
                        m.header.frame_id,
                    )
                )
            else:
                for tr in m.transforms:
                    key = (
                        tr.header.frame_id.lstrip("/"),
                        tr.child_frame_id.lstrip("/"),
                    )
                    if key not in tf:
                        tf[key] = []
                    if len(tf[key]) < 200:  # static links: a few samples suffice
                        q, v = tr.transform.rotation, tr.transform.translation
                        tf[key].append((v.x, v.y, v.z, yaw_q(q), q.x, q.y, q.z, q.w))
    return {
        "scans": scans,
        "st": st,
        "odom": odom,
        "ekf": ekf,
        "imu": imu,
        "tf": tf,
        "geom": geom,
    }


def chain(tf, parent, child):
    """2-D transform parent -> child from the (median) /tf links; breadth-first over the tree."""
    med = {k: np.median(np.array(v), 0) for k, v in tf.items()}
    frontier = [(parent, np.zeros(3), [parent])]
    seen = {parent}
    while frontier:
        f, T, path = frontier.pop(0)
        if f == child:
            return T, path
        for (a, b), v in med.items():
            if a == f and b not in seen:
                seen.add(b)
                frontier.append(
                    (b, comp(T, np.array([v[0], v[1], v[3]]))[0], [*path, b])
                )
    raise KeyError(f"no /tf path {parent} -> {child}")


def quat_R(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def chain_rot(tf, path):
    """3-D rotation of the last frame of ``path`` in the first (product of the median /tf rotations)."""
    R = np.eye(3)
    for a, b in itertools.pairwise(path):
        v = np.array(tf[(a, b)])
        q = v[
            np.argsort(v[:, 7])[len(v) // 2], 4:8
        ]  # one representative sample (rotations are static)
        R = R @ quat_R(*q)
    return R


def load_gt(files):
    rows = []
    for f in files:
        a = np.loadtxt(f, delimiter=",", ndmin=2)
        rows.append(np.c_[a[:, 0] * 1e-6, a[:, 1:4]])
    g = np.vstack(rows)
    return g[np.argsort(g[:, 0])]


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("bag")
    ap.add_argument("out")
    ap.add_argument("--gt", nargs="*", default=[])
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    d = read_bag(Path(a.bag))
    N, amin, ainc, tinc, laser_frame, rmin, rmax, scan_time = d["geom"]
    t = np.array(d["st"])
    scans = np.vstack(d["scans"])
    o = np.argsort(t)
    t, scans = t[o], scans[o]

    od = d["odom"]
    body = od[0][5].lstrip("/") or "base_footprint"
    T_bl, path_l = chain(d["tf"], body, laser_frame.lstrip("/"))
    imu_frame = d["imu"][0][7].lstrip("/") if d["imu"] else ""
    try:
        _T_bi, path_i = chain(d["tf"], body, imu_frame)
        R_bi = chain_rot(d["tf"], path_i)
    except KeyError:
        path_i, R_bi = [], np.eye(3)

    to = np.array([r[0] for r in od])
    Po = np.array([r[1:4] for r in od], float)
    odom_l = comp(interp_pose(t, to, Po), T_bl[None])
    te = np.array([r[0] for r in d["ekf"]])
    Pe = np.array([r[1:4] for r in d["ekf"]], float)
    ekf_l = comp(interp_pose(t, te, Pe), T_bl[None]) if len(te) else odom_l.copy()
    imu = np.array([r[:7] for r in d["imu"]], float) if d["imu"] else np.zeros((0, 7))

    np.savez_compressed(
        out / "data.npz",
        t=t,
        scans=scans.astype(np.float32),
        angles=amin + ainc * np.arange(N),
        beam_time=tinc * np.arange(N),
        scan_period=float(np.median(np.diff(t))),
        skew=True,
        odom=odom_l,
        odom_imu=ekf_l,
        imu_t=imu[:, 0],
        imu_gyro=imu[:, 1:4] @ R_bi.T,
        imu_acc=imu[:, 4:7] @ R_bi.T,
        base_T_laser=T_bl,
        body_R_imu=R_bi,
    )
    cov = []
    if a.gt:
        g = load_gt(a.gt)
        z = np.zeros(len(g))
        np.savetxt(
            out / "gt.tum",
            np.c_[
                g[:, 0],
                g[:, 1],
                g[:, 2],
                z,
                z,
                z,
                np.sin(g[:, 3] / 2),
                np.cos(g[:, 3] / 2),
            ],
            fmt="%.6f",
        )
        gaps = np.flatnonzero(np.diff(g[:, 0]) > 1.0)
        starts = np.r_[0, gaps + 1]
        ends = np.r_[gaps, len(g) - 1]
        cov = [
            [float(g[s, 0] - t[0]), float(g[e, 0] - t[0]), int(e - s + 1)]
            for s, e in zip(starts, ends, strict=True)
        ]
    meta = {
        "bag": str(a.bag),
        "scans": len(t),
        "duration_s": float(t[-1] - t[0]),
        "beams": int(N),
        "angle_min_deg": float(np.degrees(amin)),
        "fov_deg": float(np.degrees(ainc * (N - 1))),
        "time_increment_s": tinc,
        "sweep_s": tinc * (N - 1),
        "scan_time_s": scan_time,
        "scan_period_s": float(np.median(np.diff(t))),
        "range_min_max": [rmin, rmax],
        "valid_beam_frac": float(np.isfinite(scans).mean()),
        "laser_frame": laser_frame,
        "body_frame": body,
        "base_T_laser": T_bl.tolist(),
        "tf_path_laser": path_l,
        "imu_frame": imu_frame,
        "body_R_imu": np.round(R_bi, 4).tolist(),
        "tf_path_imu": path_i,
        "odom_msgs": len(od),
        "ekf_msgs": len(d["ekf"]),
        "imu_msgs": len(imu),
        "imu_rate_hz": float(1 / np.median(np.diff(imu[:, 0])))
        if len(imu) > 1
        else 0.0,
        "gt_segments_rel_s": cov,
    }
    (out / "meta.json").write_text(json.dumps(meta, indent=2))
    print(json.dumps(meta, indent=2))


if __name__ == "__main__":
    main()
