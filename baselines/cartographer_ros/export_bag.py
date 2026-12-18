"""Write a ROS 2 bag (/scan, /imu, /odom) from a sim_generate.py data.npz.

Run with the ROS environment sourced (``source /opt/ros/jazzy/setup.bash``).
"""

import argparse
import os

import numpy as np
import rosbag2_py
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu, LaserScan


def filter_scan(r, win=5, gate=0.4):
    """Beam-neighbourhood median: drops isolated spurious returns, smooths range noise."""
    n = len(r)
    h = win // 2
    idx = (np.arange(n)[:, None] + np.arange(-h, h + 1)[None]) % n
    nb = r[idx]
    nb = np.where(np.isfinite(nb), nb, np.nan)
    with np.errstate(all="ignore"):
        med = np.nanmedian(nb, axis=1)
    keep = np.isfinite(r) & np.isfinite(med) & (np.abs(r - med) < gate)
    return np.where(keep, med, np.inf)


def stamp(t: float) -> Time:
    return Time(sec=int(t), nanosec=round((t - int(t)) * 1e9))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("npz")
    ap.add_argument("bag")
    ap.add_argument("--odom-key", default="odom", help="odom or odom_imu")
    a = ap.parse_args()
    d = np.load(a.npz)
    t, odom, imu, scans, ang = d["t"], d[a.odom_key], d["imu"], d["scans"], d["angles"]
    w = rosbag2_py.SequentialWriter()
    w.open(
        rosbag2_py.StorageOptions(uri=a.bag, storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("", ""),
    )
    for name, typ in (
        ("/scan", "sensor_msgs/msg/LaserScan"),
        ("/imu", "sensor_msgs/msg/Imu"),
        ("/odom", "nav_msgs/msg/Odometry"),
    ):
        w.create_topic(
            rosbag2_py.TopicMetadata(
                id=0, name=name, type=typ, serialization_format="cdr"
            )
        )
    for i, ti in enumerate(t):
        ns = round(ti * 1e9) + 1_000_000_000  # avoid stamp 0
        st = stamp(ti + 1.0)
        dt0 = (t[1] - t[0]) if len(t) > 1 else 0.1
        # Cartographer expects a >=100 Hz IMU: repeat each step's gyro sample
        up = int(os.environ.get("IMU_UP", max(1, round(dt0 * 100))))  # steps -> ~100 Hz
        for k in range(up):
            # sample k covers (t_i - dt + k*dt/up, t_i - dt + (k+1)*dt/up]
            tk = ti - ((t[1] - t[0]) if len(t) > 1 else 0.0) * (1 - (k + 1) / up)
            m = Imu()
            m.header.stamp, m.header.frame_id = stamp(tk + 1.0), "base_link"
            m.orientation_covariance[0] = -1.0
            m.angular_velocity.z = float(imu[i, 0]) - float(
                os.environ.get("IMU_BIAS", 0.0)
            )
            m.linear_acceleration.x, m.linear_acceleration.y = (
                float(imu[i, 1]),
                float(imu[i, 2]),
            )
            m.linear_acceleration.z = 9.81
            w.write("/imu", serialize_message(m), round((tk + 1.0) * 1e9))
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = st, "odom", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = (
            float(odom[i, 0]),
            float(odom[i, 1]),
        )
        o.pose.pose.orientation.z = float(np.sin(odom[i, 2] / 2))
        o.pose.pose.orientation.w = float(np.cos(odom[i, 2] / 2))
        w.write("/odom", serialize_message(o), ns)
        s = LaserScan()
        s.header.stamp, s.header.frame_id = (
            stamp(ti + 1.0 + float(os.environ.get("SCAN_SHIFT", "0"))),
            "base_link",
        )
        s.angle_min = float(ang[0])
        s.angle_increment = float(ang[1] - ang[0])
        s.angle_max = float(ang[-1])
        s.range_min, s.range_max = 0.1, float(os.environ.get("SIM_LIDAR_RANGE", 20.0))
        s.scan_time = float(t[1] - t[0])
        if "skew" in d.files and bool(d["skew"]):
            s.time_increment = s.scan_time / len(ang)  # beams swept over the period
        if os.environ.get("SCAN_FILTER") == "1":
            scans_i = filter_scan(scans[i].astype(float))
        else:
            scans_i = scans[i]
        s.ranges = [float(r) if np.isfinite(r) else float("inf") for r in scans_i]
        w.write("/scan", serialize_message(s), ns)


if __name__ == "__main__":
    main()
