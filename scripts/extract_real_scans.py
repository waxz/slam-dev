"""Dump the first N seconds of the horizontal lidar of the official Cartographer bag.

Run with ROS sourced and /usr/bin/python3.12:
  extract_real_scans.py BAG_DIR OUT.npz [--secs 120]
"""

import argparse

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import MultiEchoLaserScan


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("out")
    ap.add_argument("--secs", type=float, default=120)
    a = ap.parse_args()
    r = rosbag2_py.SequentialReader()
    r.open(
        rosbag2_py.StorageOptions(uri=a.bag, storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("", ""),
    )
    ts, rs = [], []
    t0 = None
    ang = None
    while r.has_next():
        n, d, t = r.read_next()
        if n != "horizontal_laser_2d":
            continue
        m = deserialize_message(d, MultiEchoLaserScan)
        t0 = t if t0 is None else t0
        if (t - t0) * 1e-9 > a.secs:
            break
        if ang is None:
            ang = m.angle_min + m.angle_increment * np.arange(len(m.ranges))
            rmax = m.range_max
        ts.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        rs.append([e.echoes[0] if len(e.echoes) else np.inf for e in m.ranges])
    np.savez_compressed(
        a.out, t=np.array(ts), scans=np.array(rs, np.float32), angles=ang, range_max=rmax
    )
    print(len(ts), "scans", len(ang), "beams")


if __name__ == "__main__":
    main()
