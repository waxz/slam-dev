"""make_cam.py OUT.cam BAG [BAG ...]: the stereo pair and the camera's IMU of ROS 1 / ROS 2 bags as a CAM1 recording for run_cam. No ROS needed (rosbags).

CAM1: "CAM1" + 4 zero bytes, then records in time order: u8 kind (1 image, 2 IMU), u8 camera, u16 0, u32 size, f64 stamp (s), payload.
Image: the compressed image as recorded; raw images (sensor_msgs/Image, 8 bit grey) are stored as PNG, without loss (needs OpenCV). IMU: 6 f64, gyro x y z (rad/s), acc x y z (m/s^2). Several bags: the parts of one recording, in order."""
import argparse, heapq, os, struct
from pathlib import Path
from rosbags.highlevel import AnyReader

a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
a.add_argument("out"), a.add_argument("bags", nargs="+")
a.add_argument("--cam0", default="/alphasense_driver_ros/cam0/compressed"), a.add_argument("--cam1", default="/alphasense_driver_ros/cam1/compressed")
a.add_argument("--imu", default="/alphasense_driver_ros/imu")
a = a.parse_args()


def image(m):
    if hasattr(m, "format"):
        return bytes(m.data)
    import cv2
    import numpy as np

    if m.encoding not in ("mono8", "8UC1"):
        raise SystemExit(f"{m.encoding} images: only 8 bit grey so far")
    return cv2.imencode(".png", np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, : m.width], [cv2.IMWRITE_PNG_COMPRESSION, 1])[1].tobytes()


heap, k, last, n = [], 0, 0.0, {"cam0": 0, "cam1": 0, "imu": 0}
part = a.out + ".part"
with open(part, "wb") as w:
    w.write(b"CAM1" + b"\0" * 4)

    def flush(limit):
        global last
        while heap and heap[0][0] < limit:
            t, _, _, kind, cam, p = heapq.heappop(heap)
            assert t >= last, "messages out of order by more than 1 s"
            last = t
            w.write(struct.pack("<BBHId", kind, cam, 0, len(p), t) + p)
            n["imu" if kind == 2 else f"cam{cam}"] += 1

    for b in a.bags:
        with AnyReader([Path(b)]) as r:
            for c, _, raw in r.messages([c for c in r.connections if c.topic in (a.cam0, a.cam1, a.imu)]):
                m = r.deserialize(raw, c.msgtype)
                t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
                k += 1
                if c.topic == a.imu:
                    g, f = m.angular_velocity, m.linear_acceleration
                    heapq.heappush(heap, (t, 0, k, 2, 0, struct.pack("<6d", g.x, g.y, g.z, f.x, f.y, f.z)))
                else:
                    cam = int(c.topic == a.cam1)
                    heapq.heappush(heap, (t, 1 + cam, k, 1, cam, image(m)))
                flush(t - 1.0)
    flush(float("inf"))
os.replace(part, a.out)
print(a.out, n)
