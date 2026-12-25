"""The built `vslam` as the web UI runs it: a recording in, the stream out, commands on a standard input that stays open. Needs OpenCV and the build."""
import io
import json
import struct
import subprocess
import sys
import threading
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
import vso  # noqa: E402
VSLAM = HERE / "cpp" / "build" / "vslam"
pytestmark = pytest.mark.skipif(not VSLAM.exists(), reason="cpp/build/vslam is not built")


def recording(d, frames=45):
    """A wall with paint, 2 m ahead, seen by two pinhole-like cameras that slide sideways, 1 cm per image."""
    rng = np.random.default_rng(0)
    wall = cv2.GaussianBlur(rng.uniform(0, 255, (700, 1200)).astype(np.float32), (0, 0), 2.5)
    wall = np.clip((wall - wall.mean()) * 5 + 128, 0, 255).astype(np.uint8)
    f, b = 200.0, 0.1
    v, u = np.mgrid[0:240, 0:320].astype(np.float32)
    x, y = (u - 160) / f, (v - 120) / f
    r = np.hypot(x, y)
    k = np.where(r > 1e-9, np.tan(r) / np.maximum(r, 1e-9), 1)   # equidistant camera: the angle grows with the pixel
    X, Y = (x * k * 2).astype(np.float32), (y * k * 2).astype(np.float32)
    with open(d / "w.cam", "wb") as out:
        out.write(b"CAM1" + bytes(4))
        for i in range(frames):
            t = 10 + i / 30
            for j in range(6):
                out.write(struct.pack("<BBHId6d", 2, 0, 0, 48, t - 1 / 30 + j / 180, *([0.0] * 6)))
            for cam in (0, 1):
                at = 0.01 * i - b * cam
                im = cv2.remap(wall, (X + at) * 150 + 500, Y * 150 + 350, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
                e = cv2.imencode(".png", im)[1].tobytes()
                out.write(struct.pack("<BBHId", 1, cam, 0, len(e), t) + e)
    cam = {"K": [f, f, 160.0, 120.0], "D": [0.0, 0.0, 0.0, 0.0], "size": [320, 240]}
    T10, eye = np.eye(4), np.eye(4)
    T10[0, 3] = b
    (d / "w.json").write_text(json.dumps({"cams": [cam, cam], "T_cam1_cam0": T10.ravel().tolist(), "T_cam0_imu": eye.ravel().tolist(), "t_imu_minus_cam": 0.0}))
    return d / "w.cam"


def records(raw):
    return list(vso.read(io.BytesIO(raw)))


def finish(p):
    t = threading.Timer(60, p.kill)
    t.start()
    raw = p.stdout.read()
    t.cancel()
    return raw


def test_stream_and_poses(tmp_path):
    rec = recording(tmp_path)
    p = subprocess.Popen([str(VSLAM), str(rec), "--stream", "--speed", "0"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    raw = finish(p)   # standard input is still open: the program must end all the same
    assert p.wait(10) == 0
    r = records(raw)
    assert r[0][0] == 10 and r[-1][0] == 14 and r[-1][2]["lost"] == 0
    pose = np.array([(*b[0], *b[1]) for k, _, b in r if k == 11])
    assert len(pose) == 45 and np.allclose(pose[0], [0, 0, 0, 0, 0, 0, 1], atol=1e-12)
    truth = np.c_[0.01 * np.arange(45), np.zeros((45, 2))]
    assert np.abs(pose[:, :3] - truth).max() < 0.01
    pts = np.concatenate([b[0] for k, _, b in r if k == 12])
    assert abs(np.median(pts[:, 2]) - 2) < 0.03


def test_stop(tmp_path):
    p = subprocess.Popen([str(VSLAM), str(recording(tmp_path)), "--stream", "--speed", "0.05"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    p.stdin.write(b"stop\n"), p.stdin.flush()
    raw = finish(p)
    assert p.wait(10) == 0
    end = records(raw)[-1][2]
    assert end["stopped"] and end["frames"] < 45


def test_bag_directly(tmp_path):
    """A ROS 1 bag, whole or in two parts, gives the same poses as the .cam made from it; a damaged one ends with a message."""
    rosbags = pytest.importorskip("rosbags.rosbag1")
    from rosbags.typesys import Stores, get_typestore
    ts = get_typestore(Stores.ROS1_NOETIC)
    T = ts.types
    rec = recording(tmp_path)
    raw, i, msgs = rec.read_bytes(), 8, []
    while i < len(raw):
        kind, cam, _, n, t = struct.unpack_from("<BBHId", raw, i)
        msgs.append((kind, cam, t, raw[i + 16:i + 16 + n]))
        i += 16 + n

    def write(path, part):
        w = rosbags.Writer(path)
        w.set_compression(rosbags.Writer.CompressionFormat.LZ4)
        with w:
            c = [w.add_connection(f"/alphasense_driver_ros/cam{k}/compressed", "sensor_msgs/msg/CompressedImage", typestore=ts) for k in (0, 1)]
            imu = w.add_connection("/alphasense_driver_ros/imu", "sensor_msgs/msg/Imu", typestore=ts)
            for k, (kind, cam, t, d) in enumerate(part):
                h = T["std_msgs/msg/Header"](seq=k, stamp=T["builtin_interfaces/msg/Time"](sec=int(t), nanosec=round((t - int(t)) * 1e9)), frame_id="x")
                if kind == 1:
                    con, m = c[cam], T["sensor_msgs/msg/CompressedImage"](header=h, format="png", data=np.frombuffer(d, np.uint8))
                else:
                    v, z = struct.unpack("<6d", d), np.zeros(9)
                    V = T["geometry_msgs/msg/Vector3"]
                    con, m = imu, T["sensor_msgs/msg/Imu"](header=h, orientation=T["geometry_msgs/msg/Quaternion"](0.0, 0.0, 0.0, 1.0), orientation_covariance=z, angular_velocity=V(*v[:3]),
                                                            angular_velocity_covariance=z, linear_acceleration=V(*v[3:]), linear_acceleration_covariance=z)
                w.write(con, int(t * 1e9), ts.serialize_ros1(m, con.msgtype))
    write(tmp_path / "all.bag", msgs)
    write(tmp_path / "a.bag", msgs[:150]), write(tmp_path / "b.bag", msgs[150:])

    def run(src, out):
        return subprocess.run([str(VSLAM), str(src), "--json", str(tmp_path / "w.json"), "--out", str(tmp_path / out)], capture_output=True, text=True, timeout=60)
    want = None
    for src, out in ((rec, "cam"), (tmp_path / "all.bag", "bag"), (f"{tmp_path / 'a.bag'},{tmp_path / 'b.bag'}", "parts")):
        assert run(src, out).returncode == 0
        p = np.loadtxt(tmp_path / f"{out}.live.txt")
        want = p if want is None else want
        assert p.shape == want.shape and np.abs(p - want).max() < 1e-6   # stamps are whole nanoseconds in a bag
    b = (tmp_path / "all.bag").read_bytes()
    (tmp_path / "cut.bag").write_bytes(b[:len(b) // 2])
    r = run(tmp_path / "cut.bag", "x")
    assert r.returncode == 1 and "bag:" in r.stderr
