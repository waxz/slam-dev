"""slam3d_fastmq on a replay gives the poses slam3d gives on the recording (MOLA's Husky fragment: an IMU turned by 180 deg)."""
import os
import subprocess
import sys
import threading
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "lio" / "tools"))
import lid  # noqa: E402

BUILD = ROOT / "lidar3d_slam" / "cpp" / "build"
LOADER = ROOT / "lio" / "build" / "loader3d"
CONF = ROOT / "lidar3d_slam" / "config" / "lidar_imu.conf"
REC = Path("/mnt/disk-1/datasets/lio/mola_husky/husky_benches_fragment.lid")


@pytest.mark.skipif(not all(p.exists() for p in (BUILD / "slam3d_fastmq", BUILD / "slam3d", LOADER, REC)), reason="not built, or no recording")
def test_live_equals_recording(tmp_path):
    fastmq = pytest.importorskip("fastmq")
    prefix = f"t3d_{os.getpid()}"
    subprocess.run([BUILD / "slam3d", REC, "--config", CONF, "--out", tmp_path / "p.txt"], check=True, capture_output=True, timeout=60)
    live = subprocess.Popen([BUILD / "slam3d_fastmq", "--config", CONF, "--prefix", prefix, "--out", tmp_path / "live"])
    load = subprocess.Popen([LOADER, REC, "--prefix", prefix, "--speed", "0"], stdout=subprocess.DEVNULL)
    stop = threading.Event()

    def wheel():  # the loader waits for a reader of the wheel odometry
        s = fastmq.Subscriber(prefix + ".odom", max_size=lid.SMALL_BYTES, capacity=lid.SMALL_CAP)
        while not stop.is_set():
            m = s.receive(timeout=0.1)
            if m is not None and m.type == lid.END:
                return

    th = threading.Thread(target=wheel)
    th.start()
    try:
        assert live.wait(timeout=60) == 0
    finally:
        stop.set()
        for p in (live, load):
            if p.poll() is None:
                p.terminate()
            p.wait()
        th.join()
        for t in ("meta", "lidar", "imu", "odom"):
            Path(f"/dev/shm/{prefix}.{t}").unlink(missing_ok=True)
    T = np.asarray(lid.LidFile(REC).meta["extrinsics"]["T_imu_lidar"], float).reshape(4, 4)
    P = T @ np.loadtxt(tmp_path / "p.txt").reshape(-1, 4, 4) @ np.linalg.inv(T)
    L = np.loadtxt(tmp_path / "live" / "traj.tum")
    assert len(L) == len(P) == 60
    assert np.abs(L[:, 1:4] - P[:, :3, 3]).max() < 2e-6
