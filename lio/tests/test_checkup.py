"""checkup.py finds planted defects, and none in a clean recording (synthetic; the lidar's rotation is given, not matched)."""
import json
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import checkup  # noqa: E402
import diagnose  # noqa: E402
import lid  # noqa: E402

T0 = 1000.0


def rate(t):
    return np.c_[0.5 * np.sin(1.1 * (t - T0)), 0.6 * np.cos(0.7 * (t - T0)), 0.8 * np.sin(0.4 * (t - T0) + 1)] * np.clip((t - T0 - 1.5)[:, None], 0, 1)


def write(path, R_imu_lidar, seconds=40):
    rng = np.random.default_rng(0)
    T = np.eye(4)
    T[:3, :3] = R_imu_lidar
    meta = json.dumps({"extrinsics": {"T_imu_lidar": T.ravel().tolist()}}).encode()
    ti = T0 + np.arange(-2, 100 * seconds + 5) * 0.01
    gy = rate(ti) @ R_imu_lidar.T
    ac = np.tile([0, 0, 9.81], (len(ti), 1)) + rng.normal(0, 0.02, (len(ti), 3))
    P = np.zeros(2000, lid.POINT)
    d = rng.normal(size=(2000, 3))
    d *= (rng.uniform(3, 20, 2000) / np.linalg.norm(d, axis=1))[:, None]
    P["x"], P["y"], P["z"] = d.T
    P["t"] = np.linspace(0, 0.0999, 2000)
    rec = [(t, lid.IMU, lid.IMU_MSG.pack(t, *g, *a, k, 0)) for k, (t, g, a) in enumerate(zip(ti, gy, ac))]
    rec += [(T0 + 0.1 * k, lid.LIDAR, lid.LIDAR_HEAD.pack(1, k, len(P), 0, T0 + 0.1 * k, 0.1) + P.tobytes()) for k in range(10 * seconds)]
    off = []
    with open(path, "wb") as f:
        f.write(b"LID1" + struct.pack("<II", lid.VERSION, len(meta)) + meta)
        f.write(b"\0" * (lid.pad8(f.tell()) - f.tell()))
        for t, kind, p in sorted(rec, key=lambda r: (r[0], r[1])):
            if kind == lid.LIDAR:
                off.append(f.tell())
            f.write(lid.REC_HEAD.pack(kind, 0, 0, len(p), t) + p + b"\0" * (lid.pad8(len(p)) - len(p)))
        io = f.tell()
        f.write(b"IDX1" + struct.pack("<Q", len(off)) + np.asarray(off, "<u8").tobytes() + struct.pack("<Q", io) + b"LIDE")
    return path


@pytest.fixture
def rates(monkeypatch):
    def f(L, pairs):
        s = np.array([L.frame(i)[0] for i in range(min(len(L.lidar_offsets), pairs + 1))]) + 0.05
        fine = np.array([rate(np.linspace(a, b, 21)).mean(0) for a, b in zip(s[:-1], s[1:])])
        return s[:-1], s[1:], fine + np.random.default_rng(1).normal(0, 0.005, fine.shape)

    monkeypatch.setattr(diagnose, "lidar_rates", f)


def alarms(path, *plant):
    return {n: (s, t) for n, s, t, _ in checkup.check(checkup.Recording(path, plant)) if s != checkup.OK}


def test_clean_and_planted(tmp_path, rates):
    p = write(tmp_path / "a.lid", diagnose.rot_z(90))
    assert alarms(p) == {}
    for plant, test, word in (("acc_g", "accelerometer unit", "this is g"), ("no_gravity", "accelerometer unit", "missing"), ("gyro_deg", "gyro unit", "degrees"),
                              ("clock:60", "clock offset", "ms to a lidar"), ("rotation:10", "rotation between IMU and lidar", "10.0 deg"),
                              ("time_unit", "time per point", "1/1000"), ("no_time", "time per point", "same time"), ("sweep_gap:1", "sweeps missing", "10 missing"),
                              ("imu_gap:0.2", "IMU gaps", ""), ("imu_burst", "IMU jitter", ""), ("clock_back:2", "sweep stamps in order", "1 of")):
        a = alarms(p, plant)
        assert test in a and word in a[test][1], (plant, a)
        if plant == "clock:60":
            assert abs(float(a[test][1].split()[1]) - 60) <= 4


def test_an_inverted_extrinsic_is_named(tmp_path, rates):
    p = write(tmp_path / "a.lid", diagnose.rot_z(90))
    R = checkup.Recording(p)
    R.R_li = R.R_li.T
    r = {n: (s, t) for n, s, t, _ in checkup.check(R)}["rotation between IMU and lidar"]
    assert r[0] == checkup.FAIL and "INVERSE" in r[1]


def test_no_turns_is_not_a_pass(tmp_path, monkeypatch):
    p = write(tmp_path / "a.lid", np.eye(3))
    monkeypatch.setattr(diagnose, "lidar_rates", lambda L, n: (np.arange(9.0), np.arange(9.0) + 0.1, np.zeros((9, 3))))
    a = alarms(p)
    assert a["clock offset"][0] == a["rotation between IMU and lidar"][0] == checkup.UNKNOWN
