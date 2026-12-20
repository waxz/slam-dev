"""The C++ odometry module (cpp_frontend/odometry.hpp) through odom_tool: on a synthetic recording (wheels that
over-report turns by 2 %, a gyro with a flipped sign and a bias) it must find and correct the sign, measure the bias,
beat the wheels' heading, agree with the Python prototype, and give each increment a symmetric, positive definite
covariance that couples translation and heading."""

import json
import subprocess
from pathlib import Path

import numpy as np
import odometry as O
import pytest
from test_odometry import drive

TOOL = Path(__file__).resolve().parents[1] / "cpp_frontend" / "build" / "odom_tool"


def write_scan_file(path, t, wheel, tg, gz):
    """A scan file with one beam per scan, the wheel odometry as the ODS1 stream and the gyro as IMU1."""
    n = len(t)
    with open(path, "wb") as f:
        np.array([n, 1], "<i4").tofile(f)
        np.array([0.05], "<f8").tofile(f)
        t.astype("<f8").tofile(f)
        np.zeros(1).tofile(f)
        np.zeros(1).tofile(f)
        np.full(n, 5.0, "<f4").tofile(f)
        wheel.astype("<f8").tofile(f)
        f.write(b"ODS1")
        np.array([n, 0], "<i4").tofile(f)
        t.astype("<f8").tofile(f)
        wheel.astype("<f8").tofile(f)
        f.write(b"IMU1")
        np.array([len(tg), 0], "<i4").tofile(f)
        tg.astype("<f8").tofile(f)
        gz.astype("<f8").tofile(f)


def read_out(path):
    raw = path.read_bytes()
    n = int(np.frombuffer(raw, "<i4", 1)[0])
    a = np.frombuffer(raw, np.dtype([("v", "<f8", 13), ("f", "<u4")]), n, 4)
    return a["v"][:, 0], a["v"][:, 1:4].copy(), a["v"][:, 4:13].reshape(-1, 3, 3), a["f"]


@pytest.fixture(scope="module")
def run(tmp_path_factory):
    if not TOOL.exists():
        pytest.skip("odom_tool not built")
    d = tmp_path_factory.mktemp("odo")
    t, truth, wheel, tg, gz = drive()
    write_scan_file(d / "s.bin", t, wheel, tg, -gz)
    r = subprocess.run([str(TOOL), str(d / "s.bin"), "--out", str(d / "o.bin")], capture_output=True, text=True,
                       check=True)
    return json.loads(r.stdout), read_out(d / "o.bin"), (t, truth, wheel, tg, gz)


def test_sign_bias_and_fusion(run):
    rep, (tt, P, C, fl), (t, truth, wheel, tg, gz) = run
    assert rep["gyro_used"] and rep["gyro_sign_corrected"] and rep["gyro_gain_vs_wheels"] < -0.9
    assert abs(rep["gyro_bias_rad_s"] - 0.003) < 0.001
    th = np.unwrap(P[:, 2])
    assert abs(th[-1] - truth[-1, 2]) < 0.05 < abs(wheel[-1, 2] - truth[-1, 2])


def test_matches_python(run):
    rep, (tt, P, C, fl), (t, truth, wheel, tg, gz) = run
    py = O.Odometry(t, wheel, tg, -gz).at(t)
    # odom_tool chains from zero at the first scan; the prototype gives the odometry frame: both from the first pose
    c, s_ = np.cos(py[0, 2]), np.sin(py[0, 2])
    dx, dy = py[:, 0] - py[0, 0], py[:, 1] - py[0, 1]
    rel = np.c_[c * dx + s_ * dy, -s_ * dx + c * dy, py[:, 2] - py[0, 2]]
    # the bias estimates differ (C++: trimmed mean over still runs, Python: median): a few mrad over 100 m of path
    assert np.max(np.abs(np.unwrap(P[:, 2]) - rel[:, 2])) < 0.02
    assert np.max(np.hypot(P[:, 0] - rel[:, 0], P[:, 1] - rel[:, 1])) < 0.15
    assert abs(np.unwrap(P[:, 2])[-1] - truth[-1, 2]) < 0.01 and abs(rel[-1, 2] - truth[-1, 2]) < 0.01


def test_covariance_full_and_valid(run):
    _, (tt, P, C, fl), _ = run
    C = C[1:]
    assert np.allclose(C, np.transpose(C, (0, 2, 1)), atol=1e-15)
    assert np.all(np.linalg.eigvalsh(C) > 0)
    assert np.median(np.abs(C[:, 0, 2]) + np.abs(C[:, 1, 2])) > 0  # translation and heading are coupled
