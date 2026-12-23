"""lio/tools/diagnose.py on synthetic data with known answers."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import diagnose  # noqa: E402


def _traj(n=600, dt=0.1):
    t = np.arange(n) * dt
    T = np.repeat(np.eye(4)[None], n, 0)
    th = 0.3 * np.sin(0.2 * t)
    for i in range(n):
        c, s = np.cos(th[i]), np.sin(th[i])
        T[i, :3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        T[i, :3, 3] = [0.5 * t[i], 0.2 * np.sin(0.3 * t[i]), 0.0]
    return t, T


def test_decompose_puts_a_height_drift_in_the_vertical():
    t, G = _traj()
    E = G.copy()
    E[:, 2, 3] += np.where(t > 20, 0.1 * (t - 20), 0.0)  # 10 cm/s of height error after 20 s, nothing else
    D, names = diagnose.decompose((t, E), (t, G), 2.0)
    late = D[:, 0] > 25
    assert names[2] == "vertical_m"
    assert np.allclose(D[late, 2], 0.2, atol=0.0101)  # 2 s x 10 cm/s (a window may end one 0.1 s sample later)
    assert D[late, 1].max() < 1e-6 and D[late, 3].max() < 1e-6  # horizontal and heading untouched


def _box(walls_only, n=20000, seed=0):
    rng = np.random.default_rng(seed)
    pts = []
    for ax in range(3):
        if walls_only and ax == 2:
            continue
        for side in (-2.0, 2.0):
            P = rng.uniform(-2, 2, (n // 6, 3))
            P[:, ax] = side + rng.normal(0, 0.003, len(P))
            pts.append(P)
    return np.vstack(pts)


def test_scene_sees_a_shaft_without_vertical_information():
    shaft = diagnose.frame_info(_box(walls_only=True), np.eye(3))
    room = diagnose.frame_info(_box(walls_only=False), np.eye(3))
    assert shaft["vert"] < 0.02 and shaft["ratio"] < 0.02  # four walls: height unobservable
    assert 0.25 < room["vert"] < 0.42 and room["ratio"] > 0.5  # a closed room: every direction


def test_gyro_mean_and_kabsch_recover_a_rotation():
    ti = np.arange(0, 10, 0.01)
    gy = np.c_[np.sin(ti), np.cos(1.3 * ti), 0.5 * np.sin(0.7 * ti + 1)]
    ta = np.arange(0.5, 9, 0.1)
    tb = ta + 0.1
    m = diagnose.gyro_mean(ti, gy, ta, tb)
    exact = np.c_[(np.cos(ta) - np.cos(tb)), (np.sin(1.3 * tb) - np.sin(1.3 * ta)) / 1.3,
                  0.5 * (np.cos(0.7 * ta + 1) - np.cos(0.7 * tb + 1)) / 0.7] / 0.1
    assert np.abs(m - exact).max() < 1e-3
    R = diagnose.rot_z(7.0)
    Rhat = diagnose.kabsch(m, m @ R.T)
    assert np.degrees(np.linalg.norm(diagnose.log_r(R.T @ Rhat))) < 1e-6
