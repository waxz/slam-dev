import numpy as np
import pytest
from evaluate import ate, rpe, umeyama
from sim_generate import raycast, segments


def _traj(n=200):
    t = np.arange(n) * 0.1
    x = np.c_[10 * np.cos(t / 3), 10 * np.sin(t / 3), np.zeros(n)]
    yaw = t / 3 + np.pi / 2
    return np.c_[t, x, np.zeros(n), np.zeros(n), np.sin(yaw / 2), np.cos(yaw / 2)]


def test_ate_zero_after_rigid_transform():
    ref = _traj()
    est = ref.copy()
    a = 0.7
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    est[:, 1:3] = est[:, 1:3] @ R.T + [3, -2]
    assert ate(est, ref, "se3")["ate_rmse"] < 1e-9
    assert ate(est, ref, "none")["ate_rmse"] > 1


def test_ate_known_offset_and_rpe_zero():
    ref = _traj()
    est = ref.copy()
    est[:, 1] += 0.5
    assert ate(est, ref, "none")["ate_rmse"] == pytest.approx(0.5)
    assert rpe(est, ref)["rpe_rmse"] < 1e-9  # constant offset is invisible to RPE


def test_umeyama_recovers_scale():
    p = np.random.default_rng(0).normal(size=(50, 3))
    R, _, s = umeyama(p, 2.0 * p + 1.0, with_scale=True)
    assert s == pytest.approx(2.0)
    assert np.allclose(R, np.eye(3), atol=1e-9)


def test_raycast_hits_wall():
    r = raycast(
        np.array([2.0, 2.0, 0.0]),
        segments(),
        np.array([0.0, np.pi]),
        np.random.default_rng(0),
        sigma=0,
    )
    assert r[1] == pytest.approx(2.0)  # wall at x=0
