"""The shared odometry module: gyro fusion, the gyro's sign checked against the wheels, bias, and the flags."""

import math

import numpy as np
import odometry as O


def drive(n=2000, dt=0.05, rng=None):
    """A robot driving arcs: true poses at 20 Hz; wheel odometry with a 2 % heading scale error; a 100 Hz gyro."""
    rng = rng or np.random.default_rng(0)
    t = np.arange(n) * dt
    w = 0.4 * np.sin(t / 7.0)
    v = np.where((t > 20) & (t < 25), 0.0, 0.5)  # a stop of 5 s (the gyro bias is measured there)
    w = np.where(v == 0, 0.0, w)
    th = np.cumsum(w * dt)
    x, y = np.cumsum(v * np.cos(th) * dt), np.cumsum(v * np.sin(th) * dt)
    truth = np.c_[x, y, th]
    wheel = truth.copy()
    wheel[:, 2] = 1.02 * th  # the wheels over-report turns
    tg = np.arange(0, t[-1], 0.01)
    gz = np.interp(tg, t, w) + 0.003 + rng.normal(0, 0.002, len(tg))  # bias 0.003 rad/s
    return t, truth, wheel, tg, gz


def test_fusion_beats_wheels_and_finds_bias():
    t, truth, wheel, tg, gz = drive()
    od = O.Odometry(t, wheel, tg, gz)
    r = od.report()
    assert abs(r["gyro_bias_rad_s"] - 0.003) < 0.001
    assert abs(r["gyro_gain_vs_wheels"] - 1.02) < 0.03
    fused = od.at(t)
    assert abs(fused[-1, 2] - truth[-1, 2]) < 0.5 * abs(wheel[-1, 2] - truth[-1, 2])


def test_gyro_sign_error_detected_and_corrected():
    t, truth, wheel, tg, gz = drive()
    od = O.Odometry(t, wheel, tg, -gz)  # a mounting rotation with the wrong sign (Stata's tf)
    r = od.report()
    assert r["gyro_gain_vs_wheels"] < -0.9 and r.get("gyro_sign_corrected")
    assert abs(od.at(t)[-1, 2] - truth[-1, 2]) < 0.05


def test_flags_gap_frozen_catchup():
    t = np.arange(0, 20, 0.1)
    P = np.c_[0.5 * t, np.zeros_like(t), np.zeros_like(t)]
    P[100:105] = P[99]  # frozen for 5 messages, then released at once
    t = np.delete(t, range(150, 170))  # a 2 s gap
    P = np.delete(P, range(150, 170), axis=0)
    od = O.Odometry(t, P)
    r = od.report()
    assert r["intervals_gap"] == 1 and r["intervals_catchup"] >= 1 and r["intervals_frozen"] == 5  # the whole freeze
    inc, cov, fl = od.increments(np.array([9.0, 10.6, 14.0, 17.5]))
    assert fl[1] & O.FLAGS["catchup"] and fl[3] & O.FLAGS["gap"]
    assert cov[1][0, 0] > 10 * (0.05 * inc[1][0] + 0.001) ** 2  # a flagged increment is wide, not dropped
    assert math.isclose(inc[2][0], 0.5 * (14.0 - 10.6), rel_tol=0.05)
