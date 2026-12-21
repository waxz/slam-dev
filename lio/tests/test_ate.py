"""lio/tools/ate.py on synthetic trajectories with known errors."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import ate  # noqa: E402


def circle(n=400, dt=0.1):
    t = np.arange(n) * dt
    T = np.repeat(np.eye(4)[None], n, 0)
    for i, ti in enumerate(t):
        a = 0.2 * ti
        T[i, :3, :3] = ate.quat_R(np.array([0, 0, math.sin(a / 2), math.cos(a / 2)]))
        T[i, :3, 3] = (10 * math.cos(a), 10 * math.sin(a), 0.1 * ti)
    return t, T


def write_tum(path, t, T):
    with open(path, "w") as f:
        for ti, Ti in zip(t, T):
            q = ate.R_quat(Ti[:3, :3])
            f.write(f"{ti:.6f} {Ti[0, 3]} {Ti[1, 3]} {Ti[2, 3]} {q[0]} {q[1]} {q[2]} {q[3]}\n")


def test_rigid_offset_is_aligned_away(tmp_path):
    t, T = circle()
    A = np.eye(4)
    A[:3, :3] = ate.quat_R(np.array([0, 0, math.sin(0.3), math.cos(0.3)]))
    A[:3, 3] = (5, -3, 1)
    write_tum(tmp_path / "gt.tum", t, T)
    write_tum(tmp_path / "est.tum", t + 0.004, A[None] @ T)  # another world frame, stamps 4 ms off
    r = ate.evaluate(ate.load(tmp_path / "est.tum"), ate.load(tmp_path / "gt.tum"))
    assert r["associated"] == len(t) and r["ate"]["rmse_m"] < 1e-6 and r["ate"]["rot_rmse_deg"] < 1e-4
    assert r["rpe"]["1s"]["trans_rmse_m"] < 1e-6


def test_noise_and_body_transform(tmp_path):
    t, T = circle()
    B = np.eye(4)
    B[:3, 3] = (0.3, 0.0, -0.2)  # the GT body seen from the EST body
    rng = np.random.default_rng(0)
    Te = T @ np.linalg.inv(B)
    Te[:, :3, 3] += rng.normal(0, 0.05, (len(t), 3))
    write_tum(tmp_path / "gt.tum", t, T)
    write_tum(tmp_path / "est.tum", t, Te)
    with_B = ate.evaluate(ate.load(tmp_path / "est.tum"), ate.load(tmp_path / "gt.tum"), T_est_gt=B)
    without = ate.evaluate(ate.load(tmp_path / "est.tum"), ate.load(tmp_path / "gt.tum"))
    assert abs(with_B["ate"]["rmse_m"] - 0.05 * math.sqrt(3)) < 0.01
    assert without["ate"]["rmse_m"] > with_B["ate"]["rmse_m"] + 0.05  # the lever arm rotates with the body


def test_newer_college_csv(tmp_path):
    (tmp_path / "gt.csv").write_text("#sec,nsec,x,y,z,qx,qy,qz,qw\n1625132069,158812160,1,2,3,0,0,0,1\n")
    t, T = ate.load(tmp_path / "gt.csv")
    assert abs(t[0] - 1625132069.15881216) < 1e-6 and T[0][1, 3] == 2
