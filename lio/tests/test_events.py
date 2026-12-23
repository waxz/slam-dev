"""lio/tools/events.py: the detectors on synthetic data with known events."""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import events  # noqa: E402


def test_merge_joins_close_detections():
    ev = events.merge([1.0, 1.2, 1.5, 5.0], [1, 3, 2, 4], "jolt", "imu", 0.5, "m/s²", lambda v: f"{v}")
    assert [(e["t"], e["t_end"], e["value"], e["count"]) for e in ev] == [(1.0, 1.5, 3.0, 3), (5.0, 5.0, 4.0, 1)]
    assert ev[0]["t_peak"] == 1.2 and ev[0]["severity"] == "warn"


def _imu(n=3000, seed=0):
    rng = np.random.default_rng(seed)
    t = np.arange(n) * 0.01
    g = rng.normal(0, 0.02, (n, 3))
    a = np.c_[rng.normal(0, 0.05, (n, 2)), 9.81 + rng.normal(0, 0.05, n)]
    return np.c_[t, g, a]


def test_imu_jolt_and_gap_found_and_a_calm_imu_is_quiet():
    I = _imu()
    assert events.detect_imu(I) == []  # calm: nothing
    I[1000, 6] += 12.0  # an impact at 10 s
    I = np.delete(I, range(2000, 2008), axis=0)  # 80 ms without IMU at 20 s
    ev = events.detect_imu(I)
    kinds = {e["kind"]: e for e in ev}
    assert abs(kinds["jolt"]["t"] - 10.0) < 0.02 and kinds["jolt"]["value"] > 11
    assert abs(kinds["imu_gap"]["t"] - 20.08) < 0.02 and abs(kinds["imu_gap"]["value"] - 0.09) < 0.005


def test_estimate_pose_jump_and_flags(tmp_path):
    t = 100 + np.arange(200) * 0.1
    P = np.c_[0.5 * (t - t[0]), np.zeros(len(t)), np.zeros(len(t))]
    P[120:, 1] += 0.5  # a 0.5 m sideways jump at 12 s
    (tmp_path / "traj.tum").write_text("".join(f"{a:.3f} {p[0]:.4f} {p[1]:.4f} {p[2]:.4f} 0 0 0 1\n" for a, p in zip(t, P)))
    D = [{"stamp": float(a), "flag_names": ["degenerate"] if 50 <= k < 55 else [], "sigma_p": [0.01, 0.01, 0.01]}
         for k, a in enumerate(t)]
    (tmp_path / "diag.jsonl").write_text("".join(json.dumps(d) + "\n" for d in D))
    ev = events.detect_estimate(tmp_path, _imu(4000))
    jump = [e for e in ev if e["kind"] == "pose_jump"]
    assert len(jump) == 1 and abs(jump[0]["t"] - t[120]) < 1e-6 and abs(jump[0]["value"] - 0.5) < 0.01
    deg = [e for e in ev if e["kind"] == "flag_degenerate"]
    assert len(deg) == 1 and abs(deg[0]["t"] - t[50]) < 1e-6 and deg[0]["count"] == 5
