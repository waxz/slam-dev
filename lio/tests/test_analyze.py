"""lio/tools/analyze.py: the reasoning stages on synthetic estimates with known answers."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import analyze  # noqa: E402


def test_config_diff_collapses_a_module_swap_and_ignores_derived_values():
    a = {"odometry_estimation.so_name": "cpu.so", "odometry_estimation.ivox_resolution": 1.0,
         "preprocess.distance_near_thresh": 0.5, "_range_min": 0.5}
    b = {"odometry_estimation.so_name": "gpu.so", "odometry_estimation.voxel_resolution": 0.25,
         "preprocess.distance_near_thresh": 1.0, "_range_min": 1.0}
    d = analyze.config_diff(a, b)
    assert set(d) == {"odometry_estimation.so_name", "preprocess.distance_near_thresh"}


def test_status():
    assert analyze.status_of(100.0, 0.05, 57) == "diverged"
    assert analyze.status_of(2.0, 0.05, 57) == "failed"
    assert analyze.status_of(0.09, 0.05, 57) == "degraded"
    assert analyze.status_of(0.06, 0.05, 57) == "ok"


def _est(name, ate, cfg, status, checks=(), family="FAST-LIO2", kind="fastlio", cands=None):
    e = {"name": name, "ate_mean": ate, "ate_runs": [ate], "cfg": cfg, "status": status, "family": family,
         "kind": kind, "checks": list(checks)}
    if cands is not None:
        e["loc"] = {"dominant": "vertical_m", "components": {"vertical_m": {"candidates": cands}}}
    return e


def test_each_failure_against_its_nearest_better_run_and_flag_tests():
    flag = {"check": "range cut-off", "flag": True, "keys": ["preprocess.blind"], "measured": "removes 97 %"}
    good = _est("blind 1", 0.4, {"preprocess.blind": 1, "mapping.extrinsic_T": [0, 0, 0]}, "failed")
    bad = _est("blind 4", 3000.0, {"preprocess.blind": 4, "mapping.extrinsic_T": [0, 0, 0]}, "diverged", [flag])
    ext = _est("other extrinsic", 4000.0, {"preprocess.blind": 1, "mapping.extrinsic_T": [0.02, 0, 0]}, "diverged")
    x = analyze.explain_each([good, bad, ext])
    assert x["blind 4"]["nearest_better"]["name"] == "blind 1"
    assert set(x["blind 4"]["nearest_better"]["changes"]) == {"preprocess.blind"}
    assert x["blind 4"]["flag_tests"][0]["verdict"] == "the flagged setting is decisive"
    assert set(x["other extrinsic"]["nearest_better"]["changes"]) == {"mapping.extrinsic_T"}
    # a flag that is not the cause: the run without it fails as badly
    clock = {"check": "IMU clock", "flag": True, "keys": ["args.imu_offset"], "measured": "-48 ms"}
    g1 = _est("stock", 2.19, {"args.imu_offset": 0.0}, "failed", family="GLIM", kind="glim_odom")
    g2 = _est("shifted", 2.01, {"args.imu_offset": -0.056}, "failed", [clock], family="GLIM", kind="glim_odom")
    y = analyze.explain_each([g1, g2])
    assert y["shifted"]["flag_tests"][0]["verdict"] == "not what makes it fail"


def test_causes_confirmed_refuted_and_merged():
    cand = lambda d, v, eff: {"descriptor": d, "failing": v, "elsewhere": 0.3, "controls": 0.33, "effect": eff, "corr": -0.4}
    c1 = [cand("vertical_info_share", 0.07, -1.5), cand("weak_strong_ratio", 0.1, -1.4)]
    stock = _est("stock", 2.2, {"odometry_estimation.voxel_resolution": 0.25}, "failed", family="GLIM", kind="glim_odom", cands=c1)
    fine = _est("fine", 0.05, {"odometry_estimation.voxel_resolution": 0.1}, "ok", family="GLIM", kind="glim_odom")
    pairs = analyze.differential([stock, fine])
    cs, shared = analyze.conclude_by_system([stock, fine], pairs)
    top = cs["GLIM"][0]
    assert top["descriptor"] == "vertical_info_share" and top["confidence"] == "confirmed"
    assert any("weak_strong_ratio" in m for m in top["also_measured_as"])  # one cause, measured two ways
    # acting on the knob without any change in the outcome is evidence against
    same = _est("same", 2.1, {"odometry_estimation.voxel_resolution": 0.1}, "failed", family="GLIM", kind="glim_odom", cands=c1)
    cs2, _ = analyze.conclude_by_system([stock, same], analyze.differential([stock, same]))
    assert cs2["GLIM"][0]["refutations"] and cs2["GLIM"][0]["confidence"] != "confirmed"


def test_error_gap_is_measured_against_the_noise():
    mk = lambda n, runs, ref=None: {"name": n, "ate_runs": runs, "ate_mean": sum(runs) / len(runs), "reference_ate_m": ref}
    a = mk("a", [0.0689, 0.0690], 0.068)
    b = mk("b", [0.0700, 0.0710])        # 1.5 % worse, inside the 3 % floor: noise
    c = mk("c", [0.060, 0.090])           # wide spread covers the best: noise
    d = mk("d", [1.7, 2.5], 0.106)       # a real gap, and the published value is not reproduced
    best = analyze.error_gap([a, b, c, d])
    assert best is a and not a["gap"]["significant"]
    assert not b["gap"]["significant"]
    assert d["gap"]["significant"] and d["gap"]["vs_reference"] > 10 and not d["gap"]["reproduces_reference"]
    assert a["gap"]["reproduces_reference"]


def test_a_confound_that_stays_diverged_is_not_a_confirmation():
    knob = {"preprocess.blind": 4, "mapping.extrinsic_T": [0, 0, 0]}
    stock = _est("stock", 3470.0, knob, "diverged")
    shifted = _est("blind 1 + shifted", 285.0, {"preprocess.blind": 1, "mapping.extrinsic_T": [0.02, 0, 0]}, "diverged")
    stock["loc"] = {"dominant": "vertical_m", "components": {"vertical_m": {"candidates": [
        {"descriptor": "frontend_effective", "failing": 46.0, "elsewhere": 900.0, "controls": 800.0, "effect": -1.8, "corr": -0.4}]}}}
    cs, _ = analyze.conclude_by_system([stock, shifted], analyze.differential([stock, shifted]))
    top = cs["FAST-LIO2"][0]
    assert not top["confirmations"] and top["confidence"] != "confirmed"


def test_fine_adjustment_is_not_evidence_against_and_confirmations_point_worse_to_better():
    cand = [{"descriptor": "turn_rate_deg_s", "failing": 60.0, "elsewhere": 19.0, "controls": 4.6, "effect": 1.5, "corr": 0.3}]
    fam = dict(family="lidar3d_slam", kind="l3d")
    bad = _est("none", 1.2, {"odometry": "imu"}, "failed", cands=cand, **fam)
    q15 = _est("q1.5", 0.069, {"odometry": "imu", "rescue_q": 1.5}, "ok", **fam)
    q20 = _est("q2.0", 0.067, {"odometry": "imu", "rescue_q": 2.0}, "ok", **fam)
    turn = _est("q1.5 + turn", 0.18, {"odometry": "imu", "rescue_q": 1.5, "turn_tau": 0.03}, "failed", cands=cand, **fam)
    ests = [bad, q15, q20, turn]
    cs, _ = analyze.conclude_by_system(ests, analyze.differential(ests))
    top = cs["lidar3d_slam"][0]
    assert not top["refutations"]  # 1.5 -> 2.0 is a fine adjustment
    assert any(c.startswith("lidar3d_slam: none fixed by changing rescue_q None → 1.5") for c in top["confirmations"])  # worse run's value first
    # the failure of the turn-gate run is explained by removing the gate: oriented worse -> better
    assert any("q1.5 + turn fixed by changing turn_tau 0.03 → None" in c for c in top["confirmations"])
    assert analyze.big_change(None, 1.5) and analyze.big_change(0.25, 0.1) and not analyze.big_change(1.5, 2.0)
