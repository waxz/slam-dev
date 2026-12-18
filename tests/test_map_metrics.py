import numpy as np
import pytest
from map_metrics import evaluate_map, first_pose_align, wall_metrics
from sim_generate import simulate, write_tum


@pytest.fixture(scope="module")
def sims(tmp_path_factory):
    out = {}
    for name, skew in (("flat", False), ("skew", True)):
        d = tmp_path_factory.mktemp(name)
        ts, gt, od, imu, scans, ang, od2 = simulate(
            40.0, 0.1, [""], seed=3, world="rooms", skew=skew
        )
        write_tum(d / "gt.tum", ts, gt)
        from sim_generate import rooms_segs

        np.savez(
            d / "data.npz",
            t=ts,
            gt=gt,
            scans=scans,
            angles=ang,
            skew=skew,
            scan_period=0.1,
            segs=rooms_segs("rooms"),
        )
        out[name] = d
    return out


def test_noise_floor_without_skew(sims):
    m = evaluate_map(sims["flat"], deskew=False, stride=2)
    assert m["thickness_med"] < 0.08
    assert m["ghost_frac"] < 0.005


def test_skew_thickens_walls_and_deskew_restores(sims):
    raw = evaluate_map(sims["skew"], deskew=False, stride=2)
    fix = evaluate_map(sims["skew"], deskew=True, stride=2)
    assert raw["thickness_med"] > 2 * fix["thickness_med"]
    assert raw["ghost_frac"] > fix["ghost_frac"] + 0.01
    assert fix["thickness_med"] < 0.08


def test_wall_metrics_detects_double_wall():
    segs = np.array([[0.0, 0, 10, 0]])
    x = np.linspace(1, 9, 400)
    rng = np.random.default_rng(0)
    one = np.c_[x, rng.normal(0, 0.01, 400)]
    two = np.vstack([one, np.c_[x, 0.2 + rng.normal(0, 0.01, 400)]])
    assert wall_metrics(two, segs)["double_frac"] > 0.2
    assert wall_metrics(one, segs)["thickness_med"] < 0.05


def test_first_pose_align_moves_start():
    est = np.zeros((3, 8))
    est[:, 0] = [0, 1, 2]
    est[:, 7] = 1
    ref = est.copy()
    ref[:, 1] += 4
    ref[:, 2] += 2
    out = first_pose_align(est, ref)
    assert np.allclose(out[0, 1:3], [4, 2])


def test_first_pose_align_pins_late_start_to_reference_at_that_time():
    ref = np.zeros((11, 8))
    ref[:, 0] = np.arange(11)
    ref[:, 1] = np.arange(11)  # moves +1 m/s along x
    ref[:, 7] = 1
    est = np.zeros((4, 8))
    est[:, 0] = [5, 6, 7, 8]  # estimate starts at t=5
    est[:, 7] = 1
    est[:, 1] = [0, 1, 2, 3]
    out = first_pose_align(est, ref)
    assert np.allclose(out[:, 1], [5, 6, 7, 8])
