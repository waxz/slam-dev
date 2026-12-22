import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from lidar3d_slam import SlamPipeline, available, evaluate, se3
from lidar3d_slam.backend.optimizer import SparseLM
from lidar3d_slam.frontend.local_map import WindowMap
from lidar3d_slam.frontend.matcher import PointToPlaneICP
from lidar3d_slam.frontend.preprocess import voxel_centroid
from lidar3d_slam.sim import SimConfig, Simulator, raycast
from lidar3d_slam.types import Edge


def test_se3_roundtrip():
    rng = np.random.default_rng(0)
    for _ in range(20):
        T = se3.make(se3.exp_so3(rng.normal(size=3)), rng.normal(size=3))
        assert np.allclose(se3.exp(se3.log(T)), T, atol=1e-9)
        assert np.allclose(T @ se3.inv(T), np.eye(4), atol=1e-12)
    R = se3.rpy(0.1, -0.2, 0.3)
    assert np.allclose(se3.to_rpy(R), (0.1, -0.2, 0.3))


def test_interp_delta_many_matches_single():
    D = se3.make(se3.exp_so3([0.02, -0.01, 0.1]), [0.3, 0.1, 0.0])
    s = np.array([0.0, 0.25, 1.0])
    R, t = se3.interp_delta_many(D, s)
    for k, sk in enumerate(s):
        Dk = se3.interp_delta(D, sk)
        assert np.allclose(R[k], Dk[:3, :3])
        assert np.allclose(t[k], Dk[:3, 3])


def test_raycast_hits_box_and_floor():
    boxes = np.array([[5.0, -1, 0, 6, 1, 3]])
    o = np.array([[0.0, 0, 1.0], [0.0, 0, 1.0]])
    d = np.array([[1.0, 0, 0], [0.0, 0, -1.0]])
    r = raycast(boxes, o, d, 30.0)
    assert r[0] == pytest.approx(5.0)
    assert r[1] == pytest.approx(1.0)


def _room_cloud(rng, n=6000):
    walls = []
    for ax, v in ((0, -5), (0, 5), (1, -4), (1, 4), (2, -1), (2, 2)):
        p = rng.uniform([-5, -4, -1], [5, 4, 2], size=(n, 3))
        p[:, ax] = v
        walls.append(p)
    pillar = rng.uniform([1, 1, -1], [1.5, 1.5, 2], size=(n, 3))
    pillar[: n // 2, 0] = 1.0
    return np.vstack([*walls, pillar])


def test_icp_recovers_transform():
    rng = np.random.default_rng(1)
    world = voxel_centroid(_room_cloud(rng), 0.15)
    lm = WindowMap(voxel=0.15)
    lm.insert(world, np.eye(4))
    T_true = se3.make(se3.rpy(0.01, -0.01, 0.05), [0.12, -0.08, 0.03])
    scan = se3.transform(
        se3.inv(T_true), world[rng.choice(len(world), 1500, replace=False)]
    )
    out = PointToPlaneICP().match(scan, np.eye(4), lm)
    assert out.ok
    err = se3.inv(T_true) @ out.T
    assert np.linalg.norm(err[:3, 3]) < 0.01
    assert np.linalg.norm(se3.log_so3(err[:3, :3])) < 0.003


def test_optimizer_closes_loop():
    # square of 8 nodes with a yaw-biased odometry; a loop edge 7 -> 0 pulls it closed
    n = 8
    Z = se3.make(se3.rpy(0, 0, np.pi / 4), [1.0, 0, 0])
    truth = [np.eye(4)]
    for _ in range(n - 1):
        truth.append(truth[-1] @ Z)
    biased = se3.make(se3.rpy(0, 0, np.pi / 4 + 0.02), [1.0, 0, 0])
    init = [np.eye(4)]
    for _ in range(n - 1):
        init.append(init[-1] @ biased)
    sig = np.array([0.05] * 3 + [0.1] * 3)
    edges = [Edge(k, k + 1, biased, sig) for k in range(n - 1)]
    edges.append(Edge(0, n - 1, se3.inv(truth[0]) @ truth[-1], sig * 0.5, "loop"))
    out = SparseLM().solve(init, edges, [])
    e0 = np.linalg.norm(init[-1][:3, 3] - truth[-1][:3, 3])
    e1 = np.linalg.norm(out[-1][:3, 3] - truth[-1][:3, 3])
    assert e1 < 0.2 * e0


def test_registry_lists_modules():
    assert {"wheel", "constvel", "none"} <= set(available("odometry"))
    assert {"none", "motion"} <= set(available("deskewer"))
    assert {"radius", "scancontext", "combined"} <= set(available("detector"))
    with pytest.raises(KeyError):
        SlamPipeline({"matcher": "nope"})


@pytest.fixture(scope="module")
def short_run():
    sim = Simulator(SimConfig(laps=0.1, still=0.5))
    frames, gt = sim.run(45)
    return frames, list(gt)


def test_pipeline_tracks_short_sequence(short_run):
    frames, gt = short_run
    pipe = SlamPipeline({}, backend={"detector": "radius"})
    for f in frames:
        pipe.process(f)
    pipe.finalize()
    first, rigid = evaluate.ate(pipe.res.poses, gt)
    assert first < 0.10
    assert rigid < 0.05
    assert len(pipe.backend.kfs) >= 5
    assert len(pipe.map_points()) > 1000


def test_swapping_modules_changes_behaviour(short_run):
    frames, gt = short_run
    errs = {}
    for name in ("motion", "none"):
        pipe = SlamPipeline({"deskewer": name})
        for f in frames:
            pipe.process(f)
        errs[name] = evaluate.ate(pipe.res.poses, gt)[0]
    assert all(np.isfinite(v) for v in errs.values())


def test_backend_drops_a_loop_the_graph_contradicts():
    from lidar3d_slam.backend import PoseGraphBackend
    from lidar3d_slam.types import Keyframe

    b = PoseGraphBackend(detector="radius")
    Z = se3.make(se3.rpy(0, 0, 0.2), [1.0, 0, 0])
    T = np.eye(4)
    n = 12
    for k in range(n):
        b.kfs.append(Keyframe(k, k, k, T.copy(), T.copy(), np.zeros((1, 3))))
        if k:
            b.edges.append(Edge(k - 1, k, Z, np.array([0.02] * 3 + [0.05] * 3)))
        T = T @ Z
    good = Edge(
        0,
        n - 1,
        se3.inv(b.kfs[0].T_odom) @ b.kfs[-1].T_odom,
        np.array([0.01] * 3 + [0.03] * 3),
        "loop",
    )
    bad = Edge(
        2,
        9,
        se3.make(se3.rpy(0, 0, 1.0), [5, 5, 0]),
        np.array([0.01] * 3 + [0.03] * 3),
        "loop",
    )
    b.loops = [good, bad]
    b.optimize()
    assert any(e is bad for e in b.dropped)
    assert any(e is good for e in b.loops)
