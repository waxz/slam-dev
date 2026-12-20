"""localize.py on a synthetic room: ray-cast scans along a known path, odometry with a drift, a grid and a point map
from the true walls. Each localizer must stay near the truth where odometry alone drifts away."""

import math

import localize as L
import numpy as np
import pytest

# a 10 x 6 m room with a 1 x 1 m box and a short wall (so no direction is unconstrained)
SEGS = np.array(
    [
        [0, 0, 10, 0],
        [10, 0, 10, 6],
        [10, 6, 0, 6],
        [0, 6, 0, 0],
        [6, 2, 7, 2],
        [7, 2, 7, 3],
        [7, 3, 6, 3],
        [6, 3, 6, 2],
        [3, 4, 3, 6],
    ],
    float,
)


def raycast(pose, ang, rmax=20.0):
    x, y, th = pose
    d = np.c_[np.cos(th + ang), np.sin(th + ang)]
    p, q = SEGS[:, :2], SEGS[:, 2:] - SEGS[:, :2]
    r = np.full(len(ang), np.inf)
    for (px, py), (qx, qy) in zip(p, q, strict=True):
        den = d[:, 0] * qy - d[:, 1] * qx
        with np.errstate(divide="ignore", invalid="ignore"):
            t = ((px - x) * qy - (py - y) * qx) / den
            u = ((px - x) * d[:, 1] - (py - y) * d[:, 0]) / den
        ok = (np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
        r = np.where(ok & (t < r), t, r)
    return np.where(r < rmax, r, np.nan)


def wall_points(step=0.01):
    out = []
    for x0, y0, x1, y1 in SEGS:
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step))
        s = np.linspace(0, 1, n)
        out.append(np.c_[x0 + s * (x1 - x0), y0 + s * (y1 - y0)])
    return np.vstack(out)


@pytest.fixture(scope="module")
def world():
    rng = np.random.default_rng(3)
    n = 300
    s = np.linspace(0, 1, n)
    truth = np.c_[2 + 5 * s, 1.5 + 0.8 * np.sin(2 * np.pi * s), np.zeros(n)]
    truth[:, 2] = np.arctan2(np.gradient(truth[:, 1]), np.gradient(truth[:, 0]))
    ang = np.radians(np.linspace(-135, 135, 541))
    scans = np.array([raycast(P, ang) + rng.normal(0, 0.01, len(ang)) for P in truth], np.float32)
    # odometry: true increments with 3 % scale error and a 0.02 rad/m heading drift, relative to the first reading
    od = [np.zeros(3)]
    for i in range(1, n):
        inc = L.between(truth[i - 1], truth[i])
        inc = np.array([1.03 * inc[0], 1.03 * inc[1], inc[2] + 0.02 * math.hypot(inc[0], inc[1])])
        od.append(L.compose(od[-1], inc))
    d = {"t": np.arange(n) * 0.1, "angles": ang, "beam_time": np.zeros(len(ang)), "scans": scans, "odom": np.array(od)}
    res = 0.05
    W = wall_points()
    occ = np.zeros((int(6.5 / res), int(10.5 / res)), bool)
    occ[np.floor((W[:, 1] + 0.2) / res).astype(int), np.floor((W[:, 0] + 0.2) / res).astype(int)] = True
    grid = {"occ": occ, "res": res, "origin": [-0.2, -0.2]}
    return d, truth, grid, W


def err(P, truth):
    return np.hypot(*(P[:, :2] - truth[:, :2]).T)


def test_odometry_alone_drifts(world):
    d, truth, _, _ = world
    P = np.array([L.compose(truth[0], L.between(d["odom"][0], o)) for o in d["odom"]])
    assert err(P, truth).max() > 0.15


def test_amcl_tracks(world):
    d, truth, grid, _ = world
    idx, P, st = L.run_amcl(d, grid, truth[0], 1, 0, {"update_min_d": 0.05, "update_min_a": 0.05})
    e = err(P, truth[idx])
    assert np.median(e) < 0.08 and e.max() < 0.3, (np.median(e), e.max())
    assert st["updates"] > 50


@pytest.mark.parametrize("reg", ["GICP", "PLANE_ICP"])
def test_small_gicp_tracks(world, tmp_path, reg):
    pytest.importorskip("small_gicp")
    d, truth, _, W = world
    f = tmp_path / "map.f32"
    W.astype("<f4").tofile(f)
    idx, P, st = L.run_small_gicp(d, f, truth[0], reg, 1, 1, 25.0, 0.5, 0.3)
    e = err(P, truth[idx])
    assert st["lost"] == 0 and np.median(e) < 0.01 and e.max() < 0.03, (np.median(e), e.max())


def test_grid_and_pcd_round_trip(tmp_path):
    occ = np.zeros((4, 5), bool)
    occ[0, 1] = occ[3, 4] = True  # row 0 = bottom
    img = np.where(np.flipud(occ), 0, 254).astype(np.uint8)
    (tmp_path / "map.pgm").write_bytes(b"P5\n# c\n5 4\n255\n" + img.tobytes())
    (tmp_path / "map.yaml").write_text(
        "image: map.pgm\nmode: trinary\nresolution: 0.1\norigin: [1.0, 2.0, 0.0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.25\n"
    )
    g = L.read_grid(tmp_path / "map.yaml")
    assert np.array_equal(g["occ"], occ) and g["res"] == 0.1 and g["origin"] == [1.0, 2.0]
    X = np.array([[1.5, -2.0], [0.25, 3.0]])
    pts = np.c_[X, np.zeros(2)].astype("<f4")
    head = (
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        "POINTS 2\nDATA binary\n"
    )
    (tmp_path / "m.pcd").write_bytes(head.encode() + pts.tobytes())
    assert np.allclose(L.read_pcd(tmp_path / "m.pcd"), X)
