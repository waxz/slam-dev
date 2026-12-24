"""gap.py on made-up systems whose differences are known."""
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import ate  # noqa: E402
import diagnose  # noqa: E402
import gap  # noqa: E402

T = np.arange(0, 120, 0.1)


def truth(t):
    """A handheld walk: 8 x 5 m ellipses, bobbing and shaking"""
    a = 0.25 * t
    p = np.c_[8 * np.cos(a), 5 * np.sin(a), 0.3 * np.sin(0.4 * t) + 0.03 * np.sin(11 * t)]
    R = Rot.from_euler("ZYX", np.c_[a + 0.3 * np.sin(1.7 * t), 0.15 * np.sin(5 * t), 0.1 * np.sin(6 * t)])
    M = np.tile(np.eye(4), (len(t), 1, 1))
    M[:, :3, :3], M[:, :3, 3] = R.as_matrix(), p
    return M


def imu():
    t = np.arange(-0.5, 121, 0.01)
    A, B = truth(t - 0.005)[:, :3, :3], truth(t + 0.005)[:, :3, :3]
    return t, Rot.from_matrix(np.swapaxes(A, 1, 2) @ B).as_rotvec() / 0.01, np.tile([0, 0, 9.81], (len(t), 1))


def system(seed, vertical_event=None, noise=0.001, shared=True, offset=0.0):
    """Truth plus an error every system has, plus its own noise, plus a vertical bump of `vertical_event` metres around 60 s (it comes back, as in a
    system that matches against its map)"""
    r, t = np.random.default_rng(seed), T + offset
    M = truth(t)
    if shared:
        M[:, 2, 3] += 0.05 * np.sin(0.13 * t)
    M[:, :3, 3] += np.cumsum(r.normal(0, noise / 10, (len(t), 3)), 0)
    if vertical_event:
        M[:, 2, 3] += vertical_event * np.exp(-0.5 * ((t - 60) / 5) ** 2)
    M[0:, :3, :3] = M[:, :3, :3] @ Rot.from_rotvec(r.normal(0, 1e-4, (len(t), 3))).as_matrix()
    return t, M


def write(p, t, M):
    np.savetxt(p, np.c_[t, M[:, :3, 3], Rot.from_matrix(M[:, :3, :3]).as_quat()], fmt="%.9f")


@pytest.fixture
def case(tmp_path):
    def make(a_event=None, a_offset=0.0, gt_tilt=None):
        G = truth(T)
        if gt_tilt is not None:  # the truth's body frame is mounted at an angle, and its orientation is noisy
            G[:, :3, :3] = G[:, :3, :3] @ Rot.from_euler("y", gt_tilt, degrees=True).as_matrix() @ Rot.from_rotvec(np.random.default_rng(9).normal(0, 0.004, (len(T), 3))).as_matrix()
        write(tmp_path / "gt.csv", T, G)
        t, w, a = imu()
        np.savez(tmp_path / "imu.npz", t=t, gyro=w, acc=a)
        for k in range(3):
            write(tmp_path / f"a{k}.tum", *system(10 + k, a_event, offset=a_offset))
            write(tmp_path / f"b{k}.tum", *system(20 + k))
            write(tmp_path / f"c{k}.tum", *system(30 + k))
        return {"name": "synthetic", "gt": "gt.csv", "imu": "imu.npz", "systems": [{"name": n, "files": [f"{f}*.tum"]} for n, f in (("ours x", "a"), ("base y", "b"), ("third z", "c"))]}, tmp_path
    return make


def test_finds_a_known_episode(case):
    r, _ = gap.run(*case(a_event=0.08), "ours x", "base y")
    assert r["gap"]["verdict"] == "real"
    e = [x for x in r["episodes"] if x["is_cause"]]
    assert len(e) == 1 and e[0]["component"] == "vertical" and abs(e[0]["peak_m"] - 0.08) < 0.01
    assert 45 < e[0]["from_s"] and e[0]["to_s"] < 75 and e[0]["share_of_gap"] > 0.7
    assert r["worth"]["causes_repaired_saves_m"] > 0.8 * r["worth"]["mean_run_gap_m"]
    assert abs(e[0]["also_in"]["third z"]) < 0.2


def test_no_gap_no_story(case):
    r, _ = gap.run(*case(), "ours x", "base y")
    assert r["gap"]["verdict"] != "real" and not any(e["is_cause"] for e in r["episodes"])


def test_shared_error_is_not_blamed_on_a_system(case):
    r, _ = gap.run(*case(), "ours x", "base y")
    s = r["systems"]["ours x"]
    assert s["shared_m"] > 0.03 and s["own_m"] < 0.01 and s["correlation"] > 0.95


def test_a_tilted_truth_does_not_make_drift(case):
    """What the old measure got wrong: exact positions, and a truth whose body is tilted by 0.8 deg"""
    c, d = case(gt_tilt=0.8)
    r, _ = gap.run(c, d, "ours x", "base y")
    assert abs(r["reference"]["tilt_deg"] - 0.8) < 0.1
    clean, _ = gap.run(*case(), "ours x", "base y")
    assert abs(r["systems"]["ours x"]["drift_vertical_m"] - clean["systems"]["ours x"]["drift_vertical_m"]) < 0.002
    c, d = case(gt_tilt=0.8)
    P = truth(T)
    old, _ = diagnose.decompose((T, P), ate.load(d / "gt.csv"), 5.0, smooth=0)
    new, _ = diagnose.decompose((T, P), ate.load(d / "gt.csv"), 5.0)
    assert np.median(old[:, 2]) > 0.03 and np.median(new[:, 2]) < 0.005


def test_poses_between_the_stamps(case):
    """The same trajectory delivered half a sweep later must score the same"""
    c, d = case(a_offset=0.05)
    r, _ = gap.run(c, d, "ours x", "base y")
    assert r["systems"]["ours x"]["drift_horizontal_m"] < r["systems"]["base y"]["drift_horizontal_m"] + 0.003
    c.pop("imu")
    q, _ = gap.run(c, d, "ours x", "base y")
    assert q["systems"]["ours x"]["drift_horizontal_m"] > 1.5 * r["systems"]["ours x"]["drift_horizontal_m"]


def test_mechanism_tells_tilt_from_matching():
    """The same vertical bump, once made by walking with a wrong tilt, once by the matching"""
    r, t = np.random.default_rng(1), np.arange(0, 120, 0.1)
    G = np.tile(np.eye(4), (len(t), 1, 1))
    G[:, 0, 3], G[:, 1, 3] = 0.8 * t, 3 * np.sin(0.1 * t)
    G[:, :3, :3] = Rot.from_euler("z", 0.3 * np.sin(0.1 * t)[:, None]).as_matrix()
    th = np.radians(0.3) * (np.exp(-0.5 * ((t - 35) / 10) ** 2) - np.exp(-0.5 * ((t - 85) / 10) ** 2))  # up, then down again, slower than the 20 s mean
    W = Rot.from_euler("y", -th[:, None]).as_matrix()
    tilted, lifted = G.copy(), G.copy()
    tilted[:, :3, :3] = W @ G[:, :3, :3]
    st = np.einsum("nij,nj->ni", W[:-1], np.diff(G[:, :3, 3], axis=0))
    tilted[1:, :3, 3] = np.cumsum(st, 0)
    lifted[:, 2, 3] = tilted[:, 2, 3]
    ti = np.arange(-1, 121, 0.01)
    T0 = np.interp(ti, t, 0.3 * np.sin(0.1 * t))
    a = np.einsum("nji,nj->ni", Rot.from_euler("z", T0[:, None]).as_matrix(), np.tile([0, 0, 9.81], (len(ti), 1))) + r.normal(0, 0.02, (len(ti), 3)) + [0.1, -0.05, 0.02]
    imu = (ti, np.c_[0 * ti, 0 * ti, np.gradient(T0, ti)], a)
    for M, tilt in ((tilted, True), (lifted, False)):
        S = {"a": [(M[:, :3, 3], M[:, :3, :3])], "b": [(G[:, :3, 3], G[:, :3, :3])]}
        ev, _, _ = gap.episodes(t, S, "a", "b", G[:, :3, 3])
        assert any(e["component"] == "vertical" for e in ev)
        m = gap.mechanism(t, S, "a", "b", G[:, :3, 3], ev, imu, gap.Gyro(imu[0], imu[1]))
        e = max((e for e in ev if e["component"] == "vertical"), key=lambda e: e["peak_m"])
        assert (abs(e["by_tilt_m"]) > 5 * abs(e["by_matching_m"])) == tilt
        assert (m["ate_with_b_tilt_m"] < 0.2 * m["ate_m"]) == tilt
        if tilt:
            assert m["imu"]["correlation"][1] > 0.9 and m["ate_with_opposite_tilt_m"] > 1.5 * m["ate_m"]


def test_place_or_time():
    t = np.arange(0, 200, 0.1)
    G = np.c_[8 * np.cos(0.25 * t), 5 * np.sin(0.25 * t), 0 * t]
    place = np.c_[0.02 * np.sin(0.4 * G[:, 0]), 0 * t, 0.03 * np.cos(0.4 * G[:, 1])]
    time = np.c_[0.02 * np.sin(0.11 * t), 0 * t, 0.03 * np.cos(0.07 * t)]
    a, b = gap.place_or_time(t, place, G), gap.place_or_time(t, time, G)
    assert max(a["horizontal"], a["vertical"]) < 0.4 and min(b["horizontal"], b["vertical"]) > 0.7
