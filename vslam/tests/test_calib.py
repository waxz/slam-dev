"""tools/calib.py on simulated cameras with known numbers: derivatives, a board from scratch, planted errors in an ordinary recording. Needs OpenCV."""
import os
import sys
from pathlib import Path

os.environ.setdefault("OPENBLAS_NUM_THREADS", "2")
import numpy as np  # noqa: E402
import pytest  # noqa: E402

pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import calib as C  # noqa: E402


def truth():
    q = C.Calib()
    q.c = [np.array([351.0, 350.5, 357, 262, -0.036, -0.006, 0.003, -0.001]), np.array([350.2, 350.0, 362, 288, -0.038, -0.002, -0.001, 0.0005])]
    q.R10, q.t10 = C.Exp(np.radians([-0.35, 0.42, -0.5])), np.array([0.1107, 0.0004, 0.0002])
    q.Rci = C.Exp([1.2, -1.2, 1.2])
    q.td = 0.0018
    return q


def test_projection_and_its_derivatives():
    rng, c = np.random.default_rng(0), truth().c[0]
    q = rng.normal(size=(200, 3)) * [1, 1, 0.3] + [0, 0, 0.9]
    q = q[q[:, 2] > 0.1]
    uv, Jq, Jc = C.project(q, c, True)
    b = C.rays(uv, c)
    assert np.allclose(np.cross(b, q / np.linalg.norm(q, axis=1)[:, None]), 0, atol=1e-8)  # there and back
    for k in range(3):
        d = 1e-6 * np.eye(3)[k]
        assert np.allclose(Jq[:, :, k], (C.project(q + d, c) - C.project(q - d, c)) / 2e-6, atol=1e-3, rtol=1e-4)
    for k in range(8):
        d = 1e-6 * np.eye(8)[k]
        assert np.allclose(Jc[:, :, k], (C.project(q, c + d) - C.project(q, c - d)) / 2e-6, atol=1e-4, rtol=1e-5)


def window(cal, rng, frames=6, n=70, noise=0.08, steady=False):
    """A few stereo pairs while the rig turns and walks, with the gyro's samples (bias, late clock)."""
    X = C.rays(np.c_[rng.uniform(60, 660, n), rng.uniform(60, 480, n)], cal.c[0]) * rng.uniform(1.5, 15, (n, 1))
    w, v = rng.normal(size=3) * 0.5, rng.normal(size=3) * 0.8  # IMU's turn: angle = w (s + a s^2); speed
    a = 0.0 if steady else 1.5
    ang = lambda s: s + a * s * s  # noqa: E731
    t = 1.6e9 + 0.133 * np.arange(frames)
    U = np.full((2, frames, n, 2), np.nan)
    for f in range(frames):
        R = cal.Rci @ C.Exp(w * ang(0.133 * f)).T @ cal.Rci.T
        Y = X @ R.T + v * 0.133 * f
        for c in (0, 1):
            y = Y if c == 0 else Y @ cal.R10.T + cal.t10
            uv = C.project(y, cal.c[c]) + rng.normal(0, noise, (n, 2))
            ok = (uv > 5).all(1) & (uv[:, 0] < 715) & (uv[:, 1] < 535) & (y[:, 2] > 0.3)
            U[c, f, ok] = uv[ok]
    U[1, :, :3] += 25  # wrong matches
    good = np.isfinite(U[0, 0, :, 0]) & np.isfinite(U[1, 0, :, 0])
    ts = np.arange(t[0] - 0.1, t[-1] + 0.1, 0.005)
    g = np.c_[ts, w * (1 + 2 * a * (ts - t[0] - cal.td))[:, None] + [0.002, -0.001, 0.003]]
    return C.Window(U[0][:, good], U[1][:, good], [(t[f - 1], t[f], g) for f in range(1, frames)])


def test_window_derivatives():
    cal, rng = truth(), np.random.default_rng(1)
    w = window(cal, rng, n=15)
    w.start(cal)
    r, G, L, _ = w.lin(cal)
    for k in (0, 5, 9, 17, 20, 23, 25, 27, 29):
        h = 1e-6 if k != 25 else 1e-4
        x = np.zeros(C.NG)
        x[k] = h
        assert np.allclose(G[:, k], (w.lin(cal.plus(x))[0] - r) / h, atol=3e-2, rtol=2e-3), C.NAMES[k]
    for k in (0, 4, 8, 6 * (w.F - 1), 6 * (w.F - 1) + 5):
        x = np.zeros(L.shape[1])
        x[k] = 1e-6
        w.move(x)
        d = (w.lin(cal)[0] - r) / 1e-6
        w.undo()
        assert np.allclose(L[:, k], d, atol=3e-2, rtol=2e-3), k


def test_planted_errors_are_found_and_repaired():
    cal, rng = truth(), np.random.default_rng(2)
    W = [window(cal, rng) for _ in range(14)]
    D = []
    for _ in range(12):
        uv = np.c_[rng.uniform(60, 660, 60), rng.uniform(60, 480, 60)]
        z = rng.uniform(1.5, 12, 60)
        b = C.rays(uv, cal.c[0])
        Y = b / b[:, 2:] * z[:, None]
        D.append(C.Depth(uv + rng.normal(0, 0.08, uv.shape), C.project(Y @ cal.R10.T + cal.t10, cal.c[1]) + rng.normal(0, 0.08, uv.shape), z + rng.normal(0, 0.02, 60)))
    bad = C.spoil(cal, [0.3, 0.1, 0.1, 1.0, 5.0])
    state = lambda rows: {n: s for n, s, _ in rows}  # noqa: E731
    assert set(state(C.check(cal, W, D)).values()) == {"ok"}
    s = state(C.check(bad, W, D))
    assert s["stereo: height of matches"] == s["stereo: depth against the lidar"] == "FAIL" and s["camera to IMU: clock"] == "warn"
    sig = C.prior(t=5e-5)
    for g in W + D:
        g.start(bad)
    P = C.Problem(bad, W + D, np.ones(C.NG, bool), sig)
    q = P.solve(12)
    e = q.minus(cal)
    assert np.abs(np.degrees(e[C.R10])).max() < 0.02 and np.abs(np.degrees(e[C.RCI])).max() < 0.15 and abs(e[C.TD][0]) < 3e-4
    assert np.abs(e[[0, 1, 8, 9]]).max() < 1.0  # focal lengths: 3.5 px wrong before
    assert set(state(C.check(q, W, D)).values()) == {"ok"}
    a, _, _ = C.imu_fit(C.turns(W, cal), cal)
    assert np.allclose(a[4:7], [0.002, -0.001, 0.003], atol=1e-3) and abs(a[7]) < 0.003


def test_what_is_not_seen_is_said(capsys):
    cal, rng = truth(), np.random.default_rng(3)
    W = [window(cal, rng, steady=True) for _ in range(5)]
    s = {n: q for n, q, _ in C.check(cal, W, [])}
    assert s["stereo: depth"] == "cannot tell"  # no depth: whether they squint
    assert s["camera to IMU: clock"] == "cannot tell"  # turning at a constant rate
    for g in W:
        g.start(cal)
    P = C.Problem(cal, W, np.ones(C.NG, bool), C.prior(t=5e-5))
    P.solve(5)
    C.report(P)
    out = capsys.readouterr().out
    assert "not measured" in next(l for l in out.splitlines() if l.startswith("  t10.x"))


def test_a_board_from_scratch():
    cal, rng = truth(), np.random.default_rng(4)
    gx, gy = np.meshgrid(np.arange(12) * 0.057, np.arange(12) * 0.057)
    X = np.c_[gx.ravel(), gy.ravel(), np.zeros(144)]
    G = []
    for _ in range(40):
        R = C.Exp(rng.normal(size=3) * 0.35)
        t = np.r_[rng.uniform(-0.5, 0.5, 2), rng.uniform(0.35, 0.9)] - R @ X.mean(0)
        q = []
        for c in (0, 1):
            Y = X @ R.T + t
            Y = Y if c == 0 else Y @ cal.R10.T + cal.t10
            uv = C.project(Y, cal.c[c]) + rng.normal(0, 0.1, (144, 2))
            ok = (uv > 5).all(1) & (uv[:, 0] < 715) & (uv[:, 1] < 535) & (Y[:, 2] > 0.1)
            q.append((X[ok], uv[ok]) if ok.sum() > 30 else None)
        if q[0] and q[1]:
            G.append(C.Board([q[0][0], q[1][0]], [q[0][1], q[1][1]]))
    start = C.Calib()
    start.c = [np.array([330.0, 330, 360, 270, 0, 0, 0, 0])] * 2
    start.R10, start.t10 = np.eye(3), np.array([0.1, 0, 0])
    for g in G:
        g.start(start)
    free = np.zeros(C.NG, bool)
    free[:22] = True
    P = C.Problem(start, G, free, np.full(C.NG, np.inf))
    q = P.solve(50)
    e = q.minus(cal)
    assert np.abs(e[[0, 1, 2, 3, 8, 9, 10, 11]]).max() < 0.5 and np.abs(np.degrees(e[C.R10])).max() < 0.03 and np.abs(e[C.T10]).max() < 5e-4
    assert (np.abs(e[:22]) < 6 * P.sigma[:22]).all()  # and it knows how well
