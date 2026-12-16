"""Quick test: Cython per-beam EKF with odometry motion input vs odometry alone, plus static skip."""

import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent / "beam_ekf"))
sys.path.insert(0, str(Path(__file__).parent))
import beam_ekf
import beam_event_feasibility as bf

S = bf.S


def vel(odom, dt):
    """Causal body-frame (v, w) from consecutive odometry poses."""
    v = np.zeros(len(odom))
    w = np.zeros(len(odom))
    dp = odom[1:, :2] - odom[:-1, :2]
    th = odom[:-1, 2]
    v[1:] = (dp[:, 0] * np.cos(th) + dp[:, 1] * np.sin(th)) / dt
    d = odom[1:, 2] - odom[:-1, 2]
    w[1:] = ((d + np.pi) % (2 * np.pi) - np.pi) / dt
    return v, w


def run(lvl, key, n, **kw):
    d = dict(np.load(S / f"nz_{lvl}/data.npz"))
    F = bf.Field(d["segs"])
    dt = float(d["scan_period"])
    v, w = vel(d[key][:n], dt)
    t0 = time.perf_counter()
    est, ns = beam_ekf.run(
        d["scans"][:n].astype(np.float32),
        d["angles"],
        v,
        w,
        F.d,
        F.gx,
        F.gy,
        F.x0,
        F.y0,
        bf.RES,
        d["gt"][0].astype(float),
        dt,
        **kw,
    )
    el = (time.perf_counter() - t0) / n * 1e3
    g = d["gt"][:n]
    err = np.hypot(*(est[:, :2] - g[:, :2]).T)
    # odometry dead reckoning (started at gt[0])
    od = d[key][:n] - d[key][0] + d["gt"][0]
    eo = np.hypot(*(od[:, :2] - g[:, :2]).T)
    return err, eo, el, ns


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 2800
    print(f"{n} scans")
    for lvl in ("L1", "L2", "L3"):
        for key in ("odom", "odom_imu"):
            e, eo, ms, ns = run(lvl, key, n)
            print(
                f"{lvl} input={key:8s} dead-reckoning RMSE {np.sqrt(np.mean(eo**2)) * 100:7.1f} cm | "
                f"cython per-beam EKF RMSE {np.sqrt(np.mean(e**2)) * 100:5.2f} cm max {e.max() * 100:5.1f} cm | "
                f"{ms:5.2f} ms/scan",
                flush=True,
            )
    # beam subsampling and static scans
    for bs in (1, 2, 4):
        e, _, ms, _ = run("L3", "odom_imu", n, beam_step=bs)
        print(
            f"L3 beam_step {bs}: RMSE {np.sqrt(np.mean(e**2)) * 100:5.2f} cm, {ms:5.2f} ms/scan"
        )
    # static stretch: robot parked, odometry says 0
    d = dict(np.load(S / "nz_L2/data.npz"))
    F = bf.Field(d["segs"])
    k = 400
    sc = np.repeat(d["scans"][k : k + 1], 400, 0).astype(np.float32)
    z = np.zeros(400)
    for thr, lab in ((0.02, "static skip on"), (-1.0, "static skip off")):
        t0 = time.perf_counter()
        est, ns = beam_ekf.run(
            sc,
            d["angles"],
            z,
            z,
            F.d,
            F.gx,
            F.gy,
            F.x0,
            F.y0,
            bf.RES,
            d["gt"][k].astype(float),
            0.05,
            static_v=thr,
            static_w=thr,
        )
        el = (time.perf_counter() - t0) / 400 * 1e3
        print(
            f"parked, {lab}: drift {np.hypot(*(est[-1, :2] - d['gt'][k, :2])) * 100:.3f} cm, {el:.2f} ms/scan, static scans {ns}"
        )
