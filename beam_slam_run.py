"""Online map + trajectory from the per-beam filter (Cython), scored like Cartographer."""

import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

sys.path.insert(0, str(Path(__file__).parent / "beam_ekf"))
sys.path.insert(0, str(Path(__file__).parent))
import beam_slam
from beam_ekf_test import vel
from evaluate import load_tum
from map_metrics import evaluate_map

RES = 0.05


def run(sim, out_tum, key="odom_imu", chunk=5, boot=3, minhits=2, ratio=0.3, **kw):
    d = dict(np.load(Path(sim) / "data.npz"))
    segs = d["segs"]
    x0, y0 = segs[:, [0, 2]].min() - 4.0, segs[:, [1, 3]].min() - 4.0
    nx = int((segs[:, [0, 2]].max() + 4.0 - x0) / RES)
    ny = int((segs[:, [1, 3]].max() + 4.0 - y0) / RES)
    hits = np.zeros((ny, nx), np.float32)
    miss = np.zeros((ny, nx), np.float32)
    dist = np.full((ny, nx), 50.0)
    gx = np.zeros((ny, nx))
    gy = np.zeros((ny, nx))
    n = len(d["t"])
    dt = float(d["scan_period"])
    v, w = vel(d[key], dt)
    scans = d["scans"].astype(np.float32)
    est = np.zeros((n, 3))
    g0 = d["gt"][0].astype(float)
    st = np.r_[g0, 1e-4, 0, 0, 1e-4, 0, 1e-5]
    est[0] = g0
    ready = False
    t0 = time.perf_counter()
    tfield = 0.0
    i = 1
    while i < n:
        j = min(n, i + chunk)
        bp = np.zeros((j - i, scans.shape[1], 3))
        beam_slam.process(
            scans,
            d["angles"],
            v,
            w,
            i,
            j,
            st,
            hits,
            miss,
            dist,
            gx,
            gy,
            x0,
            y0,
            RES,
            dt,
            est,
            int(ready),
            bp,
            **kw,
        )
        beam_slam.insert(scans, d["angles"], bp, i, j, hits, miss, x0, y0, RES)
        i = j
        if i >= boot:
            a = time.perf_counter()
            occ = (hits >= minhits) & (hits / (hits + miss + 1e-9) > ratio)
            if occ.sum() > 300:
                dist = distance_transform_edt(~occ) * RES
                gy, gx = np.gradient(dist, RES)
                ready = True
            tfield += time.perf_counter() - a
    el = time.perf_counter() - t0
    with open(out_tum, "w") as f:
        for t, p in zip(d["t"], est, strict=True):
            f.write(
                f"{t:.6f} {p[0]} {p[1]} 0 0 0 {np.sin(p[2] / 2)} {np.cos(p[2] / 2)}\n"
            )
    return est, hits, miss, el / n * 1e3, tfield / n * 1e3, (x0, y0)


if __name__ == "__main__":
    S = Path("/tmp/claude-0/s/840028564401/scratchpad/dx")
    for L in sys.argv[1:] or ["L1", "L2", "L3"]:
        sim = S / f"nz_{L}"
        out = S / f"bs_beam_{L}.tum"
        est, hits, miss, ms, msf, _ = run(sim, out)
        gt = load_tum(sim / "gt.tum")
        ate = np.sqrt(np.mean(np.sum((est[:, :2] - gt[:, 1:3]) ** 2, 1)))
        m = evaluate_map(sim, out, deskew=True, stride=5)
        print(
            L,
            "beam-filter ATE %.2f cm" % (ate * 100),
            "| %.2f ms/scan (of which field rebuild %.2f)" % (ms, msf),
            json.dumps({k: round(float(x), 3) for k, x in m.items()}),
            flush=True,
        )
