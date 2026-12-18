"""Lifelong SLAM on a real Stata bag: map from a first session, then localize + maintain the map in a second session.

    python3 real_lifelong.py <seq_dir> <out_dir> [--split 200]

Session 1 = scans before --split seconds: `ct_frontend --slam --dump-graph` -> map points with per-point covariance
(map_uncertainty.py, edge sigmas calibrated in the map-in-the-loop simulator (TSDF world): odometry x2, loop x1).
Session 2 = scans after the split, started from session 1's last pose composed with the odometry increment (no
ground truth), run three ways against the stored map:
  static     localization only (--loc-map)
  lifelong   localization + removal / addition (--lifelong): the updated map is written
  slam       plain SLAM on the whole bag (reference: it has the whole history and its own loop closures)
Each session-2 run is joined to session 1 and scored by eval_real.py: segment 2 (302-390 s) lies in session 2, and
the "carried" score (aligned once at segment 1's start) says whether session 2 stays in the stored map's frame.
Writes runs (.tum), maps (.f32), <out>/eval_lifelong.json/.png and <out>/lifelong_map.png.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "cpp_frontend"))
import run_cpp  # noqa: E402

FE = HERE / "cpp_frontend" / "build" / "ct_frontend"
PY = sys.executable
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"]
INK, INK2 = "#191919", "#666666"


def read_bin(p):
    with open(p, "rb") as f:
        n, nb = np.fromfile(f, "<i4", 2)
        dt = np.fromfile(f, "<f8", 1)
        t = np.fromfile(f, "<f8", n)
        ang = np.fromfile(f, "<f8", nb)
        bt = np.fromfile(f, "<f8", nb)
        scans = np.fromfile(f, "<f4", n * nb).reshape(n, nb)
        od = np.fromfile(f, "<f8", 3 * n).reshape(n, 3)
    return dt, t, ang, bt, scans, od


def write_bin(p, dt, t, ang, bt, scans, od):
    with open(p, "wb") as f:
        np.array([len(t), len(ang)], "<i4").tofile(f)
        dt.astype("<f8").tofile(f)
        for a in (t, ang, bt):
            a.astype("<f8").tofile(f)
        scans.astype("<f4").tofile(f)
        od.astype("<f8").tofile(f)


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    return a[np.argsort(a[:, 0])]


def comp(a, b):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])


def inv(a):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([-(c * a[0] + s * a[1]), s * a[0] - c * a[1], -a[2]])


def run(cmd, log=None):
    r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True, check=True)
    if log:
        Path(log).write_text(r.stdout + r.stderr)
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("seq")
    ap.add_argument("out")
    ap.add_argument("--split", type=float, default=200.0)
    a = ap.parse_args()
    seq, out = Path(a.seq), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    full = run_cpp.export(seq, "odom_imu")
    dt, t, ang, bt, scans, od = read_bin(full)
    k = int(np.searchsorted(t, t[0] + a.split))
    write_bin(out / "s1.bin", dt, t[:k], ang, bt, scans[:k], od[:k])
    write_bin(out / "s2.bin", dt, t[k:], ang, bt, scans[k:], od[k:])
    # session 1 (and the full-bag SLAM reference)
    run([FE, out / "s1.bin", out / "s1_slam.tum", "--slam", "--dump-graph", out / "s1.graph"], out / "s1_slam.log")
    run([FE, full, out / "full_slam.tum", "--slam"], out / "full_slam.log")
    r = run([PY, HERE / "map_uncertainty.py", seq, out / "s1_slam.tum", out / "s1.graph", out / "map_s1",
             "--odo-inflate", "2", "--loop-inflate", "1", "--no-truth"])
    info = {"split_s": a.split, "session1_scans": k, "session2_scans": len(t) - k,
            "map_s1": json.loads(r.stdout.strip().splitlines()[-1])}
    # session 2 start pose: session 1's last pose + the odometry increment (no ground truth)
    s1 = load_tum(out / "s1_slam.tum")
    yaw = 2 * np.arctan2(s1[-1, 6], s1[-1, 7])
    x0 = comp(np.array([s1[-1, 1], s1[-1, 2], yaw]), comp(inv(od[k - 1]), od[k]))  # od rows are poses
    init = [f"{v:.9f}" for v in x0]
    common = ["--loc-map", out / "map_s1.f32", "--loc-map-cov", out / "map_s1.cov.f32", "--loc-init", *init]
    run([FE, out / "s2.bin", out / "s2_static.tum", *common, "--cov-out", out / "s2_static.cov"], out / "s2_static.log")
    r = run([FE, out / "s2.bin", out / "s2_lifelong.tum", *common, "--cov-out", out / "s2_lifelong.cov",
             "--lifelong", out / "map_s1s2.f32"], out / "s2_lifelong.log")
    info["lifelong"] = json.loads("{" + r.stderr.strip().splitlines()[-1].strip("{}") + "}")
    # joined trajectories (session 1 + session 2 variant)
    runs = {}
    for lab in ("static", "lifelong"):
        j = np.vstack([s1, load_tum(out / f"s2_{lab}.tum")])
        np.savetxt(out / f"joined_{lab}.tum", j, fmt="%.9f")
        runs[lab] = out / f"joined_{lab}.tum"
    ev = run([PY, HERE / "eval_real.py", seq, f"{out / 'full_slam.tum'}:full-bag SLAM (reference)",
              f"{runs['static']}:session 1 SLAM + session 2 static localization",
              f"{runs['lifelong']}:session 1 SLAM + session 2 lifelong",
              "--out", out, "--name", "eval_lifelong"])
    info["eval_stdout"] = ev.stdout.strip().splitlines()[-6:]
    # map uncertainty reported in session 2 (median sigma), and the change log
    for lab in ("static", "lifelong"):
        C = np.loadtxt(out / f"s2_{lab}.cov", ndmin=2)
        info[f"s2_{lab}_map_sigma_cm_p50"] = float(np.median(np.sqrt(C[:, 7] + C[:, 9])) * 100)
    plot(seq, out, s1, info)
    (out / "lifelong.json").write_text(json.dumps(info, indent=1))
    print(json.dumps({k_: v for k_, v in info.items() if k_ != "eval_stdout"}, indent=1))
    print("\n".join(info["eval_stdout"]))


def plot(seq, out, s1, info):
    M = np.fromfile(out / "map_s1.f32", "<f4").reshape(-1, 2)[::20]
    log = [ln.split() for ln in (out / "map_s1s2.f32.log").read_text().splitlines() if ln]
    R = np.array([[float(r[1]), float(r[2])] for r in log if r[0] == "R"]).reshape(-1, 2)
    A = np.array([[float(r[1]), float(r[2])] for r in log if r[0] == "A"]).reshape(-1, 2)
    s2 = load_tum(out / "s2_lifelong.tum")
    st = load_tum(out / "s2_static.tum")
    gt = load_tum(seq / "gt.tum")
    fig, axs = plt.subplots(1, 2, figsize=(15, 6.5), gridspec_kw={"width_ratios": [1.35, 1]})
    ax = axs[0]
    ax.scatter(M[:, 0], M[:, 1], s=0.15, color="#9a9a9a", lw=0, rasterized=True, label="stored map (session 1)")
    if len(R):
        ax.scatter(R[:, 0], R[:, 1], s=2.5, color="#d03b3b", lw=0, label=f"removed in session 2 ({len(R)} cells)")
    if len(A):
        ax.scatter(A[:, 0], A[:, 1], s=2.5, color=SERIES[2], lw=0, label=f"added in session 2 ({len(A)} cells)")
    ax.plot(s1[:, 1], s1[:, 2], color=SERIES[0], lw=0.9, label="session 1 (SLAM)")
    ax.plot(s2[:, 1], s2[:, 2], color=SERIES[1], lw=0.9, label="session 2 (lifelong)")
    ax.set_aspect("equal")
    ax.set_title("Stata 2012-01-27: stored map, session trajectories, detected changes", fontsize=9, loc="left", color=INK)
    ax.legend(fontsize=7, frameon=False, loc="best", markerscale=4)
    ax.tick_params(colors=INK2, labelsize=7)
    # error over time in session 2 against ground truth segment 2, carried alignment (eval_real.py does this exactly;
    # here: the localized pose against the ground-truth pose after aligning ground truth to session 1 at its start)
    ax = axs[1]
    s1t = s1[:, 0]
    g1 = gt[gt[:, 0] <= s1t[-1]]
    i0 = np.searchsorted(s1t, g1[0, 0])
    yaw_e = 2 * np.arctan2(s1[i0, 6], s1[i0, 7])
    yaw_g = 2 * np.arctan2(g1[0, 6], g1[0, 7])
    dth = yaw_e - yaw_g
    c, s = np.cos(dth), np.sin(dth)

    def to_map(G):
        x, y = G[:, 1] - g1[0, 1], G[:, 2] - g1[0, 2]
        return np.c_[s1[i0, 1] + c * x - s * y, s1[i0, 2] + s * x + c * y]

    g2 = gt[gt[:, 0] > s1t[-1]]
    G2 = to_map(g2)
    for k, (lab, E) in enumerate((("session 2 static localization", st), ("session 2 lifelong", s2))):
        ex = np.interp(g2[:, 0], E[:, 0], E[:, 1])
        ey = np.interp(g2[:, 0], E[:, 0], E[:, 2])
        e = np.hypot(ex - G2[:, 0], ey - G2[:, 1]) * 100
        ax.plot(g2[:, 0] - gt[0, 0], e, color=SERIES[k + 3], lw=1.0, label=f"{lab} (p50 {np.median(e):.1f} cm)")
    F = load_tum(out / "full_slam.tum")
    ex, ey = np.interp(g2[:, 0], F[:, 0], F[:, 1]), np.interp(g2[:, 0], F[:, 0], F[:, 2])
    e = np.hypot(ex - G2[:, 0], ey - G2[:, 1]) * 100
    ax.plot(g2[:, 0] - gt[0, 0], e, color=INK2, lw=1.0, ls="--", label=f"full-bag SLAM (p50 {np.median(e):.1f} cm)")
    ax.set_xlabel("time (s)", fontsize=8, color=INK2)
    ax.set_ylabel("position error, ground-truth segment 2,\naligned once at segment 1's start (cm)", fontsize=8, color=INK2)
    ax.set_title("session 2 in the stored map's frame", fontsize=9, loc="left", color=INK)
    ax.legend(fontsize=7, frameon=False)
    ax.grid(True, color="#e6e6e6", lw=0.6)
    ax.tick_params(colors=INK2, labelsize=7)
    fig.tight_layout()
    fig.savefig(out / "lifelong_map.png", dpi=150)


if __name__ == "__main__":
    main()
