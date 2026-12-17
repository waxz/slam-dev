"""How far is the simulator from the Stata Center data? Same statistics for a real and a simulated sequence.

    python3 stata_realism.py <real_seq_dir> <sim_dir> [<sim_dir> ...] --out <dir>

Sensor:   scan period and jitter, beams / FoV / angular step, sweep time per scan, range distribution, invalid
          returns (by range and by beam angle), range quantisation, range noise vs range and vs incidence angle
          (std of each beam over stationary periods), isolated spikes and mixed pixels at depth edges.
Motion:   speed, yaw rate, acceleration (from ground truth).
Odometry: distance scale error and heading drift against ground truth over 5 s windows.
IMU:      gyro bias and noise while stationary (real only; the simulator's values are its constants).
Ground truth (real): high-frequency jitter (residual to a 1 s smoothing), distance of scan points to the plan.
Writes realism.json and realism.png into --out.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import itertools

import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import savgol_filter

SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600"]
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
RBINS = [0.1, 1, 2, 4, 8, 15, 30, 60]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def load(seq: Path):
    d = dict(np.load(seq / "data.npz"))
    g = np.loadtxt(seq / "gt.tum", ndmin=2)
    gt = np.c_[g[:, 0], g[:, 1], g[:, 2], 2 * np.arctan2(g[:, 6], g[:, 7])]
    N = d["scans"].shape[1]
    if "beam_time" not in d:  # simulator: beams spread over the whole period
        d["beam_time"] = np.arange(N) / N * float(d["scan_period"])
    return d, gt


def gt_at(gt, tq):
    yaw = np.unwrap(gt[:, 3])
    ok = (tq >= gt[0, 0]) & (tq <= gt[-1, 0])
    P = np.c_[
        np.interp(tq, gt[:, 0], gt[:, 1]),
        np.interp(tq, gt[:, 0], gt[:, 2]),
        np.interp(tq, gt[:, 0], yaw),
    ]
    # inside a ground-truth segment only (gaps > 1 s are holes)
    j = np.clip(np.searchsorted(gt[:, 0], tq), 1, len(gt) - 1)
    ok &= (gt[j, 0] - gt[j - 1, 0]) < 1.0
    return P, ok


def stationary_runs(d, min_len=20):
    """Index runs where odometry shows no motion (scan-to-scan), at least min_len scans."""
    od, t = d["odom"], d["t"]
    v = np.r_[np.hypot(*np.diff(od[:, :2], axis=0).T) / np.diff(t), np.inf]
    w = np.r_[np.abs(wrap(np.diff(od[:, 2]))) / np.diff(t), np.inf]
    st = (v < 0.002) & (w < 0.002)
    runs, i = [], 0
    while i < len(st):
        if st[i]:
            j = i
            while j < len(st) and st[j]:
                j += 1
            if j - i >= min_len:
                runs.append((i + 2, j - 2))  # trim the ends
            i = j
        else:
            i += 1
    return runs


def sensor(d, gt, real):
    t, R, ang = d["t"], d["scans"].astype(float), d["angles"]
    out = {}
    dt = np.diff(t)
    out["scan_period_ms"] = float(np.median(dt) * 1e3)
    out["scan_jitter_ms_std"] = float(np.std(dt[dt < 2 * np.median(dt)]) * 1e3)
    out["scan_gaps_over_1.5x"] = int((dt > 1.5 * np.median(dt)).sum())
    out["beams"] = int(R.shape[1])
    out["fov_deg"] = float(np.degrees(ang[-1] - ang[0] + (ang[1] - ang[0])))
    out["angle_step_deg"] = float(np.degrees(ang[1] - ang[0]))
    out["sweep_ms"] = float(d["beam_time"][-1] * 1e3)
    fin = np.isfinite(R)
    out["valid_frac"] = float(fin.mean())
    rv = R[fin]
    out["range_pct_5_50_95_max"] = [
        float(x) for x in np.percentile(rv, [5, 50, 95, 100])
    ]
    steps = np.diff(np.unique(np.round(rv[:200000], 6)))
    out["range_quantum_mm"] = float(
        np.round(np.percentile(steps[steps > 0], 1) * 1e3, 3)
    )
    # invalid returns by beam angle (10 deg bins)
    edges = np.linspace(ang[0], ang[-1] + 1e-9, 27)
    k = np.digitize(ang, edges) - 1
    out["invalid_by_angle"] = [
        [
            float(np.degrees(0.5 * (edges[b] + edges[b + 1]))),
            float(1 - fin[:, k == b].mean()),
        ]
        for b in range(len(edges) - 1)
        if (k == b).any()
    ]

    # range noise from stationary runs: per-beam std across the run (static scene)
    runs = stationary_runs(d) if "odom" in d else []
    stds, means, inc = [], [], []
    for a, b in runs:
        blk = R[a:b]
        okb = np.isfinite(blk).all(0)
        if okb.sum() < 50:
            continue
        m = np.median(blk[:, okb], 0)
        s = 1.4826 * np.median(
            np.abs(blk[:, okb] - m), 0
        )  # robust per-beam spread (outliers counted apart)
        # incidence angle from the neighbouring mean ranges (surface direction in the scan)
        mm = np.full(len(ang), np.nan)
        mm[okb] = m
        x, y = mm * np.cos(ang), mm * np.sin(ang)
        tx, ty = np.gradient(x), np.gradient(y)
        cosi = np.abs(-ty * np.cos(ang) + tx * np.sin(ang)) / np.maximum(
            np.hypot(tx, ty), 1e-9
        )
        stds.append(s)
        means.append(m)
        inc.append(np.degrees(np.arccos(np.clip(cosi[okb], 0, 1))))
    noise = []
    if stds:
        s, m, ia = np.concatenate(stds), np.concatenate(means), np.concatenate(inc)
        for lo, hi in itertools.pairwise(RBINS):
            sel = (m >= lo) & (m < hi)
            if sel.sum() > 30:
                noise.append(
                    [
                        lo,
                        hi,
                        float(np.median(s[sel]) * 1e3),
                        float(np.percentile(s[sel], 90) * 1e3),
                        int(sel.sum()),
                    ]
                )
        inc_bins = []
        for lo, hi in ((0, 30), (30, 60), (60, 75), (75, 90)):
            sel = (ia >= lo) & (ia < hi) & (m < 8)
            if sel.sum() > 30:
                inc_bins.append(
                    [lo, hi, float(np.median(s[sel]) * 1e3), int(sel.sum())]
                )
        out["noise_vs_incidence_mm"] = inc_bins
        out["stationary_scans_used"] = int(sum(b - a for a, b in runs))
    out["noise_vs_range_mm"] = noise  # [lo, hi, median std, p90 std, n]

    # isolated spikes and mixed pixels (on a subsample of scans)
    sub = R[:: max(1, len(R) // 1500)]
    e = sub[:, 1:-1] - 0.5 * (sub[:, :-2] + sub[:, 2:])
    smooth = np.abs(sub[:, 2:] - sub[:, :-2]) < 0.05
    spikes = smooth & np.isfinite(e) & (np.abs(e) > 0.2)
    jump = np.abs(sub[:, 2:] - sub[:, :-2]) > 0.5
    lo_, hi_ = np.minimum(sub[:, :-2], sub[:, 2:]), np.maximum(sub[:, :-2], sub[:, 2:])
    mixed = (
        jump
        & np.isfinite(sub[:, 1:-1])
        & (sub[:, 1:-1] > lo_ + 0.1)
        & (sub[:, 1:-1] < hi_ - 0.1)
    )
    n = np.isfinite(sub[:, 1:-1]).sum()
    out["spikes_per_1000"] = float(spikes.sum() / n * 1e3)
    out["mixed_pixels_per_1000"] = float(mixed.sum() / n * 1e3)
    out["mixed_per_edge"] = float(mixed.sum() / max(jump.sum(), 1))
    return out


def motion(gt):
    """Speed, yaw rate, acceleration on a 20 Hz grid inside ground-truth segments."""
    t = np.arange(gt[0, 0], gt[-1, 0], 0.05)
    P, ok = gt_at(gt, t)
    P, t = P[ok], t[ok]
    v = np.hypot(*np.gradient(P[:, :2], t, axis=0).T)
    w = np.gradient(P[:, 2], t)
    a = np.gradient(savgol_filter(v, 11, 2), t)
    pct = lambda x: [float(np.percentile(x, q)) for q in (50, 95, 99)]  # noqa: E731
    return {
        "speed_p50_95_99": pct(v),
        "yawrate_abs_p50_95_99": pct(np.abs(w)),
        "accel_abs_p50_95_99": pct(np.abs(a)),
        "moving_frac": float((v > 0.05).mean()),
    }


def odometry(d, gt, keys):
    """Distance scale error and heading drift of odometry over 5 s windows (moving only)."""
    out = {}
    t = d["t"]
    P, ok = gt_at(gt, t)
    for key in keys:
        if key not in d:
            continue
        od = d[key]
        sc, dy, dyr = [], [], []
        for i in range(0, len(t) - 100, 20):
            j = i + 100
            if not (ok[i] and ok[j] and ok[i:j].all()):
                continue
            dg = np.hypot(*np.diff(P[i : j + 1, :2], axis=0).T).sum()
            do = np.hypot(*np.diff(od[i : j + 1, :2], axis=0).T).sum()
            turn = np.abs(np.diff(P[i : j + 1, 2])).sum()
            if dg > 1.0:
                sc.append(do / dg - 1)
            e = wrap((od[j, 2] - od[i, 2]) - (P[j, 2] - P[i, 2]))
            if dg > 1.0:
                dy.append(np.degrees(e) / dg)
            if turn > 0.5:
                dyr.append(e / turn)
        out[key] = {
            "scale_err_pct_median_p90abs": [
                float(np.median(sc) * 100),
                float(np.percentile(np.abs(sc), 90) * 100),
            ]
            if sc
            else None,
            "yaw_drift_deg_per_m_median_p90abs": [
                float(np.median(dy)),
                float(np.percentile(np.abs(dy), 90)),
            ]
            if dy
            else None,
            "yaw_err_per_rad_turned_median": float(np.median(dyr)) if dyr else None,
        }
    return out


def imu_stats(d):
    if "imu_t" not in d or not len(d["imu_t"]):
        return None
    runs = stationary_runs(d)
    t = d["t"]
    sel = np.zeros(len(d["imu_t"]), bool)
    for a, b in runs:
        sel |= (d["imu_t"] >= t[a]) & (d["imu_t"] <= t[b])
    g = d["imu_gyro"][sel, 2]
    acc = d["imu_acc"][sel]
    bias_runs = [
        float(d["imu_gyro"][(d["imu_t"] >= t[a]) & (d["imu_t"] <= t[b]), 2].mean())
        for a, b in runs
    ]
    return {
        "gyro_z_bias_rad_s_per_run": bias_runs,
        "gyro_z_noise_rad_s": float(np.std(g - np.median(g))),
        "acc_xy_noise_m_s2": [float(x) for x in acc[:, :2].std(0)],
        "rate_hz": float(1 / np.median(np.diff(d["imu_t"]))),
    }


def gt_quality(d, gt, seq):
    """Jitter of the ground truth around a 1 s quadratic smoothing, per segment (no smoothing across gaps)."""
    gaps = np.flatnonzero(np.diff(gt[:, 0]) > 1.0)
    jp, jy = [], []
    for s_ in np.split(np.arange(len(gt)), gaps + 1):
        if len(s_) < 60:
            continue
        g = gt[s_]
        t = np.arange(g[0, 0], g[-1, 0], 0.05)
        P = np.c_[
            np.interp(t, g[:, 0], g[:, 1]),
            np.interp(t, g[:, 0], g[:, 2]),
            np.interp(t, g[:, 0], np.unwrap(g[:, 3])),
        ]
        jp.append(np.hypot(*(P[:, :2] - savgol_filter(P[:, :2], 21, 2, axis=0)).T))
        jy.append(P[:, 2] - savgol_filter(P[:, 2], 21, 2))
    jp, jy = np.concatenate(jp), np.concatenate(jy)
    q = {
        "pos_jitter_mm_rms": float(np.sqrt(np.mean(jp**2)) * 1e3),
        "pos_jitter_mm_p50_p99": [
            float(np.percentile(jp, 50) * 1e3),
            float(np.percentile(jp, 99) * 1e3),
        ],
        "yaw_jitter_deg_rms": float(np.degrees(np.sqrt(np.mean(jy**2)))),
        "yaw_jitter_deg_p50_p99": [
            float(np.degrees(np.percentile(np.abs(jy), 50))),
            float(np.degrees(np.percentile(np.abs(jy), 99))),
        ],
    }
    fit = seq / "floorplan_fit.json"
    if fit.exists():
        f = json.loads(fit.read_text())
        q.update(
            {
                k: f[k]
                for k in (
                    "dist_to_plan_median_m",
                    "frac_within_10cm",
                    "frac_within_30cm",
                )
            }
        )
    return q


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("real")
    ap.add_argument("sims", nargs="+")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rep = {}
    for name, p, real in [("real", Path(a.real), True)] + [
        (Path(s).name, Path(s), False) for s in a.sims
    ]:
        d, gt = load(p)
        r = {
            "sensor": sensor(d, gt, real),
            "motion": motion(gt),
            "odometry": odometry(d, gt, ["odom", "odom_imu"]),
        }
        if real:
            r["imu"] = imu_stats(d)
            r["ground_truth"] = gt_quality(d, gt, p)
        rep[name] = r
        print(name, "done", flush=True)
    (out / "realism.json").write_text(json.dumps(rep, indent=2))

    fig, axes = plt.subplots(1, 3, figsize=(16, 4.6), dpi=110)
    names = list(rep)
    ax = axes[0]
    for k, nm in enumerate(names):
        nz = rep[nm]["sensor"]["noise_vs_range_mm"]
        if nz:
            x = [np.sqrt(lo * hi) for lo, hi, *_ in nz]
            ax.plot(
                x,
                [m for _, _, m, *_ in nz],
                "o-",
                color=SERIES[k],
                lw=1.5,
                ms=4,
                label=nm,
            )
    ax.set_xscale("log")
    ax.set_xlabel("range (m)", fontsize=8, color=INK2)
    ax.set_ylabel("range noise, median std per beam (mm)", fontsize=8, color=INK2)
    ax.set_title("Range noise (stationary scans)", fontsize=9, color=INK, loc="left")
    ax = axes[1]
    for k, nm in enumerate(names):
        d, gt = load(
            Path(a.real)
            if nm == "real"
            else Path(next(s for s in a.sims if Path(s).name == nm))
        )
        rv = d["scans"][:: max(1, len(d["scans"]) // 400)].ravel()
        rv = rv[np.isfinite(rv)]
        ax.hist(
            rv,
            bins=np.linspace(0, 30, 61),
            density=True,
            histtype="step",
            color=SERIES[k],
            lw=1.5,
            label=nm,
        )
    ax.set_xlabel("range (m)", fontsize=8, color=INK2)
    ax.set_title(
        "Range distribution (valid returns)", fontsize=9, color=INK, loc="left"
    )
    ax = axes[2]
    for k, nm in enumerate(names):
        d, gt = load(
            Path(a.real)
            if nm == "real"
            else Path(next(s for s in a.sims if Path(s).name == nm))
        )
        t = np.arange(gt[0, 0], gt[-1, 0], 0.05)
        P, ok = gt_at(gt, t)
        v = np.hypot(*np.gradient(P[ok, :2], t[ok], axis=0).T)
        w = np.abs(np.gradient(P[ok, 2], t[ok]))
        ax.scatter(v[::5], w[::5], s=3, color=SERIES[k], alpha=0.4, lw=0, label=nm)
    ax.set_xlabel("speed (m/s)", fontsize=8, color=INK2)
    ax.set_ylabel("|yaw rate| (rad/s)", fontsize=8, color=INK2)
    ax.set_title("Motion (ground truth)", fontsize=9, color=INK, loc="left")
    for ax in axes:
        ax.legend(fontsize=7, frameon=False)
        ax.grid(True, color=GRID, lw=0.6)
        ax.tick_params(colors=INK2, labelsize=7)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
    fig.tight_layout()
    fig.savefig(out / "realism.png")
    print(json.dumps(rep, indent=1))


if __name__ == "__main__":
    main()
