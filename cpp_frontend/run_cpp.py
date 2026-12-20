"""Export a simulated sequence to the C++ front end's binary format, run it, score it.

    python3 run_cpp.py <data_dir> <L1,L2,...> [--tag name] [--no-report] [-- extra ct_frontend options]

After each run, analyze_run.py writes the grid map and the trajectory error analysis to
<data_dir>/reports/<run name>/ (report.png, grid.png, errors.csv, summary.json).

Scores with the same code as the Python pipelines: ``ate_compare.ates`` (first-pose and
best-rigid ATE, frame rotation) and ``map_metrics.evaluate_map`` (wall thickness, ghost).
"""

import json
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "scripts"))
from ate_compare import ates  # noqa: E402
from map_metrics import evaluate_map  # noqa: E402

BIN = HERE / "build" / "ct_frontend"


def odom_relative(od: np.ndarray) -> np.ndarray:
    """Odometry re-expressed relative to its first reading. The simulator starts its odometry at the true
    start pose; a SLAM front end must not see that, so every front end starts from the zero pose."""
    c, s = np.cos(od[0, 2]), np.sin(od[0, 2])
    dx, dy = od[:, 0] - od[0, 0], od[:, 1] - od[0, 1]
    th = (od[:, 2] - od[0, 2] + np.pi) % (2 * np.pi) - np.pi
    return np.c_[c * dx + s * dy, -s * dx + c * dy, th]


def beam_time(d) -> np.ndarray:
    """Time of each beam after the scan stamp; the old simulator sweeps over the whole period."""
    if "beam_time" in d:
        return np.asarray(d["beam_time"], float)
    n = d["scans"].shape[1]
    return np.arange(n) / n * float(d["scan_period"])


def export(sim: Path, key: str = "odom_imu", imu: bool = False, stream_from_scans: bool = False,
           out: Path | None = None) -> Path:
    """Front-end input: sensor data only (scans, timestamps, odometry). Ground truth is not written.

    imu                the gyro as an IMU1 block (when data.npz has imu_t, imu_gyro): odometry.hpp fuses it into the
                       odometry stream's increments (ct_frontend --no-odom-gyro: not)
    stream_from_scans  without an odometry stream in data.npz, the per-scan odometry (`key`) is written as the ODS1
                       stream (stamped at the scans), so the stream model and the gyro apply (Stata: its odometry is
                       already interpolated at the scan stamps)
    out                the file to write (default <sim>/scans_<key>_bt.bin, reused while newer than data.npz)"""
    explicit = out is not None
    out = Path(out) if explicit else sim / f"scans_{key}_bt.bin"
    if not explicit and out.exists() and out.stat().st_mtime > (sim / "data.npz").stat().st_mtime:
        return out
    d = np.load(sim / "data.npz")
    n, nb = d["scans"].shape
    with open(out, "wb") as f:
        np.array([n, nb], "<i4").tofile(f)
        np.array([float(d["scan_period"])], "<f8").tofile(f)
        d["t"].astype("<f8").tofile(f)
        d["angles"].astype("<f8").tofile(f)
        beam_time(d).astype("<f8").tofile(f)
        d["scans"].astype("<f4").tofile(f)
        odom_relative(d[key]).astype("<f8").tofile(f)
        if stream_from_scans and ("odom_stream_t" not in d or len(d["odom_stream_t"]) < 2):
            write_odom_stream(f, {"odom_stream_t": d["t"], "odom_stream": d[key]})
        else:
            write_odom_stream(f, d)
        if imu:
            write_imu(f, d)
    return out


def write_imu(f, d) -> None:
    """The optional IMU1 block: the gyro's yaw rate (rad/s) with its stamps, rotated by the mounting rotation
    (body_R_imu) when data.npz has one. odometry.hpp checks the sign against the wheels (Stata's tf has it wrong)."""
    if "imu_t" not in d or "imu_gyro" not in d or len(d["imu_t"]) < 2:
        return
    g = np.asarray(d["imu_gyro"], float)
    R = np.asarray(d["body_R_imu"], float) if "body_R_imu" in d else np.eye(3)
    wz = (g @ R.T)[:, 2]
    ts = np.asarray(d["imu_t"], float)
    o = np.argsort(ts, kind="stable")
    f.write(b"IMU1")
    np.array([len(ts), 0], "<i4").tofile(f)
    ts[o].astype("<f8").tofile(f)
    wz[o].astype("<f8").tofile(f)


def write_odom_stream(f, d) -> None:
    """The optional ODS1 block: every odometry message with its own stamp (``odom_stream_t`` (m,), ``odom_stream``
    (m, 3) laser pose, optional ``odom_stream_cov`` (m, 6): motion since the previous message, body frame, xx xy xt
    yy yt tt). The front end then builds each scan's odometry at run time (interpolated at the scan stamp + an online
    time offset) with a covariance, instead of using the per-scan odometry above."""
    if "odom_stream_t" not in d or len(d["odom_stream_t"]) < 2:
        return
    ts, P = np.asarray(d["odom_stream_t"], float), np.asarray(d["odom_stream"], float)
    o = np.argsort(ts, kind="stable")
    ts, P = ts[o], odom_relative(P[o])
    cov = np.asarray(d["odom_stream_cov"], float)[o] if "odom_stream_cov" in d else None
    f.write(b"ODS1")
    np.array([len(ts), cov is not None], "<i4").tofile(f)
    ts.astype("<f8").tofile(f)
    P.astype("<f8").tofile(f)
    if cov is not None:
        cov.astype("<f8").tofile(f)


def score(sim: Path, tum: Path) -> dict:
    first, rigid, rot = ates(tum, sim / "gt.tum")
    m = evaluate_map(sim, tum, deskew=True, stride=5)
    return {
        "ate_first_cm": round(first * 100, 2),
        "ate_rigid_cm": round(rigid * 100, 2),
        "rot_deg": round(rot, 3),
        "thickness": round(float(m["thickness_med"]), 3),
        "ghost_pct": round(100 * float(m["ghost_frac"]), 2),
    }


def report_or_score(sim: Path, tum: Path, out: Path, report: bool) -> dict:
    """Scores; with ``report`` also the grid map and error analysis (analyze_run) in ``out``."""
    if not report:
        return score(sim, tum)
    from analyze_run import analyze

    a = analyze(sim, tum, out, tum.stem)
    keys = (
        "ate_first_cm",
        "ate_rigid_cm",
        "rot_deg",
        "thickness",
        "ghost_pct",
        "err_max_cm",
        "rpe1s_t_mean_cm",
        "grid_precision",
        "grid_recall",
    )
    return {k: a[k] for k in keys} | {"report": str(out / "report.png")}


def main():
    args = sys.argv[1:]
    extra = args[args.index("--") + 1 :] if "--" in args else []
    args = args[: args.index("--")] if "--" in args else args
    report = "--no-report" not in args
    args = [a for a in args if a != "--no-report"]
    tag = ""
    if "--tag" in args:
        k = args.index("--tag")
        tag = args[k + 1]
        del args[k : k + 2]
    base, levels = Path(args[0]), args[1].split(",")
    for L in levels:
        sim = base / f"nz_{L}" if (base / f"nz_{L}").exists() else base / L
        b = export(sim)
        tum = base / f"cpp_{L}{tag}.tum"
        r = subprocess.run(
            [str(BIN), str(b), str(tum), *extra],
            capture_output=True,
            text=True,
            check=True,
        )
        info = json.loads(r.stdout.strip().splitlines()[-1])
        s = report_or_score(sim, tum, base / "reports" / tum.stem, report)
        print(L, tag or "default", json.dumps({**s, **info}), flush=True)


if __name__ == "__main__":
    main()
