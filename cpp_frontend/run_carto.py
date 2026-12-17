"""Run Cartographer 2D without ROS (carto_offline) on simulated sequences and score it.

    python3 run_carto.py <data_dir> <L1,L2,...> [--tag name] [--key odom_imu] [--no-report]

Settings come from carto.lua and the same environment switches as cartographer/run_offline.sh
(CARTO_ODOM=1, CARTO_IMU, CARTO_NOLOOP, CARTO_CSM, CARTO_SET, IMU_BIAS=0.01 by default here).
Scores the local SLAM poses (callback) and the optimised node poses with run_cpp.score.
"""

import json
import os
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run_cpp import beam_time, odom_relative, report_or_score  # noqa: E402

BIN = HERE / "build_carto" / "carto_offline"


def per_scan_imu(d) -> np.ndarray:
    """(n, 3) gyro z, acc x, acc y per scan. Real data (imu_t, 100 Hz): mean over each scan interval, with the gyro
    bias estimated from the sensor data alone (the mean gyro while odometry shows the robot still in the first 3 s),
    the way a robot calibrates at start-up. Simulated data carries ``imu`` already."""
    if "imu_t" not in d and "imu" not in d:  # no IMU at all (e.g. the classic CARMEN logs): run with CARTO_IMU=0
        return np.zeros((len(d["t"]), 3))
    if "imu_t" not in d:
        return np.asarray(d["imu"], float)
    t, it, g, a = d["t"], d["imu_t"], d["imu_gyro"][:, 2], d["imu_acc"]
    od = d["odom"]
    still = np.hypot(*(od[:, :2] - od[0, :2]).T) < 1e-3
    t_still = t[still & (t < t[0] + 3.0)]
    bias = float(g[(it >= t[0]) & (it <= t_still[-1])].mean()) if len(t_still) > 5 else 0.0
    k = np.clip(np.searchsorted(t, it) - 1, 0, len(t) - 1)  # IMU sample -> scan interval
    cnt = np.maximum(np.bincount(k, minlength=len(t)), 1)
    out = np.c_[
        np.bincount(k, g, minlength=len(t)) / cnt - bias,
        np.bincount(k, a[:, 0], minlength=len(t)) / cnt,
        np.bincount(k, a[:, 1], minlength=len(t)) / cnt,
    ]
    empty = np.bincount(k, minlength=len(t)) == 0
    out[empty, 0] = 0.0
    return out


def export(sim: Path, key: str) -> Path:
    """Cartographer input: sensor data only (scans, timestamps, odometry, IMU). Ground truth is not written."""
    out = sim / f"carto_{key}_bt.bin"
    if out.exists() and out.stat().st_mtime > (sim / "data.npz").stat().st_mtime:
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
        per_scan_imu(d).astype("<f8").tofile(f)
    return out


def main():
    args = sys.argv[1:]
    report = "--no-report" not in args
    args = [a for a in args if a != "--no-report"]
    opt = {"--tag": "", "--key": "odom_imu"}
    for k in list(opt):
        if k in args:
            i = args.index(k)
            opt[k] = args[i + 1]
            del args[i : i + 2]
    base, levels = Path(args[0]), args[1].split(",")
    env = dict(os.environ)
    env.setdefault("CARTO_ODOM", "1")
    for L in levels:
        sim = base / f"nz_{L}" if (base / f"nz_{L}").exists() else base / L
        real = "imu_t" in np.load(sim / "data.npz").files
        # simulated gyro bias is known (0.01 rad/s, removed as with the ROS bags); real data: estimated in export
        env["IMU_BIAS"] = os.environ.get("IMU_BIAS", "0" if real else "0.01")
        b = export(sim, opt["--key"])
        pre = base / f"carto_{L}{opt['--tag']}"
        r = subprocess.run(
            [
                "micromamba",
                "run",
                "-n",
                "carto",
                str(BIN),
                str(b),
                str(pre),
                str(HERE),
                "carto.lua",
            ],
            capture_output=True,
            text=True,
            env=env,
        )
        if r.returncode != 0:
            print(L, "failed", r.stderr[-2000:])
            continue
        info = json.loads(re.findall(r"\{\"scans\".*\}", r.stdout)[-1])
        info["feed_ms_per_scan"] = round(1e3 * info.pop("feed_s") / info["scans"], 2)
        info.pop("scan_call_ms")
        for part in ("local", "global"):
            tum = Path(f"{pre}_{part}.tum")
            s = report_or_score(sim, tum, base / "reports" / tum.stem, report)
            print(
                L,
                opt["--tag"] or "default",
                part,
                json.dumps({**s, **info}),
                flush=True,
            )


if __name__ == "__main__":
    main()
