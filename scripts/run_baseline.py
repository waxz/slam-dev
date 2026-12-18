"""Score wheel-only and IMU+encoder odometry against ground truth per stress."""

import tempfile
from pathlib import Path

from evaluate import evaluate
from sim_generate import simulate, write_tum

if __name__ == "__main__":
    print(f"{'stress':<10}{'odometry':<14}{'ATE(se3)':>9}{'RPE %':>8}{'yaw°/5m':>9}")
    for s in ("", "slip"):
        ts, gt, od, _, _, _, od2 = simulate(240.0, 0.1, [s], seed=0)
        for name, o in (("wheel", od), ("imu+encoder", od2)):
            with tempfile.TemporaryDirectory() as d:
                write_tum(Path(d) / "g", ts, gt)
                write_tum(Path(d) / "e", ts, o)
                r = evaluate(Path(d) / "e", Path(d) / "g")
            print(
                f"{s or 'none':<10}{name:<14}{r['ate_rmse']:>9.2f}"
                f"{r['rpe_pct']:>8.2f}{r['rpe_yaw_deg']:>9.2f}"
            )
