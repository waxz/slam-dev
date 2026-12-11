"""Sanity check of the pipeline: score wheel dead-reckoning against ground truth for
every stress condition. Any real framework's TUM output plugs into evaluate.py the
same way (``evaluate.py est.tum gt.tum``)."""

import tempfile
from pathlib import Path

from evaluate import evaluate
from sim_generate import simulate, write_tum

if __name__ == "__main__":
    print(f"{'stress':<10}{'ATE(se3)':>10}{'ATE(1st)':>10}{'RPE %':>8}{'yaw°/5m':>9}")
    for s in ("", "slip", "dropout", "corridor", "dynamic"):
        ts, gt, od, *_ = simulate(240.0, 0.1, [s], seed=0)
        with tempfile.TemporaryDirectory() as d:
            write_tum(Path(d) / "g", ts, gt)
            write_tum(Path(d) / "e", ts, od)
            r = evaluate(Path(d) / "e", Path(d) / "g")
        print(
            f"{s or 'none':<10}{r['ate_rmse']:>10.2f}{r['ate_first_aligned_rmse']:>10.2f}"
            f"{r['rpe_pct']:>8.2f}{r['rpe_yaw_deg']:>9.2f}"
        )
