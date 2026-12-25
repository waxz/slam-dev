"""Runs every self-contained demo; each one asserts its own result."""
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).parent
bad = []
for f in ("lie", "ch03_filters", "ch04_least_squares", "ch07_icp", "ch09_posegraph", "ch12_imu", "ch15_camera", "ch17_direct", "ch21_splat", "ch22_robust", "ch29_metrics", "ch31_stereo_calib", "ch33_realtime"):
    print(f"--- {f}.py", flush=True)
    if subprocess.run([sys.executable, str(HERE / f"{f}.py")], cwd=HERE).returncode:
        bad.append(f)
sys.exit("failed: " + ", ".join(bad) if bad else 0)
