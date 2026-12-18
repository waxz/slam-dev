"""The simulator (scripts/sim2d.py) and wall extraction (scripts/walls.py): a small room driven around, its walls
extracted from the true poses must match the floor plan."""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ENV = {"name": "box", "walls": [[0, 0, 10, 0], [10, 0, 10, 6], [10, 6, 0, 6], [0, 6, 0, 0], [5, 0, 5, 2.5]],
       "obstacles": [], "route": [[1.5, 1.5], [8.5, 1.5], [8.5, 4.5], [1.5, 4.5], [1.5, 1.5]], "laps": 1}


def test_sim_then_walls(tmp_path):
    (tmp_path / "env.json").write_text(json.dumps(ENV))
    sim = tmp_path / "sim"
    r = subprocess.run([sys.executable, str(ROOT / "scripts/sim2d.py"), str(tmp_path / "env.json"), str(sim),
                        "--set", "lidar.beams=181", "lidar.rate_hz=5"], capture_output=True, text=True, check=True)
    meta = json.loads(r.stdout)
    assert meta["scans"] > 50 and (sim / "gt.tum").exists() and (sim / "scans_odom_imu_bt.bin").exists()
    gt = np.loadtxt(sim / "gt.tum")
    assert np.allclose(gt[0, 1:3], [1.5, 1.5], atol=1e-6)  # the route's start
    out = tmp_path / "walls"
    r = subprocess.run([sys.executable, str(ROOT / "scripts/walls.py"), str(sim / "scans_odom_imu_bt.bin"), str(sim / "gt.tum"),
                        str(out), "--env", str(tmp_path / "env.json"), "--gt", str(sim / "gt.tum")],
                       capture_output=True, text=True, check=True)
    m = json.loads(r.stdout)
    assert m["coverage_pct"] > 80 and m["precision_pct"] > 90 and m["spurious_pct"] < 5
    assert m["offset_cm_mean"] < 2.0 and m["angle_err_deg_mean"] < 0.5
    assert (out / "walls.dxf").read_text().count("LINE") == m["segments"]


ROUND = {"name": "round", "walls": [[3.2, -0.6, 6, -0.6], [3.2, 0.6, 6, 0.6], [6, -0.6, 6, 0.6]],
         "arcs": [[0, 0, 3.25, 11, 349]],  # a round room (radius 3.25 m) with a door onto a short corridor
         "obstacles": [], "route": [[5.5, 0], [-1.5, 0], [0, 1.5], [1.5, 0], [0, -1.5], [-1.5, 0], [5.5, 0]], "laps": 1}


def test_arcs_from_the_field(tmp_path):
    (tmp_path / "env.json").write_text(json.dumps(ROUND))
    sim = tmp_path / "sim"
    subprocess.run([sys.executable, str(ROOT / "scripts/sim2d.py"), str(tmp_path / "env.json"), str(sim),
                    "--set", "lidar.beams=361", "lidar.rate_hz=5"], capture_output=True, text=True, check=True)
    out = tmp_path / "walls"
    r = subprocess.run([sys.executable, str(ROOT / "scripts/walls.py"), str(sim / "scans_odom_imu_bt.bin"), str(sim / "gt.tum"),
                        str(out), "--env", str(tmp_path / "env.json"), "--gt", str(sim / "gt.tum"), "--mode", "field"],
                       capture_output=True, text=True, check=True)
    m = json.loads(r.stdout)
    assert m["arcs"] >= 1 and m["arc_centre_err_cm"] < 1.0 and m["arc_radius_err_cm"] < 1.0
    assert m["coverage_pct"] > 85 and m["spurious_pct"] < 5
    assert "ARC" in (out / "walls.dxf").read_text()
