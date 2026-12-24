#!/usr/bin/env python3
"""NAME.json for a camera recording (../README.md), with the cameras written out so that C++ needs no Kalibr reader:

    python make_json.py REC.cam --calib camchain-imucam.yaml [--fix RX RY RZ] [--gt GT] [--gt-shift S] [--T-base-imu 16 numbers] [--orbslam3 SETTINGS]

--fix: a correction (degrees) of the rotation between the cameras: T_cam1_cam0 <- Exp(fix) T_cam1_cam0. Other fields of an existing file are kept."""
import argparse
import json
import os
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
a.add_argument("rec", type=Path), a.add_argument("--calib", type=Path), a.add_argument("--fix", type=float, nargs=3), a.add_argument("--gt"), a.add_argument("--gt-shift", type=float)
a.add_argument("--T-base-imu", type=float, nargs=16), a.add_argument("--orbslam3")
a = a.parse_args()
p = a.rec.with_suffix(".json")
d = json.loads(p.read_text()) if p.exists() else {}
if a.calib:
    d["calib"] = os.path.relpath(a.calib, p.parent)
for k, v in (("fix_deg", a.fix), ("gt", a.gt), ("gt_shift", a.gt_shift), ("T_base_imu", a.T_base_imu), ("orbslam3", a.orbslam3)):
    if v is not None:
        d[k] = v
C = yaml.safe_load((p.parent / d["calib"]).read_text())
c = [C["cam0"], C["cam1"]]
for q in c:
    assert q["camera_model"] == "pinhole" and q["distortion_model"] == "equidistant", "only Kalibr's pinhole-equi (Kannala-Brandt) so far"
T10 = np.array(c[1]["T_cn_cnm1"], float)
T10[:3, :3] = Rotation.from_rotvec(np.radians(d.get("fix_deg", (0, 0, 0)))).as_matrix() @ T10[:3, :3]
d["cams"] = [{"K": q["intrinsics"], "D": q["distortion_coeffs"], "size": q["resolution"]} for q in c]
d["T_cam1_cam0"], d["T_cam0_imu"] = T10.ravel().tolist(), np.array(c[0]["T_cam_imu"], float).ravel().tolist()
d["t_imu_minus_cam"] = float(c[0].get("timeshift_cam_imu", 0.0))
p.write_text(json.dumps(d, indent=1))
print(p, "baseline %.4f m" % np.linalg.norm(T10[:3, 3]))
