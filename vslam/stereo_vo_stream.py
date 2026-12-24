#!/usr/bin/env python3
"""The cookbook's stereo odometry as a live front end: python stereo_vo_stream.py REC.cam [--gyro] [--speed 1]  (README.md: REC.json, the stream)"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "docs" / "cookbook" / "code")]
import ch31_stereo_vo as vo  # noqa: E402
import vso  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

a = argparse.ArgumentParser(description=__doc__)
a.add_argument("rec", type=Path), a.add_argument("--gyro", action="store_true"), a.add_argument("--speed", type=float, default=1.0)
a = a.parse_args()
info = json.loads(a.rec.with_suffix(".json").read_text())
cam = vo.Stereo(a.rec.parent / info["calib"], info.get("fix_deg", (0, 0, 0)))
out = vso.Writer("stereo odometry" + (" + gyro" if a.gyro else ""), cam=0)
clock, busy = vso.Clock(a.speed), []


def frames():
    for f in vo.records(a.rec):
        if not clock.wait(f[0]):
            return
        busy.append(time.perf_counter())
        yield f


n = lost = keys = made = 0
for t, T, ok, p, age, X in vo.odometry(cam, frames(), a.gyro):
    ms = 1e3 * (time.perf_counter() - busy[-1])
    B = T @ cam.T_ci  # the camera's IMU in the world (world: the first camera)
    out.frame(t, B[:3, 3], Rotation.from_matrix(B[:3, :3]).as_quat(), ok, ms, np.c_[p, age])
    if X is not None:
        keys += 1
        out.points(t, X, made + np.arange(len(X)))
        made += len(X)
    n, lost = n + 1, lost + (not ok)
out.end(frames=n, lost=lost, keyframes=keys, stopped=clock.stopped)
