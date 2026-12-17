"""Odometry stalls repaired: a run of frozen odometry readings (no motion) followed by a catch-up step has the
catch-up's motion spread over the stalled scans by time, as the robot moved. Writes the front end's input."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, "cpp_frontend")
from run_cpp import beam_time, odom_relative  # noqa: E402

src, out = Path(sys.argv[1]), Path(sys.argv[2])
d = dict(np.load(src / "data.npz"))
key = "odom_imu"
od = d[key].astype(float).copy()
th = np.unwrap(od[:, 2])
t = d["t"]
step = np.hypot(*np.diff(od[:, :2], axis=0).T) + np.abs(np.diff(th))
frozen = step < 1e-9
fixed, k = 0, 0
while k < len(frozen):
    if not frozen[k]:
        k += 1
        continue
    a = k                      # od[a] is the last good reading before the stall
    while k < len(frozen) and frozen[k]:
        k += 1
    b = k + 1                  # od[b]: the catch-up reading
    if b >= len(od) or b - a < 3:
        continue
    w = (t[a:b + 1] - t[a]) / (t[b] - t[a])
    od[a:b + 1, 0] = od[a, 0] + w * (od[b, 0] - od[a, 0])
    od[a:b + 1, 1] = od[a, 1] + w * (od[b, 1] - od[a, 1])
    th[a:b + 1] = th[a] + w * (th[b] - th[a])
    fixed += 1
od[:, 2] = th
print(f"{src.name}: {fixed} stalls repaired (odometry key {key})")
n, nb = d["scans"].shape
with open(out, "wb") as f:
    np.array([n, nb], "<i4").tofile(f)
    np.array([float(d["scan_period"])], "<f8").tofile(f)
    d["t"].astype("<f8").tofile(f)
    d["angles"].astype("<f8").tofile(f)
    beam_time(d).astype("<f8").tofile(f)
    d["scans"].astype("<f4").tofile(f)
    odom_relative(od).astype("<f8").tofile(f)
