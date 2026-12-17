"""GMapping's best path (gfs2log output: ROBOTLASER1 lines, the best particle's laser pose at each filter update) as a TUM
trajectory at every scan of the CARMEN log: between updates the pose follows the odometry from the latest update.

    gmap2tum.py <log.clf> <best.log> <out.tum>
"""
import math
import sys

import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def comp(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


clf, best, out = sys.argv[1:4]
scans = []  # (time, laser odometry pose)
for line in open(clf):
    f = line.split()
    if f and f[0] == "FLASER":
        n = int(f[1]); x = f[2 + n:]
        scans.append((float(x[6]), (float(x[0]), float(x[1]), float(x[2]))))
upd = []  # (time, corrected laser pose)
for line in open(best):
    f = line.split()
    if f and f[0] == "ROBOTLASER1":
        n = int(f[8]); m = int(f[9 + n]); x = f[10 + n + m:]
        upd.append((float(x[11]), (float(x[0]), float(x[1]), float(x[2]))))
st = np.array([s[0] for s in scans]); ut = np.array([u[0] for u in upd])
odo = {t: p for t, p in scans}
with open(out, "w") as fo:
    for t, o in scans:
        k = int(np.searchsorted(ut, t + 1e-6)) - 1
        if k < 0:
            continue
        tk, Pk = upd[k]
        j = int(np.argmin(np.abs(st - tk)))  # the scan of that update: its odometry
        P = comp(Pk, comp(inv(scans[j][1]), o))
        fo.write(f"{t:.6f} {P[0]:.9f} {P[1]:.9f} 0 0 0 {math.sin(P[2] / 2):.12f} {math.cos(P[2] / 2):.12f}\n")
print(f"{len(upd)} updates, {len(scans)} scans -> {out}")
