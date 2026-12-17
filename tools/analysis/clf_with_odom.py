"""A CARMEN log with its odometry replaced by a trajectory (e.g. a front end's scan-matched poses): every FLASER's
laser and odometry pose, and every ODOM's pose (the trajectory at the nearest scan time). For comparing with results
that used scan matching as a preprocessing step for the odometry (Kuemmerle et al. 2009, Table 1, footnote 1).

    clf_with_odom.py <in.clf> <traj.tum> <out.clf>
"""
import math
import sys

import numpy as np

src, tum, out = sys.argv[1:4]
T = np.loadtxt(tum, ndmin=2)
tt = T[:, 0]
th = 2 * np.arctan2(T[:, 6], T[:, 7])


def pose(t):
    k = int(np.argmin(np.abs(tt - t)))
    return T[k, 1], T[k, 2], th[k]


with open(src) as fi, open(out, "w") as fo:
    for line in fi:
        f = line.split()
        if f and f[0] == "FLASER":
            n = int(f[1]); x = f[2 + n:]
            px, py, pt = pose(float(x[6]))
            x[0:6] = [f"{px:.6f}", f"{py:.6f}", f"{pt:.6f}"] * 2
            fo.write(" ".join(f[:2 + n] + x) + "\n")
        elif f and f[0] == "ODOM":
            px, py, pt = pose(float(f[7]))
            f[1:4] = [f"{px:.6f}", f"{py:.6f}", f"{pt:.6f}"]
            fo.write(" ".join(f) + "\n")
        else:
            fo.write(line)
print("wrote", out)
