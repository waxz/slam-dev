"""ATE with first-pose alignment and with best rigid (SE(2)) alignment, same code for every trajectory."""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from evaluate import load_tum
from map_metrics import first_pose_align

S = Path("/tmp/claude-0/s/840028564401/scratchpad/dx")


def rigid(a, b):
    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    r = vt.T @ u.T
    if np.linalg.det(r) < 0:
        vt[-1] *= -1
        r = vt.T @ u.T
    return r, cb - r @ ca


def ates(est_tum, gt_tum):
    gt, e = load_tum(gt_tum), load_tum(est_tum)
    e = first_pose_align(e, gt)
    i = np.clip(np.searchsorted(gt[:, 0], e[:, 0]), 0, len(gt) - 1)
    a, b = e[:, 1:3], gt[i, 1:3]
    first = np.sqrt(np.mean(np.sum((a - b) ** 2, 1)))
    r, t = rigid(a, b)
    best = np.sqrt(np.mean(np.sum(((a @ r.T + t) - b) ** 2, 1)))
    return first, best, float(np.degrees(np.arctan2(r[1, 0], r[0, 0])))


if __name__ == "__main__":
    for name in sys.argv[1:]:
        L = name.split("@")[1]
        f, b, rot = ates(S / name.split("@")[0], S / f"nz_{L}/gt.tum")
        print(
            f"{name:32s} first-pose-aligned {f * 100:6.2f} cm | best rigid {b * 100:6.2f} cm | frame rotation {rot:6.3f} deg"
        )
