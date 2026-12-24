#!/usr/bin/env python3
"""score.py REC.cam PREFIX [PREFIX ...]: runs of `vslam` (PREFIX.live.txt, .final.txt) against the ground truth of REC.json.

ATE after a rigid alignment without scale, every frame counted; the error inside 10 m pieces; the scale a free alignment would choose (1: distances are right)."""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "lio" / "tools"))
import ate  # noqa: E402


def score(rec, path):
    d = json.loads(Path(rec).with_suffix(".json").read_text())
    g = ate.load((Path(rec).parent / d["gt"]))
    A = np.loadtxt(path, ndmin=2)
    Tib = np.linalg.inv(np.reshape(d["T_base_imu"], (4, 4)))
    T = np.repeat(np.eye(4)[None], len(A), 0)
    for i, a in enumerate(A):
        T[i, :3, :3], T[i, :3, 3] = ate.quat_R(a[4:8]), a[1:4]
    X, t = (T @ Tib)[:, :3, 3], A[:, 0] - d.get("gt_shift", 0.0)
    m = (t > g[0][0]) & (t < g[0][-1])
    X, Y = X[m], np.stack([np.interp(t[m], g[0], g[1][:, i, 3]) for i in range(3)], 1)
    R, c = ate.umeyama(X, Y)[:2]
    e = np.linalg.norm(X @ R.T + c - Y, axis=1)
    x, y = X - X.mean(0), Y - Y.mean(0)
    U, S, V = np.linalg.svd(y.T @ x)
    s = (S * [1, 1, np.sign(np.linalg.det(U @ V))]).sum() / (x**2).sum()
    k = max(1, round(0.33 / np.median(np.diff(t))))
    a, b = X[::k], Y[::k]
    L, q = np.r_[0, np.cumsum(np.linalg.norm(np.diff(b, axis=0), axis=1))], []
    for i in range(0, len(L), 5):
        j = np.searchsorted(L, L[i] + 10)
        if j < len(L) and j - i > 5:
            R2, c2 = ate.umeyama(a[i:j + 1], b[i:j + 1])[:2]
            q.append(np.sqrt((np.linalg.norm(a[i:j + 1] @ R2.T + c2 - b[i:j + 1], axis=1) ** 2).mean()))
    return {"ate": float(np.sqrt((e**2).mean())), "max": float(e.max()), "scale": float(s), "in10m": float(np.median(q)) if q else np.nan, "path": float(L[-1])}


if __name__ == "__main__":
    for p in sys.argv[2:]:
        for kind in ("live", "final"):
            f = Path(f"{p}.{kind}.txt")
            if f.exists():
                r = score(sys.argv[1], f)
                print(f"{Path(p).name:28s} {kind:5s} ATE {r['ate']:.3f} m, max {r['max']:.2f}; in 10 m pieces {100 * r['in10m']:.1f} cm; scale {r['scale']:.3f}; path {r['path']:.0f} m")
