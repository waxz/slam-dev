"""Relation-based SLAM error (Kuemmerle et al., "On measuring the accuracy of SLAM algorithms", Auton. Robots 2009)
for the classic 2-D logs (freiburg_reader.py).

    python3 eval_relations.py <dataset.relations> est.tum:label [...] [--tol 0.002]

Each relation gives the true relative pose (x y z roll pitch yaw) between the laser poses at two stamps. For an
estimate, the relative pose between its poses at those stamps (matched to the nearest estimate stamp within --tol s)
is compared: e = rel_est (-) rel_true. Reported as in the paper: translational error |e_xy| (m) mean +- std (also of
the squared error), rotational error |e_yaw| (deg) mean +- std. Relations whose stamps are not in the estimate are
skipped and counted. Only relative poses are used, so the start pose and global frame do not matter.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def rel(P, i, j):
    c, s = np.cos(P[i, 2]), np.sin(P[i, 2])
    dx, dy = P[j, 0] - P[i, 0], P[j, 1] - P[i, 1]
    return np.c_[c * dx + s * dy, -s * dx + c * dy, wrap(P[j, 2] - P[i, 2])]


def relations_file(seq_dir, raw):
    """The relations to score a sequence with: its own (a rebuilt clock, freiburg_reader.py --relations) or `raw`."""
    own = Path(seq_dir) / "relations"
    return own if own.exists() else Path(raw)


def score(relfile, est, tol=0.002):
    R = np.loadtxt(relfile, ndmin=2)
    te, E = load_tum(est)

    def idx(tq):
        k = np.clip(np.searchsorted(te, tq), 1, len(te) - 1)
        k = np.where(np.abs(te[k - 1] - tq) < np.abs(te[k] - tq), k - 1, k)
        return k, np.abs(te[k] - tq) <= tol

    i, oki = idx(R[:, 0])
    j, okj = idx(R[:, 1])
    ok = oki & okj
    r_est = rel(E, i[ok], j[ok])
    g = R[ok]
    # e = rel_true^-1 * rel_est
    c, s = np.cos(g[:, 7]), np.sin(g[:, 7])
    dx, dy = r_est[:, 0] - g[:, 2], r_est[:, 1] - g[:, 3]
    ex, ey = c * dx + s * dy, -s * dx + c * dy
    et = np.hypot(ex, ey)
    er = np.abs(np.degrees(wrap(r_est[:, 2] - g[:, 7])))
    return {"relations": len(R), "used": int(ok.sum()),
            "trans_m_mean_std": [float(et.mean()), float(et.std())],
            "trans_sq_m2_mean_std": [float((et**2).mean()), float((et**2).std())],
            "rot_deg_mean_std": [float(er.mean()), float(er.std())],
            "trans_m_max": float(et.max()), "rot_deg_max": float(er.max())}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("relations")
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--tol", type=float, default=0.002)
    a = ap.parse_args()
    for r in a.runs:
        f, lab = [*r.split(":", 1), r][:2]
        s = score(a.relations, f, a.tol)
        print(f"{lab:34s} trans {s['trans_m_mean_std'][0]:.3f} +- {s['trans_m_mean_std'][1]:.3f} m | rot "
              f"{s['rot_deg_mean_std'][0]:.2f} +- {s['rot_deg_mean_std'][1]:.2f} deg | max {s['trans_m_max']:.2f} m "
              f"{s['rot_deg_max']:.1f} deg | used {s['used']}/{s['relations']}", flush=True)
        print(json.dumps({lab: s}))


if __name__ == "__main__":
    main()
