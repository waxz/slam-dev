"""Odometry-to-scan time synchronisation, checked against lidar odometry.

    python3 odom_sync.py <log.clf> <lidar.tum> <lidar.diag> [--out sync.json]

A scan's odometry must be the robot's pose AT THE SCAN STAMP. Logs do not always give that: a CARMEN FLASER line
carries the last ODOM pose received before the scan (sample-and-hold), up to the odometry period old (aces: 80 ms
typical, 2.9 s across a log gap), or a pose from after the scan (mit-killian: 0.6 s ahead). This tool

  1. reads the stamped odometry stream (CARMEN ODOM lines) and the scan stamps;
  2. estimates the odometry-to-scan time offset tau: the shift for which the odometry, interpolated at
     (scan stamp + tau), best matches the lidar odometry's heading increments (trusted increments only: both scans
     registered, no fallback, well conditioned). The lidar odometry is ct_frontend --no-odom --diag: noisy scan by
     scan, but unbiased in time, so it fixes tau statistically;
  3. scores three odometry sources against the lidar (embedded, interpolated at t, interpolated at t + tau) and picks
     the best (a bursty odometry stream, as intel's, can make interpolation worse than the embedded pose);
  4. lists the scans whose odometry is bridged across a gap in the stream (interval > max(0.5 s, 3 x median)).

The result (JSON) is read by freiburg_reader.py --sync. The heading-increment residual is the measure because the
lidar's translation is degenerate in corridors (along the corridor axis), its rotation is not.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def read_clf_streams(path):
    """(scan stamps, embedded laser poses, the ODOM stream (t, x, y, th) sorted by stamp, laser offset in the robot frame)."""
    O, S = [], []
    n0 = None
    with open(path, errors="replace") as f:
        for line in f:
            p = line.split()
            if not p:
                continue
            if p[0] == "ODOM":
                O.append((float(p[-3]), float(p[1]), float(p[2]), float(p[3])))
            elif p[0] == "FLASER":
                n = int(p[1])
                n0 = n if n0 is None else n0
                if n != n0:
                    continue
                S.append((float(p[-3]), *map(float, p[n + 2 : n + 8])))
    S = np.array(S)
    S = S[np.argsort(S[:, 0], kind="stable")]
    S = S[np.r_[True, np.diff(S[:, 0]) > 1e-6]]  # as freiburg_reader.read_clf
    O = np.array(O) if O else np.zeros((0, 4))
    O = O[np.argsort(O[:, 0], kind="stable")]
    d = S[:, 1:3] - S[:, 4:6]
    c, s = np.cos(S[:, 6]), np.sin(S[:, 6])
    offset = np.median(np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 0) if len(S) else np.zeros(2)
    return S[:, 0], S[:, 1:4], O, offset


def interp_odom(O, tq, offset=(0.0, 0.0)):
    """The ODOM stream interpolated at tq (heading unwrapped), carried to the laser by the laser offset."""
    yaw = np.unwrap(O[:, 3])
    P = np.c_[np.interp(tq, O[:, 0], O[:, 1]), np.interp(tq, O[:, 0], O[:, 2]), np.interp(tq, O[:, 0], yaw)]
    c, s = np.cos(P[:, 2]), np.sin(P[:, 2])
    P[:, 0] += c * offset[0] - s * offset[1]
    P[:, 1] += s * offset[0] + c * offset[1]
    return P


def increments(P):
    d = np.diff(P[:, :2], axis=0)
    c, s = np.cos(P[:-1, 2]), np.sin(P[:-1, 2])
    return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], wrap(np.diff(P[:, 2]))]


def lidar_reference(tum, diag, t):
    """Lidar-odometry poses at the scan stamps and the mask of trusted increments (scan i -> i+1)."""
    T = np.loadtxt(tum, ndmin=2)
    if len(T) != len(t) or not np.allclose(T[:, 0], t, atol=1e-3):
        raise ValueError("the lidar trajectory does not have one pose per scan of this log")
    L = np.c_[T[:, 1], T[:, 2], 2 * np.arctan2(T[:, 6], T[:, 7])]
    D = np.loadtxt(diag, skiprows=1, ndmin=2)
    nc = np.zeros(len(t)); fb = np.ones(len(t)); eig = np.zeros(len(t))
    i = D[:, 0].astype(int)
    nc[i], eig[i], fb[i] = D[:, 1], D[:, 6], D[:, 9]
    ok = (nc > 0) & (fb == 0)
    ok &= eig > np.percentile(eig[ok], 10) if ok.any() else ok
    return L, ok[1:] & ok[:-1]


def heading_residual(P, LI, trust, cap_deg=10.0):
    """Truncated mean |heading increment - lidar heading increment| (deg) over the trusted increments."""
    r = np.degrees(np.abs(wrap(increments(P)[:, 2] - LI[:, 2])))
    return float(np.mean(np.minimum(r[trust], cap_deg)))


def sync(clf, tum, diag, max_tau=1.5, step=0.01):
    t, emb, O, offset = read_clf_streams(clf)
    L, trust = lidar_reference(tum, diag, t)
    LI = increments(L)
    res = {"log": str(clf), "scans": len(t), "odom_msgs": len(O), "trusted_increments": int(trust.sum()),
           "laser_offset": [round(float(v), 4) for v in offset]}
    cands = {"embedded": heading_residual(emb, LI, trust)}
    if len(O) >= 2:
        taus = np.arange(-max_tau, max_tau + step / 2, step)
        err = np.array([heading_residual(interp_odom(O, t + tau, offset), LI, trust) for tau in taus])
        k = int(np.argmin(err))
        tau = round(float(taus[k]), 3)
        cands["interp"] = heading_residual(interp_odom(O, t, offset), LI, trust)
        cands["interp_tau"] = float(err[k])
        res["tau_s"] = tau
        dto = np.diff(O[:, 0])
        gap = max(0.5, 3 * float(np.median(dto[dto > 0])))
        j = np.clip(np.searchsorted(O[:, 0], t + tau), 1, len(O) - 1)
        br = O[j, 0] - O[j - 1, 0]
        res["odom_period_s"] = round(float(np.median(dto[dto > 0])), 4)
        res["odom_nonmonotonic"] = int((dto <= 0).sum())
        res["gap_threshold_s"] = round(gap, 3)
        res["gap_scans"] = np.flatnonzero(br > gap).tolist()
    best = min(cands, key=cands.get)
    res["residual_deg"] = {k: round(v, 4) for k, v in cands.items()}
    res["source"] = best
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("clf")
    ap.add_argument("tum", help="lidar odometry (ct_frontend --no-odom)")
    ap.add_argument("diag", help="its --diag file")
    ap.add_argument("--out")
    a = ap.parse_args()
    r = sync(a.clf, a.tum, a.diag)
    s = json.dumps(r, indent=1)
    if a.out:
        Path(a.out).write_text(s)
    print(json.dumps({k: v for k, v in r.items() if k != "gap_scans"} | {"gap_scans": len(r.get("gap_scans", []))}))


if __name__ == "__main__":
    main()
