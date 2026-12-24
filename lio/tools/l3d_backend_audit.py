#!/usr/bin/env python3
"""Where does the 3-D back end lose accuracy? Measurements for docs/cases/backend3d.md (stages 1-3); changes nothing in the SLAM.

    python lio/tools/l3d_backend_audit.py REC.lid GT --slam3d PATH/slam3d --config CONF --out DIR [--other NAME=traj.tum ...]

Runs slam3d once, then:
  components  the error of the odometry and of the back end, split into horizontal and vertical, and heading / tilt
  shared      our error against each --other trajectory's, pose by pose: distance between the estimates, correlation of the errors
  loops       every accepted loop's relative pose against the ground truth, next to the odometry's over the same span
  graph       a Python copy of the pose graph (checked against slam3d's result), solved with: the loops as they are; other
              weights; the loops' poses replaced by the true ones (the most this graph design can gain)
The ground truth is used for scoring and for the "true" edges only. Writes DIR/audit.json.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spl
from scipy.spatial.transform import Rotation as Rot

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ate  # noqa: E402
import l3d_eval  # noqa: E402
import lid  # noqa: E402

SHIFT = 0.05  # slam3d's poses belong to mid-sweep


def inv(T):
    R = np.swapaxes(T[..., :3, :3], -1, -2)
    out = np.zeros_like(T)
    out[..., :3, :3], out[..., 3, 3] = R, 1
    out[..., :3, 3] = -np.einsum("...ij,...j->...i", R, T[..., :3, 3])
    return out


def log(R):
    return Rot.from_matrix(R).as_rotvec()


def hat(v):
    H = np.zeros((len(v), 3, 3))
    H[:, 0, 1], H[:, 0, 2], H[:, 1, 2] = -v[:, 2], v[:, 1], -v[:, 0]
    return H - np.swapaxes(H, 1, 2)


def solve(P, I, J, Z, S, iters=15):
    """Gauss-Newton on the pose graph of backend.hpp (node 0 fixed). S: 1-sigma (rot x3, trans x3) per edge."""
    P, n, m = P.copy(), len(P), len(I)
    W = 1 / S

    def res(P):
        A, B = P[I], P[J]
        At = np.swapaxes(A[:, :3, :3], 1, 2)
        Rij = At @ B[:, :3, :3]
        d = np.einsum("nij,nj->ni", At, B[:, :3, 3] - A[:, :3, 3])
        return np.c_[log(np.swapaxes(Z[:, :3, :3], 1, 2) @ Rij), d - Z[:, :3, 3]] * W, At, Rij, d

    r, At, Rij, d = res(P)
    c = (r ** 2).sum()
    for _ in range(iters):
        Ji, Jj = np.zeros((m, 6, 6)), np.zeros((m, 6, 6))
        Ji[:, :3, :3], Jj[:, :3, :3] = -np.swapaxes(Rij, 1, 2), np.eye(3)
        Ji[:, 3:, :3], Ji[:, 3:, 3:], Jj[:, 3:, 3:] = hat(d), -At, At
        Ji, Jj = Ji * W[:, :, None], Jj * W[:, :, None]
        rows = np.repeat(np.arange(6 * m).reshape(m, 6)[:, :, None], 6, 2)
        ci = np.repeat((6 * I[:, None] + np.arange(6))[:, None, :], 6, 1)
        cj = np.repeat((6 * J[:, None] + np.arange(6))[:, None, :], 6, 1)
        A = sp.csr_matrix((np.r_[Ji.ravel(), Jj.ravel()], (np.r_[rows.ravel(), rows.ravel()], np.r_[ci.ravel(), cj.ravel()])),
                          shape=(6 * m, 6 * n))[:, 6:]
        dx = np.r_[np.zeros(6), spl.spsolve((A.T @ A + 1e-9 * sp.eye(6 * n - 6)).tocsc(), -A.T @ r.ravel())].reshape(n, 6)
        Q = P.copy()
        Q[:, :3, :3] = P[:, :3, :3] @ Rot.from_rotvec(dx[:, :3]).as_matrix()
        Q[:, :3, 3] += dx[:, 3:]
        r2, At2, Rij2, d2 = res(Q)
        c2 = (r2 ** 2).sum()
        if c2 > c:
            break
        done = c - c2 < 1e-9 * c
        P, r, At, Rij, d, c = Q, r2, At2, Rij2, d2, c2
        if done:
            break
    return P


def keyframes(P):
    """DistAngle's defaults: a keyframe every 1 m or 15 deg."""
    k = [0]
    for n in range(1, len(P)):
        D = inv(P[k[-1]]) @ P[n]
        if np.linalg.norm(D[:3, 3]) > 1.0 or np.linalg.norm(log(D[:3, :3])) > np.deg2rad(15):
            k.append(n)
    return np.array(k)


def odom_sigma(Z):
    a, d = np.linalg.norm(log(Z[:, :3, :3]), axis=1), np.linalg.norm(Z[:, :3, 3], axis=1)
    sr, st = np.maximum(0.004, 0.01 * a), np.maximum(0.02, 0.01 * d)
    return np.c_[sr, sr, sr, st, st, st]


def med(x):
    return float(np.median(x)) if len(x) else None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("rec"), ap.add_argument("gt"), ap.add_argument("--slam3d", required=True), ap.add_argument("--config", required=True)
    ap.add_argument("--out", required=True), ap.add_argument("--other", action="append", default=[], help="NAME=TUM trajectory of the IMU")
    ap.add_argument("--set", action="append", default=[])
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    ext, _ = l3d_eval.source(a.rec)
    T_il = np.asarray(ext["T_imu_lidar"], float).reshape(4, 4)
    cmd = ["--config", a.config, "--out", str(out / "poses.txt"), "--out-opt", str(out / "poses_opt.txt"), "--stamps", str(out / "stamps.txt"),
           "--loops", str(out / "loops.txt")] + [x for s in a.set for x in ("--set", s)]
    rc, txt = l3d_eval.run_slam3d(a.slam3d, a.rec, cmd)
    if rc:
        sys.exit(txt[-500:])
    P, Po = (np.loadtxt(out / f).reshape(-1, 4, 4) for f in ("poses.txt", "poses_opt.txt"))
    t = np.loadtxt(out / "stamps.txt") + SHIFT
    gt = ate.load(Path(a.gt))
    R = {}

    def score(X):
        return ate.evaluate((t, X @ np.linalg.inv(T_il)), gt, None, 0.05, 0.0, interp=True)

    # ---- components
    eo, eb = score(P), score(Po)
    for name, e in (("odometry", eo), ("back_end", eb)):
        tt, pa, pg, _ = e["_aligned"]
        d = pa - pg
        R[name] = {"ate": e["ate"]["rmse_m"], "horizontal": float(np.sqrt((d[:, :2] ** 2).sum(1).mean())),
                   "vertical": float(np.sqrt((d[:, 2] ** 2).mean())), "rot_deg": e["ate"]["rot_rmse_deg"]}
    # ---- shared error
    tt, pa, pg, _ = eo["_aligned"]
    R["shared"] = {}
    for s in a.other:
        name, f = s.split("=", 1)
        e = ate.evaluate(ate.load(Path(f)), gt, None, 0.05, 0.0, interp=True)
        t2, qa, qg, _ = e["_aligned"]
        _, i1, i2 = np.intersect1d(np.round(tt, 4), np.round(t2, 4), return_indices=True)
        d1, d2 = (pa - pg)[i1], (qa - qg)[i2]
        A, b = ate.umeyama(pa[i1], qa[i2])
        R["shared"][name] = {"ate": e["ate"]["rmse_m"], "between_estimates": float(np.sqrt(((pa[i1] @ A.T + b - qa[i2]) ** 2).sum(1).mean())),
                             "error_correlation": float((d1 * d2).sum() / np.sqrt((d1 ** 2).sum() * (d2 ** 2).sum()))}
    # ---- the graph
    k = keyframes(P)
    K, idx = P[k], {int(f): i for i, f in enumerate(k)}
    L = [ln.split() for ln in (out / "loops.txt").read_text().splitlines() if ln.startswith("accepted")]
    bad = [ln for ln in L if int(ln[1]) not in idx or int(ln[2]) not in idx]
    if bad:
        sys.exit(f"{len(bad)} loops at frames that are not keyframes here: the policy differs")
    li, lj = (np.array([idx[int(ln[c])] for ln in L], int) for c in (1, 2))
    lz = np.array([[float(x) for x in ln[3:]] for ln in L]).reshape(-1, 4, 4)
    n = len(K)
    oi, oj = np.arange(n - 1), np.arange(1, n)
    oz = inv(K[oi]) @ K[oj]
    ig, Gk = ate.associate(t[k], gt[0], gt[1], 0.15, True)
    G = np.full((n, 4, 4), np.nan)
    G[ig] = Gk @ T_il
    true = inv(G[li]) @ G[lj]
    ok = ~np.isnan(true[:, 0, 0])

    def err(Z):
        E = inv(true[ok]) @ Z[ok]
        return np.linalg.norm(E[:, :3, 3], axis=1), np.rad2deg(np.linalg.norm(log(E[:, :3, :3]), axis=1))

    odo = inv(K[li]) @ K[lj]
    (lt, lr), (ot, orr) = err(lz), err(odo)
    zl = np.abs((lz[ok][:, :3, 3] - true[ok][:, :3, 3]))
    R["loops"] = {"keyframes": n, "accepted": len(L), "with_truth": int(ok.sum()), "loop_err_m": med(lt), "odom_err_m": med(ot), "loop_err_deg": med(lr),
                  "odom_err_deg": med(orr), "loop_closer_share": float((lt < ot).mean()) if len(lt) else None, "loop_p90_m": float(np.quantile(lt, .9)) if len(lt) else None,
                  "loop_err_xyz_m": [med(zl[:, c]) for c in range(3)], "median_gap_s": med((t[k[lj]] - t[k[li]]))}
    # variants
    base = np.array([.01, .01, .01, .03, .03, .03]) * 1.3  # f = 1 + 10 x the median residual (about 3 cm)

    def run(I2, J2, Z2, S2, So=odom_sigma(oz)):
        X = solve(K, np.r_[oi, I2], np.r_[oj, J2], np.r_[oz, Z2], np.r_[So, S2])
        j = np.searchsorted(k, np.arange(len(P)), side="right") - 1
        Y = X[j] @ inv(K[j]) @ P
        return score(Y)["ate"]["rmse_m"], Y

    g = {}
    S = np.tile(base, (len(L), 1))
    g["loops as they are (python)"], Y = run(li, lj, lz, S)
    R["python_vs_slam3d_max_m"] = float(np.linalg.norm(Y[:, :3, 3] - Po[:, :3, 3], axis=1).max())
    for c in (3, 10):
        g[f"loop sigma x{c}"] = run(li, lj, lz, S * c)[0]
    if ok.any():
        g["true loops, same weights"] = run(li[ok], lj[ok], true[ok], S[ok])[0]
        g["true loops, sigma /10"] = run(li[ok], lj[ok], true[ok], S[ok] / 10)[0]
        for c in (0.2, 0.5):
            Z = true.copy()
            Z[:, :3, 3] = true[:, :3, 3] + c * (lz[:, :3, 3] - true[:, :3, 3])
            Z[:, :3, :3] = true[:, :3, :3] @ Rot.from_rotvec(np.nan_to_num(c * log(np.nan_to_num(np.swapaxes(true[:, :3, :3], 1, 2) @ lz[:, :3, :3]) + np.eye(3) * ~ok[:, None, None]))).as_matrix()
            g[f"loop errors x{c}"] = run(li[ok], lj[ok], Z[ok], S[ok])[0]
    # every revisit within 6 m and 40 m of path apart, true poses: more loops than we take
    path = np.r_[0, np.cumsum(np.linalg.norm(np.diff(K[:, :3, 3], axis=0), axis=1))]
    D = np.linalg.norm(K[:, None, :3, 3] - K[None, :, :3, 3], axis=2)
    ai, aj = np.where((D < 6) & (path[None] - path[:, None] > 40))
    f = ~np.isnan(G[ai, 0, 0]) & ~np.isnan(G[aj, 0, 0])
    ai, aj = ai[f], aj[f]
    if len(ai):
        R["loops"]["possible_pairs"] = int(len(ai))
        g["true poses on every possible pair"] = run(ai, aj, inv(G[ai]) @ G[aj], np.tile(base, (len(ai), 1)))[0]
    R["graph"] = g
    (out / "audit.json").write_text(json.dumps(R, indent=1))
    print(json.dumps(R, indent=1))


if __name__ == "__main__":
    main()
