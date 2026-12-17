"""Map uncertainty from the SLAM pose graph: marginal covariance of every keyframe, propagated to every map point.

    python3 map_uncertainty.py <seq_dir> <traj.tum> <graph.txt> <out_prefix> [--loop-inflate 1] [--odo-inflate 1]

seq_dir     the recording the map was built from (data.npz)
traj.tum    the SLAM trajectory (ct_frontend --slam output)
graph.txt   ct_frontend --slam --dump-graph: keyframes, edges with the weights used at the solution, scan -> keyframe
out_prefix  writes <out_prefix>.f32 (map points, float32 x y: the even scans, as bench_prep.py --all + map_sim) and
            <out_prefix>.cov.f32 (float32 cxx cxy cyy per point: the point's position covariance in the map frame);
            with ground truth (simulation) also <out_prefix>.truth.f32: the same points placed with the true poses
            (evaluation only); <out_prefix>.relcov.f32: the point's covariance relative to the dominant keyframe of its
            0.5 m block (local self-consistency of the map: the shared global part cancels)

The information matrix of the graph at the solution (J^T W J, first keyframe anchored as in the optimiser) is inverted;
its 3x3 diagonal blocks are the keyframes' marginal covariances relative to the anchor (= the map frame). A point
observed from scan i (keyframe k) at p has covariance J S_k J^T with J = [I | (-(p_y - k_y), p_x - k_x)]: keyframe
translation plus its rotation over the lever arm. The scan's pose relative to its keyframe is treated as exact.

If <seq_dir>/gt.tum exists (simulation), the keyframe covariances are checked against the truth (NEES; evaluation
only, nothing above uses it).
"""

from __future__ import annotations

import argparse
import itertools
import json
from pathlib import Path

import numpy as np


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def read_graph(path):
    K, E, S = [], [], {}
    with open(path) as fh:
        lines = fh.read().splitlines()
    for line in lines:
        f = line.split()
        if f[0] == "K":
            K.append([float(v) for v in f[1:]])
        elif f[0] == "E":
            E.append([float(v) for v in f[1:]])
        elif f[0] == "S":
            S[int(f[1])] = int(f[2])
    K = np.array(K)
    return K[:, 3:6], K[:, 1].astype(int), K[:, 2], np.array(E), S  # K: k scan t x y th


def marginals(X, E, loop_inflate=1.0, odo_inflate=1.0, anchor_w=1e10, full=False):
    """Diagonal 3x3 blocks of the inverse information matrix of the graph at the solution X (n, 3) (full: also the
    whole covariance, for relative covariances between keyframes)."""
    n = len(X)
    L = np.zeros((3 * n, 3 * n))
    for row in E:
        a, b, wt, wr, loop = int(row[0]), int(row[1]), row[5], row[6], row[7]
        k = loop_inflate if loop else odo_inflate
        # newer dumps carry the full effective 3x3 information (columns 8-16); older ones diag(wt, wt, wr)
        W = (row[8:17].reshape(3, 3) if len(row) >= 17 else np.diag([wt, wt, wr])) / k**2
        c, s = np.cos(X[a, 2]), np.sin(X[a, 2])
        dx, dy = X[b, 0] - X[a, 0], X[b, 1] - X[a, 1]
        Ja = np.array([[-c, -s, -s * dx + c * dy], [s, -c, -c * dx - s * dy], [0, 0, -1]])
        Jb = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
        ia, ib = slice(3 * a, 3 * a + 3), slice(3 * b, 3 * b + 3)
        L[ia, ia] += Ja.T @ W @ Ja
        L[ib, ib] += Jb.T @ W @ Jb
        L[ia, ib] += Ja.T @ W @ Jb
        L[ib, ia] += Jb.T @ W @ Ja
    L[:3, :3] += anchor_w * np.eye(3)
    C = np.linalg.inv(L)
    blocks = np.stack([C[3 * k : 3 * k + 3, 3 * k : 3 * k + 3] for k in range(n)])
    return (blocks, C) if full else blocks


def lever_jac(P, K):
    """d(point) / d(keyframe pose) for points P (m, 2) rigidly attached to keyframes K (m, 3): [I | (-ly, lx)]."""
    J = np.zeros((len(P), 2, 3))
    J[:, 0, 0] = J[:, 1, 1] = 1.0
    J[:, 0, 2] = -(P[:, 1] - K[:, 1])
    J[:, 1, 2] = P[:, 0] - K[:, 0]
    return J


def relative_cov(P, kf, X, C, block=0.5):
    """Per point: covariance of its position relative to the dominant keyframe of its 0.5 m block (the keyframe
    with most points there): how far the map may disagree with itself locally. The shared (global) part cancels.
    Cov(p - p_r) = Jk Ckk Jk' + Jr Crr Jr' - Jk Ckr Jr' - Jr Crk Jk', J = [I | (-ly, lx)] with each keyframe's lever."""
    bk = np.floor(P / block).astype(np.int64)
    key = bk[:, 0] * 1_000_003 + bk[:, 1]
    order = np.lexsort((kf, key))
    ks, kk = key[order], kf[order]
    ref = np.empty(len(P), np.int64)
    starts = np.r_[0, np.flatnonzero(np.diff(ks)) + 1, len(ks)]
    for a, b in itertools.pairwise(starts):
        vals, cnt = np.unique(kk[a:b], return_counts=True)
        ref[order[a:b]] = vals[np.argmax(cnt)]

    def blk(i, j):
        ii, jj = 3 * i[:, None, None] + np.arange(3)[None, :, None], 3 * j[:, None, None] + np.arange(3)[None, None, :]
        return C[ii, jj]

    out = np.zeros((len(P), 3))
    for s0 in range(0, len(P), 500_000):
        sl = slice(s0, s0 + 500_000)
        k, r = kf[sl], ref[sl]
        Jk, Jr = lever_jac(P[sl], X[k]), lever_jac(P[sl], X[r])
        Ckk, Crr, Ckr = blk(k, k), blk(r, r), blk(k, r)
        S = (Jk @ Ckk @ Jk.transpose(0, 2, 1) + Jr @ Crr @ Jr.transpose(0, 2, 1)
             - Jk @ Ckr @ Jr.transpose(0, 2, 1) - Jr @ Ckr.transpose(0, 2, 1) @ Jk.transpose(0, 2, 1))
        out[sl] = np.c_[S[:, 0, 0], S[:, 0, 1], S[:, 1, 1]]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("seq")
    ap.add_argument("traj")
    ap.add_argument("graph")
    ap.add_argument("out")
    ap.add_argument("--loop-inflate", type=float, default=1.0, help="sigma factor on loop edges")
    ap.add_argument("--odo-inflate", type=float, default=1.0, help="sigma factor on odometry / submap edges")
    ap.add_argument("--rmax", type=float, default=20.0)
    ap.add_argument("--no-truth", action="store_true", help="skip the ground-truth check (real data: gt has gaps)")
    a = ap.parse_args()
    X, _kscan, kt, E, S = read_graph(a.graph)
    C, Cfull = marginals(X, E, a.loop_inflate, a.odo_inflate, full=True)
    info = {"keyframes": len(X), "edges": len(E), "loop_edges": int(E[:, 7].sum()),
            "kf_sigma_xy_cm_p50_p95": [float(np.percentile(np.sqrt(C[:, 0, 0] + C[:, 1, 1]), q) * 100) for q in (50, 95)]}
    seq = Path(a.seq)
    if (seq / "gt.tum").exists() and not a.no_truth:  # evaluation only
        tg, G = load_tum(seq / "gt.tum")
        Gk = np.c_[np.interp(kt, tg, G[:, 0]), np.interp(kt, tg, G[:, 1]), np.interp(kt, tg, G[:, 2])]
        r = X[:, :2] - Gk[:, :2]
        nees = np.array([r[k] @ np.linalg.solve(C[k, :2, :2], r[k]) for k in range(1, len(X))])
        info["kf_nees_translation_median"] = float(np.median(nees))  # honest: 1.39 (median of chi2(2))
        info["kf_within_chi2_95_pct"] = float(np.mean(nees < 5.99) * 100)  # honest: 95
        info["kf_err_cm_p50"] = float(np.median(np.hypot(*r.T)) * 100)
    # map points (as bench_prep.py --all, non-test = even scans) with their covariance
    d = np.load(seq / "data.npz")
    tp, Pp = load_tum(a.traj)
    t, ang, R, bt = d["t"], d["angles"], d["scans"].astype(float), d["beam_time"]
    pts, cov, tru, kfs = [], [], [], []
    gt_ok = (seq / "gt.tum").exists() and not a.no_truth
    if gt_ok:  # evaluation only: every map point placed with its scan's true poses (<out>.truth.f32)
        tgt, Gt = load_tum(seq / "gt.tum")
    for i in range(0, len(t), 2):
        if i not in S or t[i] < tp[0] or t[i] + bt[-1] > tp[-1]:
            continue
        k = S[i]
        r = R[i]
        ok = np.isfinite(r) & (r > 0.15) & (r < a.rmax)
        tb = t[i] + bt[ok]
        px, py, pt = (np.interp(tb, tp, Pp[:, j]) for j in range(3))
        th = pt + ang[ok]
        W = np.c_[px + r[ok] * np.cos(th), py + r[ok] * np.sin(th)]
        lx, ly = W[:, 0] - X[k, 0], W[:, 1] - X[k, 1]
        Ck = C[k]
        # J = [[1, 0, -ly], [0, 1, lx]]
        cxx = Ck[0, 0] - 2 * ly * Ck[0, 2] + ly * ly * Ck[2, 2]
        cyy = Ck[1, 1] + 2 * lx * Ck[1, 2] + lx * lx * Ck[2, 2]
        cxy = Ck[0, 1] + lx * Ck[0, 2] - ly * Ck[1, 2] - lx * ly * Ck[2, 2]
        pts.append(W)
        kfs.append(np.full(len(W), k))
        if gt_ok:
            gx, gy, gth = (np.interp(tb, tgt, Gt[:, j]) for j in range(3))
            tru.append(np.c_[gx + r[ok] * np.cos(gth + ang[ok]), gy + r[ok] * np.sin(gth + ang[ok])])
        cov.append(np.c_[cxx, cxy, cyy])
    P = np.vstack(pts).astype("<f4")
    Cp = np.vstack(cov).astype("<f4")
    P.tofile(a.out + ".f32")
    Crel = relative_cov(P.astype(float), np.concatenate(kfs), X, Cfull)
    Crel.astype("<f4").tofile(a.out + ".relcov.f32")
    info["point_rel_sigma_cm_p50_p95"] = [float(np.percentile(np.sqrt(np.maximum(Crel[:, 0] + Crel[:, 2], 0)), q) * 100)
                                          for q in (50, 95)]
    if gt_ok:
        np.vstack(tru).astype("<f4").tofile(a.out + ".truth.f32")
    Cp.tofile(a.out + ".cov.f32")
    info["map_points"] = len(P)
    info["point_sigma_cm_p50_p95"] = [float(np.percentile(np.sqrt(Cp[:, 0] + Cp[:, 2]), q) * 100) for q in (50, 95)]
    print(json.dumps(info))


if __name__ == "__main__":
    main()
