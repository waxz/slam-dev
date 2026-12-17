"""Honesty of the pose-graph edges against ground truth (simulation): NEES per edge type, and the scale that makes
loop edges built from the match Hessian honest.

    python3 loop_edge_nees.py <graph.txt from ct_frontend --slam --dump-graph> <gt.tum> [--sig 0.04 0.0105]

For every edge a -> b: e = z (-) z_true, z_true the true pose of keyframe b in a's frame. NEES = e' W e with
  fixed      the fixed loop sigmas (--sig, ct_kfmap defaults), as diag(1/st^2, 1/st^2, 1/sr^2)
  hessian    the raw match Hessian (dump columns 17-25) times k; k is chosen so the median NEES equals the median
             of chi2(3) = 2.37 (honest), and the coverage of the 95 % ellipse is reported
  odometry   intra-submap edges with their (fixed) information, for reference
"""

from __future__ import annotations

import argparse
import json

import numpy as np

MED3 = 2.366  # median of chi2(3)
Q95 = 7.815  # 95 % quantile of chi2(3)


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("graph")
    ap.add_argument("gt")
    ap.add_argument("--sig", type=float, nargs=2, default=[0.04, 0.0105])
    a = ap.parse_args()
    K, E = [], []
    with open(a.graph) as f:
        for line in f:
            p = line.split()
            if p[0] == "K":
                K.append([float(v) for v in p[1:]])
            elif p[0] == "E":
                E.append([float(v) for v in p[1:]])
    K, E = np.array(K), np.array(E)
    tg, G = load_tum(a.gt)
    kt = K[:, 2]
    Gk = np.c_[[np.interp(kt, tg, G[:, j]) for j in range(3)]].T
    # only edges whose two keyframes lie inside ground-truth coverage (real data: gt has gaps)
    k_in = np.abs(tg[np.clip(np.searchsorted(tg, kt), 0, len(tg) - 1)] - kt) < 0.2
    ok_e = k_in[E[:, 0].astype(int)] & k_in[E[:, 1].astype(int)]
    E = E[ok_e]
    ia, ib = E[:, 0].astype(int), E[:, 1].astype(int)
    c, s = np.cos(Gk[ia, 2]), np.sin(Gk[ia, 2])
    dx, dy = Gk[ib, 0] - Gk[ia, 0], Gk[ib, 1] - Gk[ia, 1]
    zt = np.c_[c * dx + s * dy, -s * dx + c * dy, wrap(Gk[ib, 2] - Gk[ia, 2])]
    e = np.c_[E[:, 2] - zt[:, 0], E[:, 3] - zt[:, 1], wrap(E[:, 4] - zt[:, 2])]
    loop = E[:, 7] > 0.5
    out = {"loop_edges": int(loop.sum()), "other_edges": int((~loop).sum()), "edges_outside_gt": int((~ok_e).sum())}
    Wf = np.diag([1 / a.sig[0] ** 2, 1 / a.sig[0] ** 2, 1 / a.sig[1] ** 2])
    nf = np.einsum("ni,ij,nj->n", e[loop], Wf, e[loop])
    out["loop_fixed_nees_median"] = float(np.median(nf))
    out["loop_fixed_in95_pct"] = float(np.mean(nf < Q95) * 100)
    out["loop_err_cm_deg_p50"] = [float(np.median(np.hypot(e[loop, 0], e[loop, 1])) * 100),
                                  float(np.degrees(np.median(np.abs(e[loop, 2]))))]
    if E.shape[1] >= 26:
        H = E[loop, 17:26].reshape(-1, 3, 3)
        nh = np.einsum("ni,nij,nj->n", e[loop], H, e[loop])
        k = MED3 / np.median(nh)
        out["hessian_scale_for_honesty"] = float(k)
        out["hessian_scaled_in95_pct"] = float(np.mean(k * nh < Q95) * 100)
        out["hessian_raw_sigma_cm_p50"] = float(np.median(np.sqrt(np.linalg.inv(H)[:, 0, 0] + np.linalg.inv(H)[:, 1, 1])) * 100)
        # does the Hessian rank the edges? correlation of predicted (scaled) sigma with the actual error
        sp = np.sqrt(np.linalg.inv(H)[:, 0, 0] + np.linalg.inv(H)[:, 1, 1])
        from scipy.stats import spearmanr

        out["hessian_sigma_vs_error_spearman"] = float(spearmanr(sp, np.hypot(e[loop, 0], e[loop, 1]))[0])
    Wo = E[~loop, 8:17].reshape(-1, 3, 3) if E.shape[1] >= 17 else None
    if Wo is not None:
        no = np.einsum("ni,nij,nj->n", e[~loop], Wo, e[~loop])
        out["odometry_edge_nees_median"] = float(np.median(no))
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
