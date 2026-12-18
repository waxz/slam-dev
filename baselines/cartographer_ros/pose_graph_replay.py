"""Replay Cartographer's global optimisation offline, to test what limits global map refinement.

Reads the submap/node graph and every constraint from a default (loop closure on) .pbstream, and a
loop-closure-off pbstream as the initial (odometry-like) poses. Re-solves the SE(2) pose graph with the
same weights as Cartographer and compares variants:
  A  all constraints, Huber(10)           (what Cartographer does)
  B  oracle: false loop closures removed  (upper bound for any verification step)
  C  gate: drop loop closures whose measured relative pose is further than G metres from what the
     loop-closure-free graph predicts
  D  Cauchy-type robust loss instead of Huber
"""

import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

sys.path.insert(0, str(Path(__file__).parent))
import constraint_audit as ca


def wrap(x):
    return (x + np.pi) % (2 * np.pi) - np.pi


def residuals(x, ns, S, N, z, wt, wr):
    s = x[: 3 * ns].reshape(-1, 3)[S]
    n = x[3 * ns :].reshape(-1, 3)[N]
    c, si = np.cos(s[:, 2]), np.sin(s[:, 2])
    d = n[:, :2] - s[:, :2]
    rel = np.c_[c * d[:, 0] + si * d[:, 1], -si * d[:, 0] + c * d[:, 1]]
    th = wrap(n[:, 2] - s[:, 2])
    e = rel - z[:, :2]
    cz, sz = np.cos(z[:, 2]), np.sin(z[:, 2])
    et = np.c_[cz * e[:, 0] + sz * e[:, 1], -sz * e[:, 0] + cz * e[:, 1]]
    er = wrap(th - z[:, 2])
    return np.c_[et * np.sqrt(wt)[:, None], (er * np.sqrt(wr))[:, None]].ravel()


def solve(x0, ns, cons, loss="huber", fs=10.0, nfev=60):
    S = np.array([c[0] for c in cons])
    N = np.array([c[1] for c in cons])
    z = np.array([c[3] for c in cons])
    wt = np.array([c[4] for c in cons])
    wr = np.array([c[5] for c in cons])
    m = len(cons)
    nn = (len(x0) - 3 * ns) // 3
    sp = lil_matrix((3 * m, len(x0)), dtype=int)
    for k in range(3):
        for j in range(3):
            rows = np.arange(m) * 3 + k
            sp[rows, 3 * S + j] = 1
            sp[rows, 3 * ns + 3 * N + j] = 1
    # gauge: fix submap 0 by a stiff prior
    g = lambda x: np.r_[residuals(x, ns, S, N, z, wt, wr), 1e4 * (x[:3] - x0[:3])]  # noqa: E731
    sp2 = lil_matrix((3 * m + 3, len(x0)), dtype=int)
    sp2[: 3 * m] = sp
    sp2[3 * m :, :3] = np.eye(3, dtype=int)
    r = least_squares(
        g,
        x0,
        jac_sparsity=sp2.tocsr(),
        loss=loss,
        f_scale=fs,
        max_nfev=nfev,
        x_scale="jac",
        method="trf",
        tr_solver="lsmr",
    )
    return r.x, nn


def run(dflt, noloop, est_noloop, gt_tum, est_default):
    A, _nd, _sd, gtn, _first = ca.audit(dflt, est_default, gt_tum)
    cons, _n, subs = ca.parse(dflt)
    _, nodes0, subs0 = ca.parse(noloop)
    ns = len(subs0)
    keys = sorted(subs0)
    assert keys == sorted(subs), (len(keys), len(subs))
    x0 = np.r_[np.array([subs0[k] for k in keys]).ravel(), nodes0.ravel()]
    cons = [c for c in cons if c[0] in subs0]
    # truth label and prediction error of each loop closure
    lab = {}
    for r in A:
        lab[(int(r[0]), int(r[1]))] = (r[3], r[4])
    isl = np.array([c[2] == 1 for c in cons])
    err = np.array([lab[(c[0], c[1])][0] for c in cons])
    errr = np.array([lab[(c[0], c[1])][1] for c in cons])
    false = isl & ((err > 0.3) | (errr > np.radians(5)))
    # prediction from the loop-free graph
    pred = np.array([ca.comp(ca.inv(subs0[c[0]]), nodes0[c[1]]) for c in cons])
    zs = np.array([c[3] for c in cons])
    dev = np.array(
        [np.hypot(*(ca.comp(ca.inv(p), z)[:2])) for p, z in zip(pred, zs, strict=True)]
    )
    print(
        f"loop closures {isl.sum()}, false {false.sum()}; deviation from loop-free prediction: "
        f"true median {np.median(dev[isl & ~false]):.2f} m p99 {np.percentile(dev[isl & ~false], 99):.2f} m; "
        f"false median {np.median(dev[false]):.2f} m min {dev[false].min():.2f} m"
    )

    def ate(x):
        nd = x[3 * ns :].reshape(-1, 3)
        return np.sqrt(np.mean(np.sum((nd[:, :2] - gtn[:, :2]) ** 2, 1)))

    sols = {}

    def go(name, keep, loss="huber", fs=10.0):
        cs = [c for c, k in zip(cons, keep, strict=True) if k]
        x, _ = solve(x0, ns, cs, loss, fs)
        sols[name[0] + str(keep.sum())] = x[3 * ns :].reshape(-1, 3)
        print(
            f"{name:52s} kept LC {int((keep & isl).sum()):5d} (false {int((keep & false).sum()):4d})  ATE {ate(x):.3f} m",
            flush=True,
        )

    print(f"initial (loop closure off) ATE {ate(x0):.3f} m")
    allk = np.ones(len(cons), bool)
    go("A  Cartographer-like (all, Huber 10)", allk)
    go("B  oracle (false loop closures removed)", ~false)
    for g in (0.5, 1.0, 2.0, 3.0):
        go(f"C  gate: |measured - loop-free prediction| < {g} m", ~isl | (dev < g))
    go("D  all constraints, Cauchy scale 3", allk, "cauchy", 3.0)
    sols["off"] = x0[3 * ns :].reshape(-1, 3)
    sols["gtn"] = gtn
    return sols


if __name__ == "__main__":
    run(*sys.argv[1:6])
