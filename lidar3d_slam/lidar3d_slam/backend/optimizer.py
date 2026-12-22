from __future__ import annotations

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

from .. import se3
from ..interfaces import IOptimizer
from ..registry import register
from ..types import Edge


def edge_residual(Ti, Tj, Z, sigma):
    e_r = se3.log_so3(Z[:3, :3].T @ Ti[:3, :3].T @ Tj[:3, :3])
    e_t = Ti[:3, :3].T @ (Tj[:3, 3] - Ti[:3, 3]) - Z[:3, 3]
    return np.concatenate([e_r, e_t]) / sigma


@register("optimizer", "lm")
class SparseLM(IOptimizer):
    """Pose-graph least squares on SE(3): relative edges, gravity (roll / pitch) priors, a gauge anchor.

    Poses are updated as ``Exp(d) T0`` and re-linearised ``outer`` times; the solver is scipy's trust region with
    a sparse finite-difference Jacobian. ``loss`` is scipy's robust kernel on the whitened residuals. It is linear by
    default: a robust kernel treats a real loop that corrects a large accumulated drift as an outlier (measured: a
    cauchy kernel left a 60 cm drift in place that the linear solve closed to 6 cm), so bad loops are kept out by the
    verifier and by the post-solve residual test in the back end instead.
    """

    def __init__(
        self, loss="linear", f_scale=2.0, outer=3, max_nfev=40, gravity_sigma=0.01
    ):
        self.loss, self.f_scale, self.outer, self.max_nfev = (
            loss,
            f_scale,
            outer,
            max_nfev,
        )
        self.gravity_sigma = gravity_sigma

    def solve(self, poses, edges: list[Edge], priors):
        n = len(poses)
        P = [p.copy() for p in poses]
        if n < 2:
            return P
        ne = len(edges)
        grav = [(k, g) for k, g in priors if g is not None]
        m = n - 1  # node 0 is the fixed gauge anchor and is not optimised
        sp = lil_matrix((6 * ne + 2 * len(grav), 6 * m), dtype=int)
        for e_i, e in enumerate(edges):
            for a in (e.i, e.j):
                if a > 0:
                    sp[6 * e_i : 6 * e_i + 6, 6 * (a - 1) : 6 * a] = 1
        for g_i, (k, _) in enumerate(grav):
            if k > 0:
                sp[6 * ne + 2 * g_i : 6 * ne + 2 * g_i + 2, 6 * (k - 1) : 6 * k] = 1
        for _ in range(self.outer):
            base = [p.copy() for p in P]

            def fun(x, base=base):
                Q = [base[0]] + [
                    se3.perturb(base[k], x[6 * (k - 1) : 6 * k]) for k in range(1, n)
                ]
                r = [edge_residual(Q[e.i], Q[e.j], e.T, e.sigma) for e in edges]
                for k, g in grav:
                    rr, pp, _ = se3.to_rpy(Q[k][:3, :3])
                    r.append(np.array([rr - g[0], pp - g[1]]) / self.gravity_sigma)
                return np.concatenate(r)

            sol = least_squares(
                fun,
                np.zeros(6 * m),
                jac_sparsity=sp,
                loss=self.loss,
                f_scale=self.f_scale,
                max_nfev=self.max_nfev,
            )
            P = [base[0]] + [
                se3.perturb(base[k], sol.x[6 * (k - 1) : 6 * k]) for k in range(1, n)
            ]
            if np.max(np.abs(sol.x)) < 1e-6:
                break
        return P
