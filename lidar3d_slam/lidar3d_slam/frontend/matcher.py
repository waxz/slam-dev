from __future__ import annotations

import numpy as np

from .. import se3
from ..interfaces import ILocalMap, IScanMatcher
from ..registry import register
from ..types import MatchOut


def plane_fit(nb: np.ndarray):
    """Batched plane fit of neighbour sets (m,k,3): centroid, normal, sorted eigenvalues."""
    c = nb.mean(axis=1)
    q = nb - c[:, None]
    cov = np.einsum("mki,mkj->mij", q, q) / nb.shape[1]
    w, v = np.linalg.eigh(cov)
    return c, v[:, :, 0], w


def hessian_degeneracy(H: np.ndarray, ratio: float):
    """Weak translation / rotation directions of an information matrix (order rot, trans)."""
    wt = np.linalg.eigvalsh(H[3:, 3:])
    return wt[0] < ratio * wt[-1]


@register("matcher", "p2plane")
class PointToPlaneICP(IScanMatcher):
    """Point-to-plane ICP of a sweep against the local map: planes fitted on the k nearest map points.

    Gauss-Newton on SE(3) with a left perturbation (residual Jacobian [p x n, n]) and Huber weights; the maximum
    correspondence distance shrinks over the iterations. With ``degen_remap`` the update is projected onto the
    well-observed translation directions when the information is degenerate (corridor, flat floor only).
    """

    def __init__(
        self,
        k=8,
        max_iter=15,
        dist_schedule=(1.0, 0.6, 0.4),
        planarity=0.1,
        huber=0.1,
        degen_ratio=0.02,
        degen_remap=True,
        min_matches=40,
        neigh_radius=1.0,
    ):
        self.k, self.max_iter = k, max_iter
        self.dist_schedule = dist_schedule
        self.planarity, self.huber = planarity, huber
        self.degen_ratio, self.degen_remap = degen_ratio, degen_remap
        self.min_matches = min_matches
        self.neigh_radius = neigh_radius

    def match(self, pts, T0, lmap: ILocalMap):
        T = T0.copy()
        tree, mp = lmap.tree, lmap.points
        out = MatchOut(T=T)
        H = np.zeros((6, 6))
        for it in range(self.max_iter):
            dmax = self.dist_schedule[
                min(
                    it * len(self.dist_schedule) // self.max_iter,
                    len(self.dist_schedule) - 1,
                )
            ]
            pw = se3.transform(T, pts)
            d, idx = tree.query(
                pw, k=self.k, distance_upper_bound=max(dmax, self.neigh_radius)
            )
            ok = np.isfinite(d[:, -1]) & (d[:, 0] < dmax)
            if ok.sum() < self.min_matches:
                out.T, out.iters = T, it
                return out
            c, n, w = plane_fit(mp[idx[ok]])
            pl = w[:, 0] < self.planarity * w[:, 1]
            p, c, n = pw[ok][pl], c[pl], n[pl]
            r = np.einsum("mi,mi->m", n, p - c)
            wt = np.where(
                np.abs(r) < self.huber, 1.0, self.huber / np.maximum(np.abs(r), 1e-9)
            )
            J = np.hstack([np.cross(p, n), n])
            H = (J * wt[:, None]).T @ J
            g = J.T @ (wt * r)
            if len(r) < self.min_matches:
                out.T, out.iters = T, it
                return out
            A = H + 1e-6 * np.eye(6)
            delta = -np.linalg.solve(A, g)
            if not np.all(np.isfinite(delta)):
                out.T, out.iters = T0, it
                return out
            # trust region: one Gauss-Newton step never moves further than this
            delta[:3] = np.clip(delta[:3], -0.1, 0.1)
            delta[3:] = np.clip(delta[3:], -0.5, 0.5)
            degen = hessian_degeneracy(H, self.degen_ratio)
            if degen and self.degen_remap:
                ev, V = np.linalg.eigh(H[3:, 3:])
                keep = V[:, ev > self.degen_ratio * ev[-1]]
                delta[3:] = keep @ (keep.T @ delta[3:])
            T = se3.perturb(T, delta)
            rms = float(np.sqrt(np.mean(r**2)))
            med = float(np.median(np.abs(r)))
            if np.linalg.norm(delta[:3]) < 1e-5 and np.linalg.norm(delta[3:]) < 1e-4:
                break
        out.T, out.ok, out.rms, out.n_eff, out.iters, out.H = (
            T,
            True,
            rms,
            len(r),
            it + 1,
            H,
        )
        out.degenerate = hessian_degeneracy(H, self.degen_ratio)
        out.info["med"] = med
        return out
