from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree

from .. import se3
from ..frontend.matcher import PointToPlaneICP
from ..frontend.preprocess import voxel_centroid
from ..interfaces import IVerifier
from ..registry import register
from ..types import Edge, Keyframe


class _Map:
    def __init__(self, pts):
        self.points = pts
        self.tree = cKDTree(pts)

    def empty(self):
        return False


def submap(keyframes: list[Keyframe], k: int, half: int, voxel: float):
    """Keyframes k-half..k+half merged in the frame of k through the front-end chain (locally consistent)."""
    Tk = keyframes[k].T_odom
    parts = []
    for m in range(max(0, k - half), min(len(keyframes), k + half + 1)):
        parts.append(
            se3.transform(se3.inv(Tk) @ keyframes[m].T_odom, keyframes[m].cloud)
        )
    return voxel_centroid(np.vstack(parts), voxel)


@register("verifier", "icp")
class ICPVerifier(IVerifier):
    """Verify a loop candidate by ICP between submaps, with the tests the 2-D audit found necessary.

    - fitness: inlier share of the source (overlap) and residual RMS
    - degeneracy: the translation information must be observable in every direction (aliased corridors fail)
    - consistency: the result must lie within ``max_shift`` of the estimate when one is given
    Several starting rotations (the candidate's own, and yaw flips of a Scan Context guess) are tried.
    """

    def __init__(
        self,
        half=4,
        voxel=0.4,
        max_dist=(3.0, 1.5, 0.8, 0.5),
        min_overlap=0.45,
        max_med=0.06,
        degen_ratio=0.05,
        max_shift=8.0,
        sigma_floor=(0.01, 0.01, 0.01, 0.03, 0.03, 0.03),
    ):
        self.half, self.voxel = half, voxel
        self.max_dist = max_dist
        self.min_overlap, self.max_med = min_overlap, max_med
        self.degen_ratio, self.max_shift = degen_ratio, max_shift
        self.floor = np.array(sigma_floor)
        self.icp = PointToPlaneICP(
            max_iter=12,
            dist_schedule=max_dist,
            planarity=0.15,
            degen_remap=False,
            k=10,
            neigh_radius=1.2,
        )
        self.log: list[dict] = []

    def _overlap(self, src, tgt_tree, T, d):
        dist, _ = tgt_tree.query(se3.transform(T, src), k=1, distance_upper_bound=d)
        return float(np.mean(np.isfinite(dist)))

    def verify(self, kf, other, T_init, keyframes):
        src = submap(keyframes, kf.id, self.half, self.voxel)  # in kf's frame
        tgt = submap(keyframes, other.id, self.half, self.voxel)  # in other's frame
        tmap = _Map(tgt)
        best = None
        inits = [T_init]
        # a rotation-only guess (Scan Context) also with the opposite yaw sense and no translation
        yaw = se3.to_rpy(T_init[:3, :3])[2]
        if np.linalg.norm(T_init[:3, 3]) < 1e-9:
            inits.append(se3.make(se3.rpy(0, 0, -yaw), [0, 0, 0]))
        for T0 in inits:
            res = self.icp.match(src, T0, tmap)
            if not res.ok:
                continue
            ov = self._overlap(src, tmap.tree, res.T, 0.3)
            score = ov - res.info["med"]
            if best is None or score > best[0]:
                best = (score, res, ov)
        rec = {"i": kf.id, "j": other.id, "ok": False}
        self.log.append(rec)
        if best is None:
            rec["why"] = "no match"
            return None
        _, res, ov = best
        rec.update(overlap=ov, med=res.info["med"])
        if ov < self.min_overlap or res.info["med"] > self.max_med:
            rec["why"] = "fitness"
            return None
        wt = np.linalg.eigvalsh(res.H[3:, 3:])
        if wt[0] < self.degen_ratio * wt[-1]:
            rec["why"] = "degenerate"
            return None
        # estimated relation from the current graph: the loop may correct drift, but not by more than max_shift
        T_est = se3.inv(other.T_opt) @ kf.T_opt
        if np.linalg.norm(res.T[:3, 3] - T_est[:3, 3]) > self.max_shift:
            rec["why"] = "consistency"
            return None
        sig = np.maximum(
            self.floor,
            np.concatenate([np.full(3, 0.01), np.full(3, 0.03)])
            * (1 + 10 * res.info["med"]),
        )
        rec["ok"] = True
        return Edge(other.id, kf.id, res.T, sig, "loop")
