from __future__ import annotations

import numpy as np

from .. import se3
from ..interfaces import IDetector
from ..registry import register
from ..types import Keyframe
from .descriptors import ScanContext


@register("detector", "radius")
class RadiusDetector(IDetector):
    """Older keyframes within ``radius`` of the current estimate and at least ``min_path`` of travel earlier."""

    def __init__(self, radius=6.0, min_path=40.0, max_cand=2):
        self.radius, self.min_path, self.max_cand = radius, min_path, max_cand

    def add(self, kf):
        pass

    def candidates(self, kf, keyframes):
        old = [k for k in keyframes if kf.path_len - k.path_len > self.min_path]
        if not old:
            return []
        P = np.array([k.T_opt[:3, 3] for k in old])
        d = np.linalg.norm(P - kf.T_opt[:3, 3], axis=1)
        order = np.argsort(d)[: self.max_cand]
        return [
            (old[i].id, se3.inv(old[i].T_opt) @ kf.T_opt)
            for i in order
            if d[i] < self.radius
        ]


@register("detector", "scancontext")
class ScanContextDetector(IDetector):
    """Place recognition by Scan Context: ring-key retrieval, then column-shift distance; gives a yaw guess."""

    def __init__(self, threshold=0.25, min_path=40.0, n_retrieve=8, max_cand=2, **sc):
        self.sc = ScanContext(**sc)
        self.threshold, self.min_path = threshold, min_path
        self.n_retrieve, self.max_cand = n_retrieve, max_cand
        self.imgs: dict[int, np.ndarray] = {}
        self.keys: dict[int, np.ndarray] = {}

    def add(self, kf: Keyframe):
        img, key = self.sc.compute(kf.cloud)
        self.imgs[kf.id], self.keys[kf.id] = img, key
        kf.descriptor = img

    def candidates(self, kf, keyframes):
        ids = [
            k.id
            for k in keyframes
            if kf.path_len - k.path_len > self.min_path and k.id in self.keys
        ]
        if not ids:
            return []
        K = np.array([self.keys[i] for i in ids])
        d = np.linalg.norm(K - self.keys[kf.id], axis=1)
        top = np.argsort(d)[: self.n_retrieve]
        scored = []
        for t in top:
            dist, shift = ScanContext.distance(self.imgs[kf.id], self.imgs[ids[t]])
            if dist < self.threshold:
                scored.append((dist, ids[t], shift))
        scored.sort()
        out = []
        for _dist, j, shift in scored[: self.max_cand]:
            # kf's column c matches other's column c - shift: yaw of kf in other is shift sectors (guess, sign checked
            # by the verifier trying both)
            yaw = shift * 2 * np.pi / self.sc.ns
            out.append((j, se3.make(se3.rpy(0, 0, yaw), [0, 0, 0])))
        return out


@register("detector", "combined")
class CombinedDetector(IDetector):
    """Position candidates first (the estimate says we are back), then place-recognition ones (it may be lost)."""

    def __init__(self, radius=None, scancontext=None, max_cand=3):
        self.parts = [
            RadiusDetector(**(radius or {})),
            ScanContextDetector(**(scancontext or {})),
        ]
        self.max_cand = max_cand

    def add(self, kf):
        for p in self.parts:
            p.add(kf)

    def candidates(self, kf, keyframes):
        seen, out = set(), []
        for p in self.parts:
            for j, T in p.candidates(kf, keyframes):
                if j not in seen:
                    seen.add(j)
                    out.append((j, T))
        return out[: self.max_cand]
