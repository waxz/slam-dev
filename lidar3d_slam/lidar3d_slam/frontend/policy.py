from __future__ import annotations

import numpy as np

from ..interfaces import IKeyframePolicy
from ..registry import register


@register("keyframe_policy", "dist_angle")
class DistAngle(IKeyframePolicy):
    """A keyframe every ``dist`` metres or ``angle_deg`` degrees (turning in place also makes one)."""

    def __init__(self, dist=1.0, angle_deg=15.0):
        self.dist, self.angle = dist, np.deg2rad(angle_deg)

    def want(self, T, last_T):
        if last_T is None:
            return True
        d = np.linalg.norm(T[:3, 3] - last_T[:3, 3])
        c = np.clip((np.trace(last_T[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)
        return d > self.dist or np.arccos(c) > self.angle
