from __future__ import annotations

import numpy as np

from .. import se3
from ..interfaces import IDeskewer
from ..registry import register


@register("deskewer", "none")
class NoDeskew(IDeskewer):
    def __call__(self, points, frac, delta):
        return points


@register("deskewer", "motion")
class MotionDeskew(IDeskewer):
    """Each point is moved by the fraction of the sweep motion elapsed when it was fired.

    Sweep motion over the whole sweep is ``delta`` (odometry or the previous estimate); a static sweep (delta ~ I)
    is returned untouched, as in the 2-D framework ("static scans skip deskew").
    """

    def __init__(self, static_trans=1e-4, static_rot=1e-5):
        self.st, self.sr = static_trans, static_rot

    def __call__(self, points, frac, delta):
        if (
            np.linalg.norm(delta[:3, 3]) < self.st
            and np.linalg.norm(se3.log_so3(delta[:3, :3])) < self.sr
        ):
            return points
        R, t = se3.interp_delta_many(delta, frac)
        return np.einsum("nij,nj->ni", R, points) + t
