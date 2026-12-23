from __future__ import annotations

from collections import deque

import numpy as np
from scipy.spatial import cKDTree

from ..interfaces import ILocalMap
from ..registry import register
from .preprocess import voxel_centroid


@register("local_map", "window")
class WindowMap(ILocalMap):
    """The last ``n_scans`` inserted sweeps, voxel-merged, with a k-d tree rebuilt on each insertion.

    A sweep is inserted only after the robot moved ``min_dist`` or turned ``min_angle`` since the previous
    insertion, so standing still does not fill the map with copies of one view.
    """

    def __init__(
        self, n_scans=30, voxel=0.2, min_dist=0.3, min_angle_deg=5.0, radius=35.0
    ):
        self.n, self.voxel = n_scans, voxel
        self.min_dist, self.min_angle = min_dist, np.deg2rad(min_angle_deg)
        self.radius = radius
        self.clouds: deque = deque(maxlen=n_scans)
        self.points = np.zeros((0, 3))
        self.tree = None
        self.last_T = None

    def empty(self):
        return self.tree is None

    def wants(self, T):
        if self.last_T is None:
            return True
        d = np.linalg.norm(T[:3, 3] - self.last_T[:3, 3])
        c = np.clip((np.trace(self.last_T[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)
        return d > self.min_dist or np.arccos(c) > self.min_angle

    def insert(self, pts_world, T):
        if not self.wants(T):
            return False
        self.clouds.append(pts_world)
        self.last_T = T.copy()
        P = np.vstack(self.clouds)
        P = P[np.linalg.norm(P - T[:3, 3], axis=1) < self.radius]
        self.points = voxel_centroid(P, self.voxel)
        self.tree = cKDTree(self.points)
        return True
