from __future__ import annotations

import numpy as np

from ..interfaces import IPreprocessor
from ..registry import register
from ..types import Frame


def voxel_first(pts: np.ndarray, size: float) -> np.ndarray:
    """Indices of one point per voxel (the first one), deterministic."""
    k = np.floor(pts / size).astype(np.int64) + (1 << 20)
    key = (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]
    _, idx = np.unique(key, return_index=True)
    return np.sort(idx)


def voxel_centroid(pts: np.ndarray, size: float) -> np.ndarray:
    k = np.floor(pts / size).astype(np.int64) + (1 << 20)
    key = (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]
    _, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
    out = np.zeros((len(cnt), 3))
    np.add.at(out, inv, pts)
    return out / cnt[:, None]


@register("preprocessor", "voxel")
class VoxelPreprocessor(IPreprocessor):
    def __init__(self, voxel=0.3, rmin=0.8, rmax=25.0):
        self.voxel, self.rmin, self.rmax = voxel, rmin, rmax

    def __call__(self, frame: Frame):
        r = np.linalg.norm(frame.points, axis=1)
        m = (r > self.rmin) & (r < self.rmax)
        p, f = frame.points[m], frame.frac[m]
        idx = voxel_first(p, self.voxel)
        return p[idx], f[idx]
