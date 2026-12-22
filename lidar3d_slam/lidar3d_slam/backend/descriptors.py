from __future__ import annotations

import numpy as np


class ScanContext:
    """Polar max-height image (rings x sectors) of a keyframe cloud, plus its yaw-invariant ring key."""

    def __init__(self, n_ring=20, n_sector=60, rmax=25.0, z_off=2.0):
        self.nr, self.ns, self.rmax, self.z_off = n_ring, n_sector, rmax, z_off

    def compute(self, cloud: np.ndarray):
        r = np.hypot(cloud[:, 0], cloud[:, 1])
        m = r < self.rmax
        ri = np.minimum((r[m] / self.rmax * self.nr).astype(int), self.nr - 1)
        th = np.arctan2(cloud[m, 1], cloud[m, 0]) % (2 * np.pi)
        si = np.minimum((th / (2 * np.pi) * self.ns).astype(int), self.ns - 1)
        img = np.zeros((self.nr, self.ns))
        np.maximum.at(img, (ri, si), cloud[m, 2] + self.z_off)
        return img, img.mean(axis=1)

    @staticmethod
    def distance(a: np.ndarray, b: np.ndarray):
        """(distance, best column shift of b towards a): mean cosine distance of the aligned columns."""
        na = np.linalg.norm(a, axis=0)
        best, shift = 2.0, 0
        for s in range(a.shape[1]):
            bs = np.roll(b, s, axis=1)
            nb = np.linalg.norm(bs, axis=0)
            ok = (na > 0) & (nb > 0)
            if ok.sum() < 0.3 * a.shape[1]:
                continue
            d = 1.0 - np.sum(a[:, ok] * bs[:, ok], axis=0) / (na[ok] * nb[ok])
            dm = d.mean()
            if dm < best:
                best, shift = dm, s
        return best, shift
