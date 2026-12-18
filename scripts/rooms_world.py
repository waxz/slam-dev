"""A feature-rich 'rooms' world (40 x 20 m): three rooms joined by doorways, with
boxes, columns and slanted obstacles, plus a closed route through both doors.

Used to test whether the lidar-only failure seen in the warehouse comes from its
featureless aisles (geometry), not from the simulator or Cartographer setup.
"""

from __future__ import annotations

import numpy as np

W, H = 40.0, 20.0


def _box(cx, cy, w, h, ang=0.0):
    c = np.array([[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]])
    r = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]])
    c = c @ r.T + [cx, cy]
    return [(*c[i], *c[(i + 1) % 4]) for i in range(4)]


def _poly(pts):
    return [(*pts[i], *pts[(i + 1) % len(pts)]) for i in range(len(pts))]


def segments() -> np.ndarray:
    s = _poly([(0, 0), (W, 0), (W, H), (0, H)])
    # partition x=13 (doors y 4-6 and 14-16) and x=27 (door y 8-10)
    s += [(13, 0, 13, 4), (13, 6, 13, 14), (13, 16, 13, 20)]
    s += [(27, 0, 27, 8), (27, 10, 27, 20)]
    # inner stub walls
    s += [(0, 10, 9, 10), (31, 10, 40, 10)]
    # obstacles: boxes, slanted boxes, columns, a triangle
    s += _box(6, 5, 2.0, 1.5, 0.4)
    s += _box(8, 16, 1.5, 3.0)
    s += _box(19, 6, 3.0, 2.0, 0.3)
    s += _box(20, 15, 2.0, 2.0, 0.7)
    s += _box(23, 11, 0.8, 0.8)
    s += _box(33, 5, 2.0, 2.0, 0.5)
    s += _box(36, 15, 3.0, 1.5, -0.3)
    s += _poly([(31, 13), (33, 13), (32, 15)])
    s += _box(5, 14, 0.8, 0.8)
    return np.array(s, float)


def route() -> np.ndarray:
    return np.array(
        [
            [3, 2],
            [10, 2],
            [10, 5],
            [16, 5],
            [16, 12],
            [24, 12.5],
            [24, 9],
            [30, 9],
            [30, 12],
            [38.5, 12],
            [38.5, 18],
            [30, 18],
            [30, 9],
            [24, 9],
            [24, 13],
            [16, 13],
            [16, 15],
            [10, 15],
            [10, 8],
            [3, 8],
            [3, 2],
        ],
        float,
    )
