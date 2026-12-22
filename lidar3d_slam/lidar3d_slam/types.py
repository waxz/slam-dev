"""Data passed between the modules (all poses are 4x4 matrices)."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Frame:
    """One lidar sweep with the synchronous side data a front end may use.

    points   (N,3) in the lidar/body frame at each point's own time
    frac     (N,)  fire time of each point as a fraction of the sweep, 0 = sweep start
    odom     4x4 odometry motion from this sweep's start to the next one's (None for the last frame)
    gravity  (roll, pitch) measured by the IMU at the sweep start, or None
    """

    index: int
    stamp: float
    points: np.ndarray
    frac: np.ndarray
    odom: np.ndarray | None = None
    gravity: np.ndarray | None = None


@dataclass
class MatchOut:
    T: np.ndarray
    ok: bool = False
    rms: float = 0.0
    n_eff: int = 0
    iters: int = 0
    H: np.ndarray = field(
        default_factory=lambda: np.zeros((6, 6))
    )  # (rot, trans) information, unscaled
    degenerate: bool = False
    info: dict = field(default_factory=dict)


@dataclass
class Keyframe:
    id: int
    frame_index: int
    stamp: float
    T_odom: np.ndarray  # front-end pose (never changes)
    T_opt: np.ndarray  # back-end estimate (changes)
    cloud: np.ndarray  # deskewed, downsampled, in the keyframe's own frame
    gravity: np.ndarray | None = None
    path_len: float = 0.0
    descriptor: object = None


@dataclass
class Edge:
    i: int
    j: int
    T: np.ndarray  # measured pose of j in i
    sigma: np.ndarray  # (6,) 1-sigma (rot x3, trans x3)
    kind: str = "odom"  # odom | loop
