from __future__ import annotations

import numpy as np

from ..interfaces import IOdometry
from ..registry import register
from ..types import Frame


@register("odometry", "wheel")
class WheelOdometry(IOdometry):
    """Uses the sweep's odometry measurement; falls back to the last estimate when it is missing."""

    def __init__(self):
        self.last = np.eye(4)

    def delta(self, frame: Frame):
        return frame.odom if frame.odom is not None else self.last

    def feedback(self, frame, estimated_delta):
        self.last = estimated_delta


@register("odometry", "constvel")
class ConstantVelocity(IOdometry):
    """No odometry: the previous interval's estimated motion repeats."""

    def __init__(self):
        self.last = np.eye(4)

    def delta(self, frame):
        return self.last

    def feedback(self, frame, estimated_delta):
        self.last = estimated_delta


@register("odometry", "none")
class NoOdometry(IOdometry):
    def delta(self, frame):
        return np.eye(4)
