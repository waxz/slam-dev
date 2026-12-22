"""Plugin interfaces. Swap one stage at a time to attribute a difference to that stage.

Front end                                   Back end
  IPreprocessor  filter / downsample          IDetector   loop candidates from the keyframes
  IOdometry      motion prior per sweep       IVerifier   accept / reject a candidate, give the relative pose
  IDeskewer      undistort a sweep            IOptimizer  pose-graph solve
  IScanMatcher   scan -> local map pose
  ILocalMap      the map the matcher uses
  IKeyframePolicy  when the back end gets a keyframe
"""

from __future__ import annotations

from abc import ABC, abstractmethod

import numpy as np

from .types import Edge, Frame, Keyframe, MatchOut


class IPreprocessor(ABC):
    @abstractmethod
    def __call__(self, frame: Frame) -> tuple[np.ndarray, np.ndarray]:
        """Return (points, frac) after crop and downsampling."""


class IOdometry(ABC):
    @abstractmethod
    def delta(self, frame: Frame) -> np.ndarray:
        """Predicted motion over this sweep (body frame at its start), 4x4."""

    def feedback(self, frame: Frame, estimated_delta: np.ndarray) -> None:  # noqa: B027
        """The front end's own estimate of the motion from the previous sweep to this one."""


class IDeskewer(ABC):
    @abstractmethod
    def __call__(
        self, points: np.ndarray, frac: np.ndarray, delta: np.ndarray
    ) -> np.ndarray:
        """Points in the body frame at the sweep start, given the sweep motion ``delta``."""


class ILocalMap(ABC):
    @abstractmethod
    def empty(self) -> bool: ...

    @abstractmethod
    def insert(self, pts_world: np.ndarray, T: np.ndarray) -> None: ...


class IScanMatcher(ABC):
    @abstractmethod
    def match(self, pts: np.ndarray, T0: np.ndarray, lmap: ILocalMap) -> MatchOut:
        """Pose of the (deskewed) sweep in the map frame, starting from ``T0``."""


class IKeyframePolicy(ABC):
    @abstractmethod
    def want(self, T: np.ndarray, last_T: np.ndarray | None) -> bool: ...


class IDetector(ABC):
    @abstractmethod
    def add(self, kf: Keyframe) -> None: ...

    @abstractmethod
    def candidates(
        self, kf: Keyframe, keyframes: list[Keyframe]
    ) -> list[tuple[int, np.ndarray]]:
        """(keyframe id, initial guess of the pose of ``kf`` in that keyframe), best first."""


class IVerifier(ABC):
    @abstractmethod
    def verify(
        self,
        kf: Keyframe,
        other: Keyframe,
        T_init: np.ndarray,
        keyframes: list[Keyframe],
    ) -> Edge | None: ...


class IOptimizer(ABC):
    @abstractmethod
    def solve(
        self, poses: list[np.ndarray], edges: list[Edge], priors: list
    ) -> list[np.ndarray]: ...
