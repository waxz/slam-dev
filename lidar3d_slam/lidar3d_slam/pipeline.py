"""The SLAM pipeline: wires the front-end modules and the optional back end from a config dict."""

from __future__ import annotations

import time
from dataclasses import dataclass, field

import numpy as np

from . import backend as _backend  # noqa: F401  (registers the modules)
from . import frontend as _frontend  # noqa: F401
from . import se3
from .backend import PoseGraphBackend
from .frontend.preprocess import voxel_centroid
from .registry import build
from .types import Frame

DEFAULT = {
    "preprocessor": ("voxel", {}),
    "odometry": ("wheel", {}),
    "deskewer": ("motion", {}),
    "matcher": ("p2plane", {}),
    "local_map": ("window", {}),
    "keyframe_policy": ("dist_angle", {}),
}


@dataclass
class Result:
    poses: list = field(
        default_factory=list
    )  # front-end pose of every sweep (start of sweep)
    poses_opt: list = field(
        default_factory=list
    )  # same, corrected by the back end after the final solve
    timing: dict = field(default_factory=dict)
    info: list = field(default_factory=list)


class SlamPipeline:
    def __init__(
        self,
        modules: dict | None = None,
        backend: dict | bool | None = None,
        deskew_passes=1,
        max_correction=(1.0, 0.35),
        lost="stop",
        init_speed_max=0.0,
    ):
        cfg = dict(DEFAULT)
        for k, v in (modules or {}).items():
            cfg[k] = v if isinstance(v, tuple) else (v, {})
        self.pre = build(
            "preprocessor", cfg["preprocessor"][0], **cfg["preprocessor"][1]
        )
        self.odom = build("odometry", cfg["odometry"][0], **cfg["odometry"][1])
        self.deskew = build("deskewer", cfg["deskewer"][0], **cfg["deskewer"][1])
        self.matcher = build("matcher", cfg["matcher"][0], **cfg["matcher"][1])
        self.lmap = build("local_map", cfg["local_map"][0], **cfg["local_map"][1])
        self.policy = build(
            "keyframe_policy", cfg["keyframe_policy"][0], **cfg["keyframe_policy"][1]
        )
        self.backend = (
            PoseGraphBackend(**(backend if isinstance(backend, dict) else {}))
            if backend
            else None
        )
        self.passes = deskew_passes
        self.max_corr = max_correction  # a match further than this (m, rad) from the prediction is rejected
        self.rejected = 0
        self.init_speed_max = init_speed_max  # >0: the second sweep tries forward steps 0..max (m) and keeps the best fit
        self.lost = lost  # when the match is lost: "stop" (assume at rest) or "coast" (keep the predicted motion)
        self.T = None
        self.prev_frame = None
        self.last_kf_T = None
        self.res = Result()
        self.kf_of_frame: dict[int, int] = {}

    def process(self, frame: Frame):
        t0 = time.perf_counter()
        pts, frac = self.pre(frame)
        first = not self.res.poses
        if first:  # gravity-aligned start: the world z axis is up, yaw 0
            g = frame.gravity if frame.gravity is not None else np.zeros(2)
            T = se3.make(se3.rpy(g[0], g[1], 0.0), np.zeros(3))
        else:
            # previous start pose carried forward by the previous sweep's motion, asked of the odometry module now
            # (after its feedback), so a velocity-based module predicts with the latest estimate
            T = self.T @ self.odom.delta(self.prev_frame)
        delta = self.odom.delta(
            frame
        )  # motion over this sweep (deskew) from the odometry module
        self.prev_frame = frame
        out = None
        body = self.deskew(pts, frac, delta)
        if not self.lmap.empty():
            T_pred = T
            if (
                self.init_speed_max > 0 and len(self.res.poses) == 1
            ):  # no velocity yet: pick the best first step
                best = None
                for x in np.arange(0.0, self.init_speed_max + 1e-9, 0.2):
                    o = self.matcher.match(
                        body, T @ se3.make(np.eye(3), [x, 0, 0]), self.lmap
                    )
                    if o.ok and (best is None or o.info["med"] < best[1].info["med"]):
                        best = (x, o)
                if best is not None:
                    T = T @ se3.make(np.eye(3), [best[0], 0, 0])
                    T_pred = T
            out = self.matcher.match(body, T, self.lmap)
            if out.ok and self._plausible(T_pred, out.T):
                T = out.T
            else:
                out.ok = False
                self.rejected += 1
            for _ in range(
                self.passes - 1
            ):  # re-deskew with the estimated motion, match again
                if not out.ok:
                    break
                body = self.deskew(pts, frac, se3.inv(self.T) @ T)
                out = self.matcher.match(body, T, self.lmap)
                if out.ok and self._plausible(T_pred, out.T):
                    T = out.T
        step = np.eye(4) if first else se3.inv(self.T) @ T
        if out is not None and not out.ok:
            step = np.eye(
                4
            )  # lost the map: assume stopped rather than extrapolate a wrong velocity
        self.odom.feedback(frame, step)
        self.T = T
        self.lmap.insert(se3.transform(T, body), T)
        if self.backend is not None and self.policy.want(T, self.last_kf_T):
            kf = self.backend.add_keyframe(
                frame.index, frame.stamp, T, voxel_centroid(body, 0.4), frame.gravity
            )
            self.kf_of_frame[frame.index] = kf.id
            self.last_kf_T = T.copy()
        self.res.poses.append(T.copy())
        self.res.info.append(
            {
                "ms": 1e3 * (time.perf_counter() - t0),
                "rms": getattr(out, "rms", 0.0),
                "n": getattr(out, "n_eff", 0),
                "degenerate": bool(getattr(out, "degenerate", False)),
            }
        )
        return T

    def _plausible(self, T_pred, T):
        d = se3.inv(T_pred) @ T
        return (
            np.linalg.norm(d[:3, 3]) < self.max_corr[0]
            and np.linalg.norm(se3.log_so3(d[:3, :3])) < self.max_corr[1]
        )

    def finalize(self):
        """Run the back end's final solve and re-express every sweep's pose through its keyframe's correction."""
        self.res.poses_opt = [p.copy() for p in self.res.poses]
        if self.backend is None or not self.backend.kfs:
            return self.res
        self.backend.finalize()
        kfs = self.backend.kfs
        # correction of the nearest preceding keyframe applied to each sweep (smooth enough at 1 m spacing)
        fi = [k.frame_index for k in kfs]
        corr = [k.T_opt @ se3.inv(k.T_odom) for k in kfs]
        for n, T in enumerate(self.res.poses):
            k = max(np.searchsorted(fi, n, side="right") - 1, 0)
            self.res.poses_opt[n] = corr[k] @ T
        return self.res

    def map_points(self, optimized=True, voxel=0.2):
        """Keyframe clouds in the world frame (back-end poses when ``optimized``), voxel merged."""
        if self.backend is None:
            return np.zeros((0, 3))
        P = [
            se3.transform(k.T_opt if optimized else k.T_odom, k.cloud)
            for k in self.backend.kfs
        ]
        return voxel_centroid(np.vstack(P), voxel)
