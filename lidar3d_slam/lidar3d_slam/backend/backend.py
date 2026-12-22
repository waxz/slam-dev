from __future__ import annotations

import numpy as np

from .. import se3
from ..registry import build
from ..types import Edge, Keyframe
from .optimizer import edge_residual


class PoseGraphBackend:
    """Keyframes, odometry edges from the front end, loop candidates -> verification -> robust solve.

    The front end is never touched; the back end publishes ``correction`` = map <- odom frame (as in the 2-D
    decoupled design), and its own optimised keyframe poses.
    """

    def __init__(
        self,
        detector="scancontext",
        verifier="icp",
        optimizer="lm",
        detector_cfg=None,
        verifier_cfg=None,
        optimizer_cfg=None,
        confirm_window=4,
        confirm_tol=(0.6, 0.06),  # metres, radians
        odom_sigma_t=(0.02, 0.01),  # floor, per metre
        odom_sigma_r=(0.004, 0.01),  # floor, per radian
        use_gravity=True,
        max_loop_chi=4.0,
        chain_gate=5.0,
    ):
        self.detector = build("detector", detector, **(detector_cfg or {}))
        self.verifier = build("verifier", verifier, **(verifier_cfg or {}))
        self.optimizer = build("optimizer", optimizer, **(optimizer_cfg or {}))
        self.kfs: list[Keyframe] = []
        self.edges: list[Edge] = []
        self.pending: list[Edge] = []
        self.loops: list[Edge] = []
        self.window, self.tol = confirm_window, confirm_tol
        self.st, self.sr = odom_sigma_t, odom_sigma_r
        self.use_gravity = use_gravity
        self.max_loop_chi = max_loop_chi  # loop edges above this whitened residual (rms per axis) are dropped
        self.chain_gate = chain_gate  # a loop may differ from the odometry chain by at most this many chain sigmas
        self.dropped: list[Edge] = []
        self.correction = np.eye(4)
        self.events: list[dict] = []

    # --- keyframes ---
    def add_keyframe(self, frame_index, stamp, T_odom, cloud, gravity=None):
        if self.kfs:
            prev = self.kfs[-1]
            rel = se3.inv(prev.T_odom) @ T_odom
            path = prev.path_len + float(np.linalg.norm(rel[:3, 3]))
        else:
            path = 0.0
        kf = Keyframe(
            len(self.kfs),
            frame_index,
            stamp,
            T_odom.copy(),
            (self.correction @ T_odom),
            cloud,
            gravity,
            path,
        )
        if self.kfs:
            d = np.linalg.norm(rel[:3, 3])
            a = np.linalg.norm(se3.log_so3(rel[:3, :3]))
            sig = np.array(
                [max(self.sr[0], self.sr[1] * a)] * 3
                + [max(self.st[0], self.st[1] * d)] * 3,
                dtype=float,
            )
            self.edges.append(Edge(prev.id, kf.id, rel, sig, "odom"))
        self.kfs.append(kf)
        self.detector.add(kf)
        n_before = len(self.loops)
        self._search(kf)
        if len(self.loops) > n_before:
            self.optimize()
        return kf

    def _consistent(self, a: Edge, b: Edge):
        """Do two verified loop edges agree through the odometry chain between their endpoints?"""
        Ti, Tj = self.kfs[a.i], self.kfs[a.j]
        Ti2, Tj2 = self.kfs[b.i], self.kfs[b.j]
        pred = (
            (se3.inv(Ti.T_odom) @ Ti2.T_odom)
            @ b.T
            @ se3.inv(se3.inv(Tj.T_odom) @ Tj2.T_odom)
        )
        # a.T: pose of a.j in a.i; b maps (b.j -> b.i): compose to compare with a.T
        err = se3.inv(a.T) @ pred
        return (
            np.linalg.norm(err[:3, 3]) < self.tol[0]
            and np.linalg.norm(se3.log_so3(err[:3, :3])) < self.tol[1]
        )

    def _search(self, kf: Keyframe):
        for j, T_init in self.detector.candidates(kf, self.kfs[:-1]):
            e = self.verifier.verify(kf, self.kfs[j], T_init, self.kfs)
            if e is None:
                continue
            # held until a neighbouring candidate agrees (two independent verifications, as in the 2-D back end)
            ok = [
                p
                for p in self.pending
                if abs(p.i - e.i) <= self.window
                and abs(p.j - e.j) <= self.window
                and (p.i, p.j) != (e.i, e.j)
                and self._consistent(e, p)
            ]
            self.pending.append(e)
            if ok:
                for c in [e, *ok]:
                    if not any(c is x for x in self.loops):
                        self.loops.append(c)
                        self.events.append(
                            {"kf": kf.id, "i": c.i, "j": c.j, "event": "loop"}
                        )

    def _chain_ok(self, e: Edge):
        """Is the loop's correction within what the odometry chain between its endpoints could have drifted by?"""
        lo, hi = min(e.i, e.j), max(e.i, e.j)
        chain = [c for c in self.edges if c.kind == "odom" and lo <= c.i < hi]
        st = np.sqrt(sum(float(c.sigma[3]) ** 2 for c in chain))
        sr = np.sqrt(sum(float(c.sigma[0]) ** 2 for c in chain))
        pred = se3.inv(self.kfs[e.i].T_odom) @ self.kfs[e.j].T_odom
        err = se3.inv(pred) @ e.T
        return (
            np.linalg.norm(err[:3, 3]) < self.chain_gate * st
            and np.linalg.norm(se3.log_so3(err[:3, :3])) < self.chain_gate * sr
        )

    def optimize(self):
        for e in [e for e in self.loops if not self._chain_ok(e)]:
            self.loops = [x for x in self.loops if x is not e]
            self.dropped.append(e)
            self.events.append({"i": e.i, "j": e.j, "event": "loop dropped (chain)"})
        priors = [(k.id, k.gravity) for k in self.kfs] if self.use_gravity else []
        base = [k.T_opt for k in self.kfs]
        for _ in range(
            4
        ):  # solve, drop the worst loop edge that the rest of the graph contradicts, repeat
            new = self.optimizer.solve(
                [p.copy() for p in base], self.edges + self.loops, priors
            )
            chi = [
                float(
                    np.sqrt(
                        np.mean(edge_residual(new[e.i], new[e.j], e.T, e.sigma) ** 2)
                    )
                )
                for e in self.loops
            ]
            if not chi or max(chi) < self.max_loop_chi:
                break
            worst = self.loops.pop(int(np.argmax(chi)))
            self.dropped.append(worst)
            self.events.append(
                {"i": worst.i, "j": worst.j, "event": "loop dropped", "chi": max(chi)}
            )
        for k, T in zip(self.kfs, new, strict=False):
            k.T_opt = T
        last = self.kfs[-1]
        self.correction = last.T_opt @ se3.inv(last.T_odom)

    def finalize(self):
        if self.loops:
            self.optimize()
