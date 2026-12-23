"""Trajectory metrics: ATE after rigid alignment, ATE with the first pose aligned, relative error."""

from __future__ import annotations

import numpy as np

from . import se3


def umeyama(src: np.ndarray, dst: np.ndarray):
    """Rigid (R, t) minimising |R src + t - dst|."""
    ms, md = src.mean(0), dst.mean(0)
    C = (dst - md).T @ (src - ms) / len(src)
    U, _, Vt = np.linalg.svd(C)
    S = np.eye(3)
    if np.linalg.det(U @ Vt) < 0:
        S[2, 2] = -1
    R = U @ S @ Vt
    return R, md - R @ ms


def ate(est, gt):
    """(first-pose-aligned RMSE, best-rigid RMSE) in metres for lists of 4x4 poses."""
    E = np.array([p[:3, 3] for p in est])
    G = np.array([p[:3, 3] for p in gt])
    A = gt[0] @ se3.inv(est[0])
    first = np.sqrt(np.mean(np.sum((E @ A[:3, :3].T + A[:3, 3] - G) ** 2, axis=1)))
    R, t = umeyama(E, G)
    rigid = np.sqrt(np.mean(np.sum((E @ R.T + t - G) ** 2, axis=1)))
    return float(first), float(rigid)


def rpe(est, gt, step=50):
    """Mean translational / rotational error of relative motion over ``step`` sweeps (drift per segment)."""
    et, er = [], []
    for i in range(0, len(est) - step, step):
        d_est = se3.inv(est[i]) @ est[i + step]
        d_gt = se3.inv(gt[i]) @ gt[i + step]
        e = se3.inv(d_gt) @ d_est
        et.append(np.linalg.norm(e[:3, 3]))
        er.append(np.degrees(np.linalg.norm(se3.log_so3(e[:3, :3]))))
    return float(np.mean(et)), float(np.mean(er))


def end_error(est, gt):
    """Distance between the first-pose-aligned end pose and the true end pose (loop-closure drift)."""
    A = gt[0] @ se3.inv(est[0])
    return float(np.linalg.norm((A @ est[-1])[:3, 3] - gt[-1][:3, 3]))
