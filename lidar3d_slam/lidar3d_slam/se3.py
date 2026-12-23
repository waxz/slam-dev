"""Minimal SE(3) helpers on 4x4 matrices.

Perturbations use the decoupled form ``Exp(w, v) = (Exp_so3(w), v)``; applied on the left of a pose it is
``T' = (Exp(w) R, Exp(w) t + v)``, which is the first-order model the ICP and the pose graph linearise.
"""

from __future__ import annotations

import numpy as np


def hat(w):
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


def exp_so3(w):
    th = float(np.linalg.norm(w))
    K = hat(w)
    if th < 1e-9:
        return np.eye(3) + K
    return np.eye(3) + np.sin(th) / th * K + (1 - np.cos(th)) / th**2 * K @ K


def log_so3(R):
    c = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    th = np.arccos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if th < 1e-7:
        return 0.5 * v
    if np.pi - th < 1e-5:  # near pi: use the symmetric part
        A = (R + np.eye(3)) / 2.0
        k = int(np.argmax(np.diag(A)))
        axis = A[:, k] / np.sqrt(max(A[k, k], 1e-12))
        axis /= np.linalg.norm(axis)
        if np.dot(axis, v) < 0:
            axis = -axis
        return th * axis
    return th / (2.0 * np.sin(th)) * v


def make(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def log(T):
    """(rotation vector, translation) of a pose, 6-vector."""
    return np.concatenate([log_so3(T[:3, :3]), T[:3, 3]])


def exp(xi):
    return make(exp_so3(xi[:3]), xi[3:])


def perturb(T, d):
    """Left perturbation ``Exp(d) * T`` in the decoupled form."""
    R = exp_so3(d[:3])
    return make(R @ T[:3, :3], R @ T[:3, 3] + d[3:])


def rpy(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (
        np.cos(roll),
        np.sin(roll),
        np.cos(pitch),
        np.sin(pitch),
        np.cos(yaw),
        np.sin(yaw),
    )
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def to_rpy(R):
    pitch = -np.arcsin(np.clip(R[2, 0], -1, 1))
    roll = np.arctan2(R[2, 1], R[2, 2])
    yaw = np.arctan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


def interp_delta(delta, s):
    """Fraction ``s`` of a relative motion (decoupled form): rotation by s*log(R), translation s*t."""
    return make(exp_so3(s * log_so3(delta[:3, :3])), s * delta[:3, 3])


def interp_delta_many(delta, s):
    """Rotations and translations for many fractions at once: ((n,3,3), (n,3))."""
    w = log_so3(delta[:3, :3])
    th = np.linalg.norm(w)
    s = np.asarray(s, float)
    if th < 1e-9:
        R = np.broadcast_to(np.eye(3), (len(s), 3, 3)).copy()
        K = hat(w)
        R += s[:, None, None] * K
    else:
        a = s * th
        K = hat(w / th)
        R = (
            np.eye(3)[None]
            + np.sin(a)[:, None, None] * K[None]
            + (1 - np.cos(a))[:, None, None] * (K @ K)[None]
        )
    return R, s[:, None] * delta[:3, 3][None]


def transform(T, pts):
    return pts @ T[:3, :3].T + T[:3, 3]
