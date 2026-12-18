"""Trajectory evaluation shared by every framework: ATE and RPE on TUM files.

TUM format: ``t x y z qx qy qz qw`` per line. 2-D trajectories may use z=0 and
a yaw-only quaternion. All frameworks are scored by this same code, after the same
time association and alignment, so differences are not scoring artefacts.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def load_tum(path: str | Path) -> np.ndarray:
    a = np.loadtxt(path, comments="#", ndmin=2)
    if a.shape[1] != 8:
        raise ValueError(f"{path}: expected 8 columns, got {a.shape[1]}")
    return a[np.argsort(a[:, 0])]


def yaw_from_quat(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q.T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def associate(est: np.ndarray, ref: np.ndarray, max_dt: float = 0.02):
    """Nearest-timestamp matches, each reference pose used at most once."""
    idx = np.searchsorted(ref[:, 0], est[:, 0])
    pairs, used = [], set()
    for i, j in enumerate(idx):
        cands = [k for k in (j - 1, j) if 0 <= k < len(ref)]
        k = min(cands, key=lambda c: abs(ref[c, 0] - est[i, 0]))
        if abs(ref[k, 0] - est[i, 0]) <= max_dt and k not in used:
            pairs.append((i, k))
            used.add(k)
    if len(pairs) < 3:
        raise ValueError("fewer than 3 time-associated poses")
    i, k = map(np.array, zip(*pairs, strict=True))
    return est[i], ref[k]


def umeyama(src: np.ndarray, dst: np.ndarray, with_scale: bool = False):
    """Least-squares R, t, s with dst ≈ s R src + t (rows are points)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    s0, d0 = src - mu_s, dst - mu_d
    u, d, vt = np.linalg.svd(d0.T @ s0 / len(src))
    S = np.eye(src.shape[1])
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        S[-1, -1] = -1
    R = u @ S @ vt
    s = (d * S.diagonal()).sum() / s0.var(0).sum() if with_scale else 1.0
    return R, mu_d - s * R @ mu_s, s


def ate(est: np.ndarray, ref: np.ndarray, align: str = "se3", max_dt: float = 0.02):
    """Absolute trajectory error (m). align: 'se3' (default), 'first' or 'none'.

    'first' aligns only the first pose (the honest choice when a method is meant to
    start at a known pose); 'se3' is the usual best-fit alignment.
    """
    e, r = associate(est, ref, max_dt)
    pe, pr = e[:, 1:4], r[:, 1:4]
    if align == "se3":
        R, t, _ = umeyama(pe, pr)
        pe = pe @ R.T + t
    elif align == "first":
        ye, yr = yaw_from_quat(e[:1, 4:])[0], yaw_from_quat(r[:1, 4:])[0]
        d = yr - ye
        R = np.array([[np.cos(d), -np.sin(d), 0], [np.sin(d), np.cos(d), 0], [0, 0, 1]])
        pe = (pe - pe[0]) @ R.T + pr[0]
    err = np.linalg.norm(pe - pr, axis=1)
    return {
        "n": len(err),
        "ate_rmse": float(np.sqrt((err**2).mean())),
        "ate_mean": float(err.mean()),
        "ate_max": float(err.max()),
        "final_err": float(err[-1]),
    }


def rpe(est: np.ndarray, ref: np.ndarray, delta_m: float = 5.0, max_dt: float = 0.02):
    """Relative translational error per ``delta_m`` metres travelled (no alignment),
    plus relative yaw error in deg. Reported as % of distance and rmse metres."""
    e, r = associate(est, ref, max_dt)
    step = np.r_[0, np.linalg.norm(np.diff(r[:, 1:4], axis=0), axis=1).cumsum()]
    ye, yr = yaw_from_quat(e[:, 4:]), yaw_from_quat(r[:, 4:])
    errs, yerrs = [], []
    for i in range(len(r)):
        j = np.searchsorted(step, step[i] + delta_m)
        if j >= len(r):
            break
        c, s_ = np.cos(-ye[i]), np.sin(-ye[i])
        de = np.array([[c, -s_], [s_, c]]) @ (e[j, 1:3] - e[i, 1:3])
        c, s_ = np.cos(-yr[i]), np.sin(-yr[i])
        dr = np.array([[c, -s_], [s_, c]]) @ (r[j, 1:3] - r[i, 1:3])
        errs.append(np.linalg.norm(de - dr))
        dy = (ye[j] - ye[i]) - (yr[j] - yr[i])
        yerrs.append(abs(np.arctan2(np.sin(dy), np.cos(dy))))
    if not errs:
        return {
            "rpe_rmse": float("nan"),
            "rpe_pct": float("nan"),
            "rpe_yaw_deg": float("nan"),
        }
    errs = np.array(errs)
    return {
        "rpe_rmse": float(np.sqrt((errs**2).mean())),
        "rpe_pct": float(100 * errs.mean() / delta_m),
        "rpe_yaw_deg": float(np.degrees(np.mean(yerrs))),
    }


def completeness(est: np.ndarray, ref: np.ndarray) -> float:
    """Fraction of the reference time span covered by the estimate (failure signal)."""
    span = ref[-1, 0] - ref[0, 0]
    return float(np.clip((est[-1, 0] - est[0, 0]) / span, 0, 1)) if span > 0 else 0.0


def evaluate(est_path, ref_path, delta_m=5.0, max_dt=0.02) -> dict:
    est, ref = load_tum(est_path), load_tum(ref_path)
    out = {"completeness": completeness(est, ref)}
    out.update({f"{k}": v for k, v in ate(est, ref, "se3", max_dt).items()})
    out["ate_first_aligned_rmse"] = ate(est, ref, "first", max_dt)["ate_rmse"]
    out.update(rpe(est, ref, delta_m, max_dt))
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("est")
    ap.add_argument("ref")
    ap.add_argument("--delta", type=float, default=5.0)
    ap.add_argument("--max-dt", type=float, default=0.02)
    a = ap.parse_args()
    print(json.dumps(evaluate(a.est, a.ref, a.delta, a.max_dt), indent=2))
