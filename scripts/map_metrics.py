"""Map-quality metrics against known walls: wall thickness, ghosting, wall RMSE.

The map is the cloud of scan hits projected through a trajectory (ground truth or an
estimate). It is first rigidly aligned (2-D ICP, trimmed) to the true wall segments so
that a global offset does not count; what remains is internal inconsistency, i.e.
smearing and double walls from pose error and motion skew.

Metrics (metres unless noted):
  thickness_med / thickness_p90  per true wall segment, the spread (p95 - p5) of the
                                 signed perpendicular offsets of the hits assigned to
                                 it; median / 90th percentile over segments.
                                 Noise floor for sensor sigma s is about 3.3 s.
  rmse                           RMS distance of hits to their nearest true wall
  ghost_frac                     fraction of hits farther than 0.15 m from every wall
  double_frac                    fraction of assigned hits 0.08-0.40 m off their wall
                                 (a second, offset copy of the wall)

``deskew=True`` re-projects each beam with the trajectory pose at that beam's own
sweep time (linear interpolation), the classical pose-based motion compensation.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from evaluate import load_tum, yaw_from_quat


def interp_traj(tum: np.ndarray, t: np.ndarray) -> np.ndarray:
    """(len(t), 3) x, y, yaw of a TUM trajectory at times t (linear, yaw unwrapped)."""
    yaw = np.unwrap(yaw_from_quat(tum[:, 4:]))
    return np.c_[
        np.interp(t, tum[:, 0], tum[:, 1]),
        np.interp(t, tum[:, 0], tum[:, 2]),
        np.interp(t, tum[:, 0], yaw),
    ]


def first_pose_align(est: np.ndarray, ref: np.ndarray) -> np.ndarray:
    """Return est (TUM rows) moved so its first pose equals the reference pose at the
    same time (an estimate that starts late is pinned to where the robot really was)."""
    e0 = est[0]
    r0 = interp_traj(ref, e0[None, 0])[0]
    d = r0[2] - yaw_from_quat(e0[None, 4:])[0]
    c, s = np.cos(d), np.sin(d)
    out = est.copy()
    out[:, 1:3] = (est[:, 1:3] - e0[1:3]) @ np.array([[c, -s], [s, c]]).T + r0[:2]
    yaw = yaw_from_quat(est[:, 4:]) + d
    out[:, 6], out[:, 7] = np.sin(yaw / 2), np.cos(yaw / 2)
    out[:, 4:6] = 0
    return out


def project(sim, traj, deskew=False, stride=5, margin=0.3):
    """Scan hits in the trajectory's frame. ``sim`` is the loaded data.npz."""
    t, scans, ang = sim["t"], sim["scans"], sim["angles"]
    period = float(sim["scan_period"]) if "scan_period" in sim.files else 0.1
    n = len(ang)
    pts = []
    for i in range(0, len(t), stride):
        r = scans[i].astype(float)
        ok = np.isfinite(r) & (r < 20.0 - margin) & (r > 0.1)
        if not ok.any():
            continue
        if deskew:
            bt = (
                sim["beam_time"]
                if "beam_time" in sim.files
                else np.arange(n) / n * period
            )
            tb = t[i] + bt[ok]
            p = interp_traj(traj, tb)
        else:
            p = np.repeat(interp_traj(traj, t[i : i + 1]), ok.sum(), axis=0)
        th = p[:, 2] + ang[ok]
        pts.append(np.c_[p[:, 0] + r[ok] * np.cos(th), p[:, 1] + r[ok] * np.sin(th)])
    return np.vstack(pts)


def _nearest_exact(points, segs):
    """Nearest true segment by brute force (reference for _nearest): index, distance, signed offset, fraction."""
    a, b = segs[:, :2], segs[:, 2:]
    ab = b - a
    L2 = (ab**2).sum(1)
    out_i = np.empty(len(points), int)
    out_d = np.empty(len(points))
    out_s = np.empty(len(points))
    out_u = np.empty(len(points))
    for k in range(0, len(points), 20000):
        p = points[k : k + 20000]
        ap = p[:, None, :] - a[None]
        u = np.clip((ap * ab[None]).sum(2) / L2[None], 0, 1)
        proj = a[None] + u[..., None] * ab[None]
        d = np.linalg.norm(p[:, None, :] - proj, axis=2)
        j = d.argmin(1)
        r = np.arange(len(p))
        out_i[k : k + 20000], out_d[k : k + 20000] = j, d[r, j]
        cross = ab[j, 0] * ap[r, j, 1] - ab[j, 1] * ap[r, j, 0]
        out_s[k : k + 20000] = np.sign(cross) * d[r, j]
        out_u[k : k + 20000] = u[r, j]
    return out_i, out_d, out_s, out_u


_TREES: dict = {}


def _nearest(points, segs, step=0.01, k=8):
    """Nearest true segment: index, distance, signed offset, along-segment fraction.

    k-d tree over wall samples every ``step`` m: the segments of the k nearest samples are the candidates, and the
    exact point-to-segment distance picks among them. O(n log m) instead of O(n m); matches the brute force except
    where two walls are within ``step`` / 2 of equally near (checked in test_map_metrics).
    """
    from scipy.spatial import cKDTree

    key = (segs.shape, float(segs.sum()), step)
    if key not in _TREES:
        L = np.hypot(segs[:, 2] - segs[:, 0], segs[:, 3] - segs[:, 1])
        cnt = np.maximum(2, np.ceil(L / step).astype(int) + 1)
        sid = np.repeat(np.arange(len(segs)), cnt)
        u = np.concatenate([np.linspace(0, 1, c) for c in cnt])
        S = segs[sid, :2] + u[:, None] * (segs[sid, 2:] - segs[sid, :2])
        _TREES.clear()
        _TREES[key] = (cKDTree(S), sid)
    tree, sid = _TREES[key]
    k = min(k, len(sid))
    _, ii = tree.query(points, k=k)
    cand = sid[ii.reshape(len(points), k)]  # (n, k) segment ids
    a, b = segs[cand, :2], segs[cand, 2:]
    ab = b - a
    ap = points[:, None, :] - a
    u = np.clip((ap * ab).sum(2) / np.maximum((ab**2).sum(2), 1e-12), 0, 1)
    d = np.linalg.norm(ap - u[..., None] * ab, axis=2)
    j = d.argmin(1)
    r = np.arange(len(points))
    cross = ab[r, j, 0] * ap[r, j, 1] - ab[r, j, 1] * ap[r, j, 0]
    return cand[r, j], d[r, j], np.sign(cross) * d[r, j], u[r, j]


def align_to_walls(points, segs, iters=20, trim=0.5):
    """Trimmed point-to-segment ICP (2-D rigid). Returns aligned points."""
    p = points.copy()
    for _ in range(iters):
        idx, d, _, u = _nearest(p, segs)
        m = d < trim
        if m.sum() < 20:
            break
        a, b = segs[idx[m], :2], segs[idx[m], 2:]
        q = a + u[m, None] * (b - a)
        pm, qm = p[m].mean(0), q.mean(0)
        H = (p[m] - pm).T @ (q - qm)
        U, _, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[-1] *= -1
            R = Vt.T @ U.T
        p = (p - pm) @ R.T + qm
    return p


def wall_metrics(points, segs, band=0.4, min_pts=30, min_len=1.0):
    p = align_to_walls(points, segs)
    idx, d, s, u = _nearest(p, segs)
    L = np.linalg.norm(segs[:, 2:] - segs[:, :2], axis=1)
    ok = (d < band) & (u > 0.1) & (u < 0.9) & (L[idx] >= min_len)
    widths = []
    for j in np.unique(idx[ok]):
        m = ok & (idx == j)
        if m.sum() >= min_pts:
            widths.append(np.percentile(s[m], 95) - np.percentile(s[m], 5))
    widths = np.array(widths) if widths else np.array([np.nan])
    return {
        "thickness_med": float(np.median(widths)),
        "thickness_p90": float(np.percentile(widths, 90)),
        "rmse": float(np.sqrt((d[d < band] ** 2).mean())),
        "ghost_frac": float((d > 0.15).mean()),
        "double_frac": float(((d > 0.08) & (d < band)).sum() / max(ok.sum(), 1)),
        "n_points": len(p),
        "n_walls": int(np.isfinite(widths).sum()),
    }


def evaluate_map(sim_dir, traj_tum=None, deskew=False, stride=5, align_first=True):
    sim = np.load(Path(sim_dir) / "data.npz")
    gt = load_tum(Path(sim_dir) / "gt.tum")
    traj = gt if traj_tum is None else load_tum(traj_tum)
    if traj_tum is not None and align_first:
        traj = first_pose_align(traj, gt)
    pts = project(sim, traj, deskew=deskew, stride=stride)
    return wall_metrics(pts, sim["segs"])


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("sim_dir")
    ap.add_argument("--est", help="TUM trajectory (default: ground truth)")
    ap.add_argument("--deskew", action="store_true")
    ap.add_argument("--stride", type=int, default=5)
    a = ap.parse_args()
    print(json.dumps(evaluate_map(a.sim_dir, a.est, a.deskew, a.stride), indent=2))
