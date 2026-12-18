"""Score lifelong map maintenance (ct_frontend --lifelong) against the simulator's change list (evaluation only).

    python3 eval_lifelong.py <session_seq_dir> <stored_map.f32> <updated_map.f32> [--tol 0.2]

session_seq_dir  the changed-world recording (map_sim.py --changes): changes.json, gt.tum, data.npz
stored_map.f32   the map the session started from;  updated_map.f32 (+ .log) what ct_frontend --lifelong wrote

A change counts as observed if the session's true rays reach it: a removed chunk if beams pass through its disc, an
added box if beams end on it. The stored map is a SLAM map (a few cm off the true frame), so regions get a tolerance.
  removal recall     observed removed chunks with >= 50 % of their stored map points removed
  false removal      stored points removed outside every removed chunk (% of the stored map)
  addition recall    observed boxes with an added cell within 0.35 m
  false additions    added cells farther than 0.5 m from every box
With --truth-old / --truth-new (the world point files before and after the change) every decision is also classified
against the true worlds (tolerance --tol-truth: the map's own frame error):
  removed points   truly gone (old world only) | junk (in neither: spikes, ghosts) | WRONG (still in the new world)
  added cells      new structure (new world only) | map gap (in both worlds) | WRONG (not in the new world)
Without changes.json (an unchanged world: the control) only this classification is reported.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], np.c_[a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def observed(seq, chg, every=5, bstride=4):
    with np.load(seq / "data.npz") as z:  # load once: indexing a lazy NpzFile decompresses the array every time
        d = {k: z[k] for k in ("t", "scans", "angles", "beam_time")}
    tg, G = load_tum(seq / "gt.tum")
    rem = np.array([[c["x"], c["y"]] for c in chg["removed"]]).reshape(-1, 2)
    add = np.array([[c["x"], c["y"]] for c in chg["added"]]).reshape(-1, 2)
    seen_r, seen_a = np.zeros(len(rem), bool), np.zeros(len(add), bool)
    ang, bt = d["angles"][::bstride], d["beam_time"][::bstride]
    for i in range(0, len(d["t"]), every):
        tb = d["t"][i] + bt
        px, py, pt = (np.interp(tb, tg, G[:, k]) for k in range(3))
        r = d["scans"][i, ::bstride].astype(float)
        ok = np.isfinite(r)
        ex, ey = px + np.where(ok, r, 0) * np.cos(pt + ang), py + np.where(ok, r, 0) * np.sin(pt + ang)
        for k, c in enumerate(rem):  # a beam passes through the disc (closest point of the segment inside)
            if seen_r[k]:
                continue
            vx, vy = ex - px, ey - py
            L2 = vx * vx + vy * vy + 1e-12
            s = np.clip(((c[0] - px) * vx + (c[1] - py) * vy) / L2, 0, 1)
            dd = np.hypot(px + s * vx - c[0], py + s * vy - c[1])
            seen_r[k] = np.any(ok & (dd < 0.3) & (s < 0.95))
        for k, c in enumerate(add):
            seen_a[k] = seen_a[k] or np.any(ok & (np.hypot(ex - c[0], ey - c[1]) < 0.3))
    return seen_r, seen_a


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("seq")
    ap.add_argument("stored")
    ap.add_argument("updated")
    ap.add_argument("--tol", type=float, default=0.2)
    ap.add_argument("--truth-old")
    ap.add_argument("--truth-new")
    ap.add_argument("--tol-truth", type=float, default=0.08)
    ap.add_argument("--stored-truth", help="the stored map's points at their true positions (map_uncertainty.py "
                    ".truth.f32, same order): exact classification against --oracle-old / --oracle-new surfaces")
    ap.add_argument("--oracle-old")
    ap.add_argument("--oracle-new")
    ap.add_argument("--tol-surface", type=float, default=0.05)
    a = ap.parse_args()
    seq = Path(a.seq)
    cf = seq / "changes.json"
    chg = json.loads(cf.read_text()) if cf.exists() else {"removed": [], "added": []}
    seen_r, seen_a = observed(seq, chg)
    S = np.fromfile(a.stored, "<f4").reshape(-1, 2)
    log = [ln.split() for ln in Path(a.updated + ".log").read_text().splitlines() if ln]
    R = np.array([[float(r[1]), float(r[2]), int(r[3])] for r in log if r[0] == "R"]).reshape(-1, 3)
    A = np.array([[float(r[1]), float(r[2])] for r in log if r[0] == "A"]).reshape(-1, 2)
    rem = np.array([[c["x"], c["y"]] for c in chg["removed"]]).reshape(-1, 2)
    add = np.array([[c["x"], c["y"]] for c in chg["added"]]).reshape(-1, 2)
    rad = 0.5 + a.tol
    ts = cKDTree(S)
    hit_r = []
    for c in rem:
        n_st = len(ts.query_ball_point(c, rad))
        n_rm = R[np.hypot(R[:, 0] - c[0], R[:, 1] - c[1]) < rad, 2].sum() if len(R) else 0
        hit_r.append(n_st > 0 and n_rm >= 0.5 * n_st)
    hit_r = np.array(hit_r)
    out = {}
    if a.truth_old and a.truth_new:
        T0 = cKDTree(np.fromfile(a.truth_old, "<f4").reshape(-1, 2))
        T1 = cKDTree(np.fromfile(a.truth_new, "<f4").reshape(-1, 2))
        if len(R):
            in0, in1, w = T0.query(R[:, :2])[0] < a.tol_truth, T1.query(R[:, :2])[0] < a.tol_truth, R[:, 2]
            out["removed_pts_pct_of_map"] = float(w.sum() / len(S) * 100)
            out["removed_truly_gone_pct"] = float(w[in0 & ~in1].sum() / w.sum() * 100)
            out["removed_junk_pct"] = float(w[~in0 & ~in1].sum() / w.sum() * 100)
            out["removed_WRONG_pct_of_removed"] = float(w[in1].sum() / w.sum() * 100)
            out["removed_WRONG_pct_of_map"] = float(w[in1].sum() / len(S) * 100)
        if len(A):
            a0, a1 = T0.query(A)[0] < a.tol_truth, T1.query(A)[0] < a.tol_truth
            out["added_cells"] = len(A)
            out["added_new_structure_pct"] = float(np.mean(a1 & ~a0) * 100)
            out["added_map_gap_pct"] = float(np.mean(a1 & a0) * 100)
            out["added_WRONG_pct"] = float(np.mean(~a1) * 100)
    if a.stored_truth and len(R):  # exact: each removed cell's (first) point at its true position
        Tt = np.fromfile(a.stored_truth, "<f4").reshape(-1, 2)
        d0, idx = ts.query(R[:, :2])
        P_true = Tt[idx]
        on_old = cKDTree(np.fromfile(a.oracle_old, "<f4").reshape(-1, 2)).query(P_true)[0] < a.tol_surface
        on_new = cKDTree(np.fromfile(a.oracle_new, "<f4").reshape(-1, 2)).query(P_true)[0] < a.tol_surface
        w = R[:, 2]
        out["exact_removed_cells"] = len(R)
        out["exact_removed_gone_pct"] = float(w[on_old & ~on_new].sum() / w.sum() * 100)
        out["exact_removed_junk_pct"] = float(w[~on_old & ~on_new].sum() / w.sum() * 100)  # spikes, mixed pixels
        out["exact_removed_WRONG_pct"] = float(w[on_new].sum() / w.sum() * 100)
        out["exact_WRONG_pct_of_map"] = float(w[on_new].sum() / len(S) * 100)
        out["exact_lookup_max_mm"] = float(d0.max() * 1000)
        # surface coverage: a true surface sample (new world) is covered if a stored point lies on it (true positions);
        # after maintenance only the surviving stored points count. Lost coverage = removals that hurt; removing a
        # ghost layer (a point misplaced in the map frame next to a surviving copy) costs nothing.
        U = np.fromfile(a.updated, "<f4").reshape(-1, 2)
        surv = np.zeros(len(S), bool)
        dd, _ii = cKDTree(U).query(S, distance_upper_bound=1e-4)
        surv[np.isfinite(dd)] = True
        O1 = np.fromfile(a.oracle_new, "<f4").reshape(-1, 2)[::7]
        cov_all = cKDTree(Tt).query(O1, distance_upper_bound=a.tol_surface)[0] < a.tol_surface
        cov_srv = cKDTree(Tt[surv]).query(O1, distance_upper_bound=a.tol_surface)[0] < a.tol_surface
        out["surface_covered_before_pct"] = float(cov_all.mean() * 100)
        out["surface_coverage_lost_pct"] = float((cov_all & ~cov_srv).sum() / max(cov_all.sum(), 1) * 100)
    if not len(rem) and not len(add):
        print(json.dumps(out))
        return
    out |= {
        "removed_chunks_observed": f"{int(seen_r.sum())}/{len(rem)}",
        "removal_recall_pct": float(hit_r[seen_r].mean() * 100) if seen_r.any() else None,
        "added_boxes_observed": f"{int(seen_a.sum())}/{len(add)}",
    }
    if len(R):
        dmin = cKDTree(rem).query(R[:, :2])[0] if len(rem) else np.full(len(R), np.inf)
        out["removed_outside_chunks_pct_of_map"] = float(R[dmin > rad, 2].sum() / len(S) * 100)
    if len(add):
        da = cKDTree(A).query(add)[0] if len(A) else np.full(len(add), np.inf)
        out["addition_recall_pct"] = float((da[seen_a] < 0.35).mean() * 100) if seen_a.any() else None
    if len(A):
        db = cKDTree(add).query(A)[0] if len(add) else np.full(len(A), np.inf)
        out["added_cells_away_from_boxes"] = int((db > 0.5).sum())
    print(json.dumps(out))


if __name__ == "__main__":
    main()
