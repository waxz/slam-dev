"""Verify the quality of a SLAM map and trajectory, with or without ground truth (benchmarks and real deployments).

    python3 map_verify.py <seq_dir> <traj.tum> --out <dir> [--label name] [--gt gt.tum] [--relations file]
                          [--control control.txt] [--profile warehouse]

Inputs: the recording (seq_dir/data.npz: scans, stamps, beam angles / times, wheel odometry) and the trajectory the
SLAM run produced. Nothing else is needed for tier 1; tiers 2 and 3 are used when their inputs are given.

Tier 1 (no ground truth; works on any recording, e.g. a warehouse mapping run)
  revisit consistency  where the trajectory returns to a place (>= 30 s apart, <= 1 m, headings within 35 deg), the two
                       scans are registered directly (point-to-line ICP from the trajectory's relative pose, several
                       starts). The correction it needs is the trajectory's inconsistency at that revisit (the
                       relation metric with machine-made relations). Pairs whose geometry is degenerate are not
                       scored; pairs that do not register (inliers < 50 % of the overlapping points) count as failed.
  local consistency    the same for scans ~1 s apart (front-end quality)
  crispness            wall thickness of the map from the trajectory (map_quality.py), as a ratio to the floor
                       measured on single scans (sensor noise + discretisation): 1 = as sharp as one scan
  contradictions       map points that other scans see straight through (map_clean.cc: free-space evidence with the
                       localizability guard): ghosts of pose error, and moving objects (an upper bound)
  odometry agreement   heading drift between trajectory and wheel odometry per metre, and jumps (speed > v_max)
  degeneracy           scans whose geometry does not constrain all directions (min / max eigenvalue of the
                       normal information < 0.05): where the trajectory is least verifiable
Tier 2 (ground truth): ATE after first-pose and rigid alignment, 1 s relative error (gt.tum, gaps allowed); or the
                       relation metric (Kuemmerle et al. 2009) when a .relations file is given
Tier 3 (site checks):  control distances measured on site (tape / laser meter) between landmarks identified in the
                       map; control.txt: "x1 y1 x2 y2 measured_m" per line (map frame); the map's distance error

Verdict: every tier-1 metric gets pass / warn / fail by the profile's thresholds (defaults: indoor AMR / warehouse,
listed in PROFILES); the report says which tier the verdict rests on.
Writes <out>/<label>.json, <out>/<label>.md and <out>/<label>.png.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import map_quality as MQ  # noqa: E402

PROFILES = {  # pass, warn limits (above warn = fail)
    "warehouse": {
        "revisit_p90_cm": (5.0, 10.0),
        "revisit_p90_deg": (1.0, 2.0),
        "revisit_failed_pct": (10.0, 25.0),
        "local_p90_cm": (2.0, 5.0),
        "thickness_ratio": (2.0, 3.0),
        "contradiction_pct": (2.0, 5.0),
        "odom_yaw_disagree_deg_per_m_p95": (2.0, 5.0),
        "jumps": (0, 3),
    }
}
INK, INK2 = "#191919", "#666666"
OK, WARN, BAD = "#00b894", "#f2a600", "#d03b3b"


def load_tum(p):
    a = np.loadtxt(p, ndmin=2)
    a = a[np.argsort(a[:, 0])]
    return np.c_[a[:, 0], a[:, 1], a[:, 2], np.unwrap(2 * np.arctan2(a[:, 6], a[:, 7]))]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def comp(a, b):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])


def inv(a):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([-(c * a[0] + s * a[1]), s * a[0] - c * a[1], -a[2]])


def pose_at(T, tq):
    return np.c_[np.interp(tq, T[:, 0], T[:, 1]), np.interp(tq, T[:, 0], T[:, 2]), np.interp(tq, T[:, 0], T[:, 3])]


def scan_local(d, T, i, rmax=20.0, bstride=1):
    """Scan i's points in the frame of the trajectory pose at its stamp (deskewed with the trajectory itself)."""
    r = d["scans"][i, ::bstride].astype(float)
    ang, bt = d["angles"][::bstride], d["beam_time"][::bstride]
    ok = np.isfinite(r) & (r > 0.2) & (r < rmax)
    P = pose_at(T, d["t"][i] + bt[ok])
    W = np.c_[P[:, 0] + r[ok] * np.cos(P[:, 2] + ang[ok]), P[:, 1] + r[ok] * np.sin(P[:, 2] + ang[ok])]
    p0 = pose_at(T, np.r_[d["t"][i]])[0]
    c, s = np.cos(p0[2]), np.sin(p0[2])
    return (W - p0[:2]) @ np.array([[c, -s], [s, c]]), p0


def normals(Q, k=8):
    tree = cKDTree(Q)
    _, nb = tree.query(Q, k=min(k, len(Q)))
    Z = Q[nb] - Q[nb].mean(1, keepdims=True)
    C = np.einsum("nki,nkj->nij", Z, Z)
    ev, evec = np.linalg.eigh(C)
    return evec[:, :, 0], ev[:, 0] < 0.2 * ev[:, 1], tree


def icp(A, B, x0, iters=30):
    """Register points A (frame a) onto B (frame b): x = pose of a in b. Point-to-line, Huber, trimmed."""
    nB, lineB, tree = normals(B)
    x = np.array(x0, float)
    gate = 0.5
    inl, H = 0.0, np.zeros((3, 3))
    for _ in range(iters):
        c, s = np.cos(x[2]), np.sin(x[2])
        P = A @ np.array([[c, s], [-s, c]]) + x[:2]
        dist, j = tree.query(P)
        ok = (dist < gate) & lineB[j]
        if ok.sum() < 20:
            return x, 0.0, H
        n = nB[j[ok]]
        r = np.einsum("ni,ni->n", P[ok] - B[j[ok]], n)
        Al = A[ok]
        dth = np.c_[-s * Al[:, 0] - c * Al[:, 1], c * Al[:, 0] - s * Al[:, 1]]
        J = np.c_[n, np.einsum("ni,ni->n", n, dth)]
        w = np.where(np.abs(r) < 0.03, 1.0, 0.03 / np.abs(r))
        H = (J * w[:, None]).T @ J
        dx = -np.linalg.solve(H + 1e-9 * np.eye(3), (J * w[:, None]).T @ r)
        x += dx
        gate = max(0.1, gate * 0.7)
        # overlapping part: points with a line-like partner nearby (views differ, so not all points have one);
        # inlier: point-to-line residual < 3 cm (point-to-point distances fail on sparse scanners)
        ov = (dist < 0.5) & lineB[j]
        if ov.sum() >= 40:
            rl = np.abs(np.einsum("ni,ni->n", P[ov] - B[j[ov]], nB[j[ov]]))
            inl = float(np.mean(rl < 0.03))
        else:
            inl = 0.0
        if np.abs(dx[:2]).max() < 1e-5 and abs(dx[2]) < 1e-6:
            break
    return x, inl, H


def check_pair(d, T, i, j, cache):
    """Correction the trajectory needs between scans i and j (pose of i in j's frame)."""
    for k in (i, j):
        if k not in cache:
            cache[k] = scan_local(d, T, k, bstride=2)
    A, pa = cache[i]
    B, pb = cache[j]
    if len(A) < 50 or len(B) < 50:
        return None
    x0 = comp(inv(pb), pa)  # trajectory's relative pose
    sols = []
    for dt in (0.0, np.radians(3), -np.radians(3)):
        sols.append(icp(A, B, x0 + np.array([0, 0, dt])))
    x, inl, H = max(sols, key=lambda z: z[1])
    # ambiguous: starts that also register well converge elsewhere (> 2 cm or 0.5 deg): not scored
    good = [z[0] for z in sols if z[1] >= 0.5]
    ambiguous = any(np.hypot(*(g[:2] - x[:2])) > 0.02 or abs(wrap(g[2] - x[2])) > np.radians(0.5) for g in good)
    ev = np.linalg.eigvalsh(H[:2, :2]) if inl > 0 else np.array([0.0, 1.0])
    degenerate = ev[0] < 0.05 * ev[1]
    e = comp(inv(x0), x)
    return {"i": int(i), "j": int(j), "dt_s": float(abs(d["t"][i] - d["t"][j])), "inlier": inl,
            "degenerate": bool(degenerate or ambiguous), "ambiguous": bool(ambiguous), "corr_cm": float(np.hypot(e[0], e[1]) * 100),
            "corr_deg": float(abs(np.degrees(wrap(e[2])))), "x": float(pa[0]), "y": float(pa[1])}


def pick_revisits(d, T, n_max=300, min_dt=30.0, max_dist=1.0, max_dyaw=0.6, rng=None):
    t = d["t"]
    idx = np.arange(0, len(t), max(1, len(t) // 6000))
    idx = idx[(t[idx] >= T[0, 0]) & (t[idx] <= T[-1, 0])]
    P = pose_at(T, t[idx])
    tree = cKDTree(P[:, :2])
    pairs = []
    for a, b in tree.query_pairs(max_dist):
        if abs(t[idx[a]] - t[idx[b]]) >= min_dt and abs(wrap(P[a, 2] - P[b, 2])) < max_dyaw:
            pairs.append((idx[a], idx[b]))
    if not pairs:
        return []
    pairs = np.array(pairs)
    # spread over places: one pair per 1 m cell of the first scan's position, then random
    cell = np.floor(pose_at(T, t[pairs[:, 0]])[:, :2]).astype(int)
    rng.shuffle(order := np.arange(len(pairs)))
    seen, pick = {}, []
    for k in order:  # up to 2 pairs per 1 m cell
        key = (cell[k, 0], cell[k, 1])
        if seen.get(key, 0) < 2:
            seen[key] = seen.get(key, 0) + 1
            pick.append(k)
    return [tuple(p) for p in pairs[pick[:n_max]]]


def pick_local(d, T, n_max=300, gap=1.0, rng=None):
    t = d["t"]
    ok = np.flatnonzero((t >= T[0, 0]) & (t + gap <= T[-1, 0]))
    if len(ok) == 0:
        return []
    sel = np.sort(rng.choice(ok, min(n_max, len(ok)), replace=False))
    j = np.searchsorted(t, t[sel] + gap)
    return [(a, b) for a, b in zip(sel, j, strict=True) if b < len(t)]


def summarize(res):
    good = [r for r in res if r is not None and not r["degenerate"]]
    failed = [r for r in good if r["inlier"] < 0.5]
    scored = [r for r in good if r["inlier"] >= 0.5]
    out = {"pairs": len(res), "degenerate_or_ambiguous": sum(1 for r in res if r is not None and r["degenerate"]),
           "failed_pct": 100.0 * len(failed) / max(len(good), 1), "scored": len(scored)}
    if scored:
        c = np.array([r["corr_cm"] for r in scored])
        g = np.array([r["corr_deg"] for r in scored])
        out.update({"cm_p50": float(np.median(c)), "cm_p90": float(np.percentile(c, 90)),
                    "cm_p95": float(np.percentile(c, 95)), "deg_p90": float(np.percentile(g, 90)),
                    "deg_p50": float(np.median(g)), "deg_p95": float(np.percentile(g, 95)),
                    "over_5cm_pct": float(np.mean(c > 5) * 100)})
    return out, scored, failed


def odometry_checks(d, T, vmax=2.5, wmax=4.0):
    t = d["t"]
    sel = (t >= T[0, 0]) & (t <= T[-1, 0])
    t = t[sel]
    od = np.asarray(d["odom"], float)[sel]
    P = pose_at(T, t)
    v = np.hypot(*np.diff(P[:, :2], axis=0).T) / np.maximum(np.diff(t), 1e-3)
    w = np.abs(wrap(np.diff(P[:, 2]))) / np.maximum(np.diff(t), 1e-3)
    jumps = int(np.sum((v > vmax) | (w > wmax)))
    # heading disagreement per metre of travel, over 1 m windows
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(P[:, :2], axis=0).T))]
    k = np.searchsorted(s, np.arange(0, s[-1], 1.0))
    if len(k) < 3:
        return {"jumps": jumps, "odom_yaw_disagree_deg_per_m_p95": 0.0}
    dy_t = wrap(np.diff(P[k, 2]))
    dy_o = wrap(np.diff(np.unwrap(od[k, 2])))
    dis = np.degrees(np.abs(wrap(dy_t - dy_o)))
    return {"jumps": jumps, "odom_yaw_disagree_deg_per_m_p50": float(np.median(dis)),
            "odom_yaw_disagree_deg_per_m_p95": float(np.percentile(dis, 95)), "path_m": float(s[-1])}


def degeneracy(d, T, n=300, rng=None):
    t = d["t"]
    ok = np.flatnonzero((t >= T[0, 0]) & (t <= T[-1, 0]))
    sel = rng.choice(ok, min(n, len(ok)), replace=False)
    deg = 0
    for i in sel:
        Q, _ = scan_local(d, T, i, bstride=2)
        if len(Q) < 30:
            continue
        nn, line, _ = normals(Q)
        N = nn[line]
        if len(N) < 10:
            deg += 1
            continue
        ev = np.linalg.eigvalsh(N.T @ N)
        deg += ev[0] < 0.05 * ev[1]
    return 100.0 * deg / len(sel)


def crispness(d, T, rng):
    # neighbourhood radius from the sensor: >= 6 beam spacings at the median range (sparse old scanners), >= 15 cm;
    # the same radius for the map and the single-scan floor, so the ratio compares like with like
    rr = d["scans"][:: max(1, len(d["t"]) // 200)].astype(float)
    r50 = float(np.median(rr[np.isfinite(rr)]))
    radius = max(0.15, 6 * r50 * float(np.median(np.abs(np.diff(d["angles"])))))
    P = MQ.build_map(d, T, 2, 20.0, None)
    q = MQ.quality(P, radius, 0.01)
    q["radius_m"] = radius
    # floor: single scans (sensor noise + discretisation)
    t = d["t"]
    ok = np.flatnonzero((t >= T[0, 0]) & (t <= T[-1, 0]))
    th = []
    for i in rng.choice(ok, min(40, len(ok)), replace=False):
        Q, _ = scan_local(d, T, i)
        if len(Q) > 100:
            try:
                v = MQ.quality(Q, radius, 0.01, nq=2000)["thickness_mm_p50"]
            except (IndexError, ValueError):  # no line-like neighbourhood in this scan
                continue
            if np.isfinite(v):
                th.append(v)
    q["single_scan_thickness_mm_p50"] = float(np.median(th)) if th else float("nan")
    q["thickness_ratio"] = q["thickness_mm_p50"] / q["single_scan_thickness_mm_p50"]
    return q


def contradictions(seq, traj, out, label):
    b = out / f"{label}_bench.bin"
    r = subprocess.run([sys.executable, str(HERE / "cpp_frontend" / "bench_prep.py"), str(seq), str(b), "--traj", str(traj),
                        "--all"], capture_output=True, text=True)
    if r.returncode != 0:
        return float("nan")
    r = subprocess.run([str(HERE / "cpp_frontend" / "build" / "map_clean"), str(b), str(out / f"{label}_clean.bin")],
                       capture_output=True, text=True)
    b.unlink(missing_ok=True)
    (out / f"{label}_clean.bin").unlink(missing_ok=True)
    try:
        return float(json.loads(r.stdout.strip().splitlines()[-1])["dynamic_or_ghost_pct"])
    except (ValueError, IndexError, KeyError):
        return float("nan")


def tier2_gt(gt, T):
    G = load_tum(gt)
    t = G[:, 0]
    tq = t[(t >= T[0, 0]) & (t <= T[-1, 0])]
    E = pose_at(T, tq)
    Gq = pose_at(G, tq)
    # first-pose alignment
    a = comp(Gq[0], inv(E[0]))
    Ea = np.array([comp(a, e) for e in E])
    e1 = np.hypot(*(Ea[:, :2] - Gq[:, :2]).T)
    # rigid (Umeyama, no scale)
    ma, mb = E[:, :2].mean(0), Gq[:, :2].mean(0)
    U, _, Vt = np.linalg.svd((E[:, :2] - ma).T @ (Gq[:, :2] - mb))
    Dm = np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ Dm @ U.T
    e2 = np.hypot(*((E[:, :2] - ma) @ R.T + mb - Gq[:, :2]).T)
    return {"ate_first_cm_p50": float(np.median(e1) * 100), "ate_rigid_cm_rmse": float(np.sqrt(np.mean(e2**2)) * 100)}


def tier2_relations(rel, traj):
    import eval_relations as ER

    s = ER.score(rel, traj, 0.002)
    return {"relations_trans_m": s["trans_m_mean_std"][0], "relations_rot_deg": s["rot_deg_mean_std"][0],
            "relations_used": s["used"]}


def tier3(control):
    rows = np.loadtxt(control, ndmin=2)
    d = np.hypot(rows[:, 2] - rows[:, 0], rows[:, 3] - rows[:, 1])
    err = d - rows[:, 4]
    return {"control_n": len(rows), "control_err_cm_abs_max": float(np.abs(err).max() * 100),
            "control_err_cm_rms": float(np.sqrt(np.mean(err**2)) * 100)}


def grade(v, lim):
    if v is None or not np.isfinite(v):
        return "n/a"
    return "pass" if v <= lim[0] else ("warn" if v <= lim[1] else "fail")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("seq")
    ap.add_argument("traj")
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default=None)
    ap.add_argument("--gt")
    ap.add_argument("--relations")
    ap.add_argument("--control")
    ap.add_argument("--profile", default="warehouse")
    ap.add_argument("--pairs", type=int, default=300)
    a = ap.parse_args()
    seq, out = Path(a.seq), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    label = a.label or Path(a.traj).stem
    rng = np.random.default_rng(0)
    with np.load(seq / "data.npz") as z:
        d = {k: z[k] for k in ("t", "scans", "angles", "beam_time", "odom") if k in z.files}
    T = load_tum(a.traj)
    cache = {}
    rev = [check_pair(d, T, i, j, cache) for i, j in pick_revisits(d, T, a.pairs, rng=rng)]
    loc = [check_pair(d, T, i, j, cache) for i, j in pick_local(d, T, a.pairs, rng=rng)]
    rs, rev_ok, rev_failed = summarize(rev)
    ls, _, _ = summarize(loc)
    rep = {"label": label, "tier1": {"revisit": rs, "local": ls, "crispness": crispness(d, T, rng),
                                     "contradiction_pct": contradictions(seq, a.traj, out, label),
                                     "odometry": odometry_checks(d, T) if "odom" in d else {},
                                     "degenerate_scans_pct": degeneracy(d, T, rng=rng)}}
    if a.gt:
        rep["tier2"] = tier2_gt(a.gt, T)
    if a.relations:
        rep.setdefault("tier2", {}).update(tier2_relations(a.relations, a.traj))
    if a.control:
        rep["tier3"] = tier3(a.control)
    lim = PROFILES[a.profile]
    t1 = rep["tier1"]
    vals = {"revisit_p90_cm": rs.get("cm_p90"), "revisit_p90_deg": rs.get("deg_p90"),
            "revisit_failed_pct": rs["failed_pct"] if rs["pairs"] else None, "local_p90_cm": ls.get("cm_p90"),
            "thickness_ratio": t1["crispness"]["thickness_ratio"], "contradiction_pct": t1["contradiction_pct"],
            "odom_yaw_disagree_deg_per_m_p95": t1["odometry"].get("odom_yaw_disagree_deg_per_m_p95"),
            "jumps": t1["odometry"].get("jumps")}
    rep["grades"] = {k: grade(v, lim[k]) for k, v in vals.items()}
    rep["values"] = vals
    order = {"fail": 3, "warn": 2, "pass": 1, "n/a": 0}
    rep["verdict"] = max(rep["grades"].values(), key=lambda g: order[g])
    rep["verdict_basis"] = "tier 1 (no ground truth)" + (" + tier 2" if "tier2" in rep else "") + (
        " + tier 3" if "tier3" in rep else "")
    (out / f"{label}.json").write_text(json.dumps(rep, indent=1, default=float))
    write_md(rep, lim, out / f"{label}.md")
    plot(d, T, rev_ok, rev_failed, rep, out / f"{label}.png")
    print(json.dumps({"label": label, "verdict": rep["verdict"], **{k: (round(v, 3) if isinstance(v, float) else v)
                                                                     for k, v in vals.items()},
                      **rep.get("tier2", {})}))


def write_md(rep, lim, path):
    L = [f"# Map / trajectory verification: {rep['label']}", "",
         f"**Verdict: {rep['verdict'].upper()}** (basis: {rep['verdict_basis']})", "",
         "| check | value | pass / warn limit | grade |", "|---|---|---|---|"]
    for k, v in rep["values"].items():
        vs = "n/a" if v is None or (isinstance(v, float) and not np.isfinite(v)) else (f"{v:.2f}" if isinstance(v, float) else str(v))
        L.append(f"| {k} | {vs} | {lim[k][0]} / {lim[k][1]} | {rep['grades'][k]} |")
    r = rep["tier1"]["revisit"]
    L += ["", (f"Revisit pairs: {r['pairs']} found, {r['degenerate_or_ambiguous']} degenerate or ambiguous (not scored), {r['scored']} scored, "
               f"{r['failed_pct']:.0f} % failed to register."), ""]
    if "tier2" in rep:
        L += ["Ground truth (tier 2): " + ", ".join(f"{k} {v:.3f}" if isinstance(v, float) else f"{k} {v}"
                                                   for k, v in rep["tier2"].items()), ""]
    if "tier3" in rep:
        L += ["Site control distances (tier 3): " + ", ".join(f"{k} {v}" for k, v in rep["tier3"].items()), ""]
    path.write_text("\n".join(L) + "\n")


def plot(d, T, rev_ok, rev_failed, rep, path):
    P = MQ.build_map(d, T, 4, 20.0, None)
    fig, ax = plt.subplots(1, 2, figsize=(14, 6), gridspec_kw={"width_ratios": [1.6, 1]})
    ax[0].scatter(P[:, 0], P[:, 1], s=0.05, color="#9a9a9a", lw=0, rasterized=True)
    ax[0].plot(T[:, 1], T[:, 2], color="#257de0", lw=0.6, label="trajectory")
    if rev_ok:
        c = np.array([r["corr_cm"] for r in rev_ok])
        sc = ax[0].scatter([r["x"] for r in rev_ok], [r["y"] for r in rev_ok], c=np.minimum(c, 15), cmap="RdYlGn_r",
                           vmin=0, vmax=15, s=14, zorder=3, label="revisit check (colour: correction cm)")
        fig.colorbar(sc, ax=ax[0], shrink=0.7).set_label("revisit correction (cm, clipped at 15)", fontsize=8)
    if rev_failed:
        ax[0].scatter([r["x"] for r in rev_failed], [r["y"] for r in rev_failed], marker="x", color=BAD, s=18, zorder=3,
                      label="revisit failed to register")
    ax[0].set_aspect("equal")
    ax[0].legend(fontsize=7, frameon=False, loc="best")
    ax[0].set_title(f"{rep['label']}: map, trajectory and revisit checks", fontsize=9, loc="left", color=INK)
    ax[0].tick_params(colors=INK2, labelsize=7)
    ks = list(rep["grades"])
    col = {"pass": OK, "warn": WARN, "fail": BAD, "n/a": "#cccccc"}
    ax[1].barh(range(len(ks)), [1] * len(ks), color=[col[rep["grades"][k]] for k in ks])
    for y, k in enumerate(ks):
        v = rep["values"][k]
        vs = "n/a" if v is None or (isinstance(v, float) and not np.isfinite(v)) else (f"{v:.2f}" if isinstance(v, float) else str(v))
        ax[1].text(0.03, y, f"{k}: {vs}  ({rep['grades'][k]})", va="center", fontsize=8, color=INK)
    ax[1].set_yticks([])
    ax[1].set_xticks([])
    ax[1].invert_yaxis()
    t2 = rep.get("tier2")
    ax[1].set_title(f"verdict: {rep['verdict'].upper()} ({rep['verdict_basis']})"
                    + ("\n" + ", ".join(f"{k} {v:.3f}" for k, v in t2.items() if isinstance(v, float)) if t2 else ""),
                    fontsize=8, loc="left", color=INK)
    for s in ax[1].spines.values():
        s.set_visible(False)
    fig.tight_layout()
    fig.savefig(path, dpi=130)


if __name__ == "__main__":
    main()
