"""Quick test Q1 (C1): per-submap extraction + cross-submap association ('witnesses') vs one extraction on the whole map.
    q1_witness.py <sim_dir> <slam.tum> [--chunk 15]"""
import sys, json, math, argparse, numpy as np
from scipy.stats import spearmanr
sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts")
import walls as W
ap = argparse.ArgumentParser(); ap.add_argument("sim"); ap.add_argument("traj"); ap.add_argument("--chunk", type=float, default=15.0)
ap.add_argument("--off", type=float, default=0.15); a = ap.parse_args()
st, ang, sc, bt = W.read_bin(f"{a.sim}/scans_odom_imu_bt.bin"); tt, P = W.read_tum(a.traj)
gt_t, G = W.read_tum(f"{a.sim}/gt.tum"); env = json.load(open(f"{a.sim}/env.json"))
# map frame -> world (as walls.py)
k = np.clip(np.searchsorted(gt_t, tt), 0, len(gt_t) - 1); ok = np.abs(gt_t[k] - tt) < 0.02
A, Bm = P[ok, :2], G[k[ok], :2]; ma, mb = A.mean(0), Bm.mean(0); U, _, Vt = np.linalg.svd((A - ma).T @ (Bm - mb)); Rm = (U @ Vt).T
if np.linalg.det(Rm) < 0: Vt[-1] *= -1; Rm = (U @ Vt).T
th = math.atan2(Rm[1, 0], Rm[0, 0]); Pw = np.c_[(P[:, :2] - ma) @ Rm.T + mb, P[:, 2] + th]          # trajectory in world
perr = np.hypot(*(Pw[ok, :2] - G[k[ok], :2]).T)                                                       # pose error (world)
gw = np.array(env["walls"], float).reshape(-1, 4); go = np.array(env.get("obstacles", []), float).reshape(-1, 4)
ga = np.array(env.get("arcs", []), float).reshape(-1, 5) if env.get("arcs") else None
seen = W.map_points(st, ang, sc, gt_t, G, every=4, beam_time=bt)
def M(segs, arcs=()):
    m = W.metrics(segs, [], gw, go, seen, arcs=list(arcs), gt_arcs=ga)
    return {k_: m.get(k_) for k_ in ("segments", "length_m", "coverage_pct", "precision_pct", "spurious_pct", "on_clutter_pct", "offset_cm_mean")}
# A: one extraction on the whole map
pts = W.map_points(st, ang, sc, tt, Pw, beam_time=bt)
segA, arcA, _, _ = W.extract_field(pts); print("A whole map      ", M(segA, arcA))
# chunks by path distance (submap-like)
path = np.r_[0, np.cumsum(np.hypot(*np.diff(Pw[:, :2], axis=0).T))]
cid = (path // a.chunk).astype(int); chunks = []
for c in np.unique(cid):
    t0, t1 = tt[cid == c][[0, -1]]; s = (st >= t0) & (st <= t1)
    if s.sum() < 20: continue
    p = W.map_points(st[s], ang, sc[s], tt, Pw, beam_time=bt)
    if len(p) < 200: continue
    try: L, Ar, _, _ = W.extract_field(p)
    except Exception: continue
    e = float(np.median(perr[(cid == c)[ok]])) if (cid == c)[ok].any() else np.nan
    for q in L: q["chunk"], q["perr"] = int(c), e
    chunks.append(L)
raw = [q for L in chunks for q in L]; print(f"B raw union      ", M(raw), f"({len(chunks)} chunks)")
# association: same direction, small offset, overlapping along the line -> clusters (union-find)
n = len(raw); par = list(range(n))
def f(i):
    while par[i] != i: par[i] = par[par[i]]; i = par[i]
    return i
for i in range(n):
    p0, p1 = np.array(raw[i]["p0"]), np.array(raw[i]["p1"]); d = (p1 - p0) / max(np.linalg.norm(p1 - p0), 1e-9); nrm = np.array([-d[1], d[0]])
    for j in range(i + 1, n):
        if raw[j]["chunk"] == raw[i]["chunk"]: continue
        if abs(math.remainder(raw[i]["angle"] - raw[j]["angle"], math.pi)) > math.radians(4): continue
        q0, q1 = np.array(raw[j]["p0"]), np.array(raw[j]["p1"])
        if max(abs((q0 - p0) @ nrm), abs((q1 - p0) @ nrm)) > a.off: continue
        ta, tb = sorted([(q0 - p0) @ d, (q1 - p0) @ d]); Li = np.linalg.norm(p1 - p0)
        if min(tb, Li) - max(ta, 0) < 0.2: continue                                                  # overlap >= 20 cm
        par[f(i)] = f(j)
cl = {}
for i in range(n): cl.setdefault(f(i), []).append(i)
merged = []
for mem in cl.values():
    S = [raw[i] for i in mem]; pts_ = np.concatenate([np.linspace(s["p0"], s["p1"], max(2, int(s["len"] / 0.05))) for s in S])
    w = np.concatenate([np.full(max(2, int(s["len"] / 0.05)), 1.0) for s in S])
    m0 = pts_.mean(0); _, _, vt = np.linalg.svd(pts_ - m0); d = vt[0]; t_ = (pts_ - m0) @ d
    nrm = np.array([-d[1], d[0]]); offs = [float(np.mean((np.linspace(s["p0"], s["p1"], 10) - m0) @ nrm)) for s in S]
    spread = max(offs) - min(offs); wit = len({s["chunk"] for s in S})
    merged.append({"p0": (m0 + d * t_.min()).tolist(), "p1": (m0 + d * t_.max()).tolist(), "len": float(np.ptp(t_)),
                   "angle": math.atan2(d[1], d[0]), "thickness": float(np.mean([s["thickness"] for s in S]) + spread), "rms": 0.0,
                   "cells": int(sum(s["cells"] for s in S)), "kind": "line", "witnesses": wit, "spread": spread,
                   "perr": float(np.nanmax([s["perr"] for s in S]))})
print("C merged (all)   ", M(merged))
for kmin in (2, 3):
    print(f"D merged, >= {kmin} witnesses", M([q for q in merged if q["witnesses"] >= kmin]))
# does disagreement between witnesses (spread) track the trajectory error? (the attribution signal)
mm = [q for q in merged if q["witnesses"] >= 2 and np.isfinite(q["perr"])]
if len(mm) > 10:
    r, pv = spearmanr([q["spread"] for q in mm], [q["perr"] for q in mm])
    print(f"spread vs pose error: Spearman {r:.2f} (p {pv:.1g}, n {len(mm)}); spread median {100*np.median([q['spread'] for q in mm]):.1f} cm, pose error median {100*np.median(perr):.1f} cm")

# ---- Q2 (C2 proxy): per-chunk rigid corrections + merged walls (>= 2 witnesses) as landmarks, jointly ----------------
from scipy.optimize import least_squares
if "--q2" in sys.argv[1:] or True:
    cids = sorted({q["chunk"] for q in raw}); ci = {c: i for i, c in enumerate(cids)}; NC = len(cids)
    cen = np.array([Pw[cid == c, :2].mean(0) for c in cids])
    lm = [mem for mem in cl.values() if len({raw[i]["chunk"] for i in mem}) >= 2]
    obs = []  # (chunk index, landmark index, point in world as extracted)
    for li, mem in enumerate(lm):
        for i in mem:
            s = raw[i]; m_ = max(2, int(s["len"] / 0.25))
            for p in np.linspace(s["p0"], s["p1"], m_): obs.append((ci[s["chunk"]], li, p))
    oc = np.array([o[0] for o in obs]); ol = np.array([o[1] for o in obs]); op = np.array([o[2] for o in obs])
    # landmark init: normal angle and distance from the merged fit
    L0 = []
    for mem in lm:
        pts_ = np.concatenate([np.linspace(raw[i]["p0"], raw[i]["p1"], 20) for i in mem]); m0 = pts_.mean(0)
        _, _, vt = np.linalg.svd(pts_ - m0); nrm = np.array([-vt[0][1], vt[0][0]]); L0.append([math.atan2(nrm[1], nrm[0]), float(nrm @ m0)])
    L0 = np.array(L0)
    for sxy, sth in ((0.02, 0.3), (0.05, 0.5)):
        def res(z):
            D = z[:3 * NC].reshape(-1, 3); Lm = z[3 * NC:].reshape(-1, 2)
            c, s_ = np.cos(D[oc, 2]), np.sin(D[oc, 2]); q = op - cen[oc]
            pw = cen[oc] + np.c_[c * q[:, 0] - s_ * q[:, 1], s_ * q[:, 0] + c * q[:, 1]] + D[oc, :2]
            r1 = (np.cos(Lm[ol, 0]) * pw[:, 0] + np.sin(Lm[ol, 0]) * pw[:, 1] - Lm[ol, 1]) / 0.02
            dd = np.diff(D, axis=0); r2 = np.r_[dd[:, 0] / sxy, dd[:, 1] / sxy, dd[:, 2] / math.radians(sth)]
            return np.r_[r1, r2, D[0] * 1e3]
        z = least_squares(res, np.r_[np.zeros(3 * NC), L0.ravel()], loss="huber", f_scale=2.0, max_nfev=200).x
        D = z[:3 * NC].reshape(-1, 3)
        # apply: every pose moved with its chunk's correction
        Pn = Pw.copy()
        for c in cids:
            sel = cid == c; d_ = D[ci[c]]; q = Pw[sel, :2] - cen[ci[c]]
            Pn[sel, :2] = cen[ci[c]] + np.c_[np.cos(d_[2]) * q[:, 0] - np.sin(d_[2]) * q[:, 1], np.sin(d_[2]) * q[:, 0] + np.cos(d_[2]) * q[:, 1]] + d_[:2]
            Pn[sel, 2] += d_[2]
        def ate(T):
            E = T[ok, :2]; Gq = G[k[ok], :2]; ma_, mb_ = E.mean(0), Gq.mean(0); U_, _, Vt_ = np.linalg.svd((E - ma_).T @ (Gq - mb_))
            R_ = Vt_.T @ np.diag([1, np.sign(np.linalg.det(Vt_.T @ U_.T))]) @ U_.T
            return 100 * np.sqrt(np.mean(np.sum(((E - ma_) @ R_.T + mb_ - Gq) ** 2, 1)))
        pts2 = W.map_points(st, ang, sc, tt, Pn, beam_time=bt); s2, a2, _, _ = W.extract_field(pts2)
        print(f"Q2 chunk prior {100*sxy:.0f} cm / {sth} deg: landmarks {len(lm)}, obs {len(obs)} | ATE {ate(Pw):.2f} -> {ate(Pn):.2f} cm | walls after (whole map):", M(s2, a2))
