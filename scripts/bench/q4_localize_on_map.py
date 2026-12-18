"""Q4: is the extracted CAD map usable as a map? Localize a different run against it.

    q4_localize.py --map-bin A.bin --map-traj A_slam.tum --map-gt A_gt.tum --bin B.bin --gt B_gt.tum [--env env.json]

Maps (all in run A's SLAM frame): the true plan (sim only, upper bound), CAD extracted from the whole map, CAD merged per
15 m stretch (C1), the point map (occupied cells). For each map:
  relocalization (loop closure without a prior): 50 random scans of run B, brute-force (x, y, heading) on the GPU,
      then Gauss-Newton; success = within 30 cm and 3 deg of the truth (run B's ground truth carried into A's frame);
  tracking (localization): run B from its first scan (relocalized), each scan predicted by the odometry and refined by
      Gauss-Newton against the map; lost when fewer than 30 % of points fit; trajectory error against B's truth.
"""
import argparse, json, math, sys, time, numpy as np, torch
from scipy.ndimage import distance_transform_edt, map_coordinates
sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts")
import walls as W
sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts"); import cvcad

ap = argparse.ArgumentParser()
for k in ("map-bin", "map-traj", "map-gt", "bin", "gt"):
    ap.add_argument("--" + k, required=True)
ap.add_argument("--env"); ap.add_argument("--chunk", type=float, default=15.0); ap.add_argument("--nreloc", type=int, default=50)
ap.add_argument("--every", type=int, default=2, help="track every N-th scan of run B")
ap.add_argument("--maps", default="", help="comma-separated subset of the maps to test")
a = ap.parse_args(); dev = "cuda"; RES = 0.02; rng = np.random.default_rng(0)

def tum(p):
    x = np.loadtxt(p, ndmin=2); x = x[np.argsort(x[:, 0])]
    return x[:, 0], np.c_[x[:, 1], x[:, 2], np.unwrap(2 * np.arctan2(x[:, 6], x[:, 7]))]
def wrap(x): return (x + np.pi) % (2 * np.pi) - np.pi
def compose(A, B):
    c, s = np.cos(A[..., 2]), np.sin(A[..., 2])
    return np.stack([A[..., 0] + c * B[..., 0] - s * B[..., 1], A[..., 1] + s * B[..., 0] + c * B[..., 1], A[..., 2] + B[..., 2]], -1)
def inv(A):
    c, s = np.cos(A[..., 2]), np.sin(A[..., 2])
    return np.stack([-c * A[..., 0] - s * A[..., 1], s * A[..., 0] - c * A[..., 1], -A[..., 2]], -1)
def rigid(Aa, Bb):  # R, t with R Aa + t ~ Bb
    ma, mb = Aa.mean(0), Bb.mean(0); U, _, Vt = np.linalg.svd((Aa - ma).T @ (Bb - mb))
    R = Vt.T @ np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    return R, mb - R @ ma

# ---- run A: its SLAM trajectory defines the map frame; world -> map from A's ground truth
stA, angA, scA, btA = W.read_bin(a.map_bin); tA, PA = W.read_tum(a.map_traj); tgA, GA = tum(a.map_gt)
k = np.clip(np.searchsorted(tgA, tA), 0, len(tgA) - 1); okA = np.abs(tgA[k] - tA) < 0.03
R_mw, t_mw = rigid(GA[k[okA], :2], PA[okA, :2]); th_mw = math.atan2(R_mw[1, 0], R_mw[0, 0])   # world -> map
def to_map(Gw): return np.c_[(Gw[:, :2] @ R_mw.T) + t_mw, Gw[:, 2] + th_mw]

# ---- the maps (distance fields in A's frame)
ptsA = W.map_points(stA, angA, scA, tA, PA, beam_time=btA)
lo = ptsA.min(0) - 3; hi = ptsA.max(0) + 3; NX, NY = np.ceil((hi - lo) / RES).astype(int)
xs = lo[0] + RES * (np.arange(NX) + 0.5); ys = lo[1] + RES * (np.arange(NY) + 0.5)
def field_from_prims(segs, arcs):
    DF = np.full((NY, NX), 9.0, np.float32); X, Y = np.meshgrid(xs, ys)
    for s in segs:
        p0, p1 = np.array(s[:2]), np.array(s[2:4]); e = p1 - p0; L2 = max(e @ e, 1e-9)
        bb = (X > min(p0[0], p1[0]) - 0.5) & (X < max(p0[0], p1[0]) + 0.5) & (Y > min(p0[1], p1[1]) - 0.5) & (Y < max(p0[1], p1[1]) + 0.5)
        px, py = X[bb] - p0[0], Y[bb] - p0[1]; t = np.clip((px * e[0] + py * e[1]) / L2, 0, 1)
        DF[bb] = np.minimum(DF[bb], np.hypot(px - t * e[0], py - t * e[1]))
    for cx, cy, r, a0, a1 in arcs:
        bb = (np.abs(X - cx) < r + 0.5) & (np.abs(Y - cy) < r + 0.5); Xa, Ya = X[bb] - cx, Y[bb] - cy
        ph = np.degrees(np.arctan2(Ya, Xa)); inside = np.remainder(ph - a0, 360) <= np.remainder(a1 - a0, 360)
        e0 = np.hypot(Xa - r * math.cos(math.radians(a0)), Ya - r * math.sin(math.radians(a0)))
        e1 = np.hypot(Xa - r * math.cos(math.radians(a1)), Ya - r * math.sin(math.radians(a1)))
        DF[bb] = np.minimum(DF[bb], np.where(inside, np.abs(np.hypot(Xa, Ya) - r), np.minimum(e0, e1)))
    return np.minimum(DF, 0.5)
def field_from_points(P):
    ij = np.floor((P - lo) / RES).astype(int); cnt = np.zeros((NY, NX), np.int32); np.add.at(cnt, (ij[:, 1], ij[:, 0]), 1)
    return np.minimum(distance_transform_edt(cnt < 2) * RES, 0.5).astype(np.float32)

maps = {}
if a.env:  # the true plan, carried into A's frame
    env = json.load(open(a.env))
    def wpt(x, y): q = R_mw @ np.array([x, y]) + t_mw; return q
    S = [np.r_[wpt(*w[:2]), wpt(*w[2:])] for w in env["walls"] + env.get("obstacles", [])]
    Ar = [(*wpt(c[0], c[1]), c[2], c[3] + math.degrees(th_mw), c[4] + math.degrees(th_mw)) for c in env.get("arcs") or []]
    maps["true plan"] = field_from_prims(S, Ar)
segs, arcs, _, _ = W.extract_field(ptsA)
arcs5 = [(q["c"][0], q["c"][1], q["r"], q["a0"], q["a1"]) for q in arcs]
maps["CAD whole map"] = field_from_prims([q["p0"] + q["p1"] for q in segs], arcs5)
# C1: per stretch, merged (as Q1, without the ground truth)
path = np.r_[0, np.cumsum(np.hypot(*np.diff(PA[:, :2], axis=0).T))]; cid = (path // a.chunk).astype(int); raw = []
for c in np.unique(cid):
    t0, t1 = tA[cid == c][[0, -1]]; s = (stA >= t0) & (stA <= t1)
    if s.sum() < 20: continue
    p = W.map_points(stA[s], angA, scA[s], tA, PA, beam_time=btA)
    if len(p) < 200: continue
    try: L, _, _, _ = W.extract_field(p)
    except Exception: continue
    for q in L: q["chunk"] = int(c); raw.append(q)
n = len(raw); par = list(range(n))
def f(i):
    while par[i] != i: par[i] = par[par[i]]; i = par[i]
    return i
for i in range(n):
    p0, p1 = np.array(raw[i]["p0"]), np.array(raw[i]["p1"]); d = (p1 - p0) / max(np.linalg.norm(p1 - p0), 1e-9); nr = np.array([-d[1], d[0]])
    for j in range(i + 1, n):
        if raw[j]["chunk"] == raw[i]["chunk"] or abs(math.remainder(raw[i]["angle"] - raw[j]["angle"], math.pi)) > math.radians(4): continue
        q0, q1 = np.array(raw[j]["p0"]), np.array(raw[j]["p1"])
        if max(abs((q0 - p0) @ nr), abs((q1 - p0) @ nr)) > 0.15: continue
        ta, tb = sorted([(q0 - p0) @ d, (q1 - p0) @ d])
        if min(tb, np.linalg.norm(p1 - p0)) - max(ta, 0) < 0.2: continue
        par[f(i)] = f(j)
cl = {}
for i in range(n): cl.setdefault(f(i), []).append(i)
merged = []
for mem in cl.values():
    P_ = np.concatenate([np.linspace(raw[i]["p0"], raw[i]["p1"], max(2, int(raw[i]["len"] / 0.05))) for i in mem])
    m0 = P_.mean(0); _, _, vt = np.linalg.svd(P_ - m0); d = vt[0]; t_ = (P_ - m0) @ d
    merged.append(list(m0 + d * t_.min()) + list(m0 + d * t_.max()))
maps["CAD merged (C1)"] = field_from_prims(merged, arcs5)
maps["point map"] = field_from_points(ptsA)
# fused: near a verified primitive the exact wall, elsewhere (clutter, unexplained structure) the points
Fc, Fp = maps["CAD merged (C1)"], maps["point map"]
maps["fused (C1 + points)"] = np.where(Fc < 0.10, Fc, np.minimum(Fp, np.maximum(Fc, 0.10))).astype(np.float32)
# CV initial CAD refined by the points (cvcad), and fused with the points minus the transient ones
if not a.maps or "CV" in a.maps:
    rcv = cvcad.build(stA, angA, scA, btA, tA, PA)
    cv_arcs = [(q["c"][0], q["c"][1], q["r"], q["a0"], q["a1"]) for q in rcv["arcs"]]
    maps["CV CAD"] = field_from_prims([q["p0"] + q["p1"] for q in rcv["lines"]], cv_arcs)
    Fp2 = field_from_points(rcv["pts"][rcv["labels"] != "transient"])
    Fc2 = maps["CV CAD"]
    maps["CV fused (- transient)"] = np.where(Fc2 < 0.10, Fc2, np.minimum(Fp2, np.maximum(Fc2, 0.10))).astype(np.float32)
    u_, c_ = np.unique(rcv["labels"], return_counts=True)
    cv_size = f"{len(rcv['lines'])} lines + {len(rcv['arcs'])} arcs; point labels " + ", ".join(f"{k}: {100*v/len(rcv['labels']):.1f} %" for k, v in zip(u_, c_))
if not a.maps or "C++" in a.maps:  # the C++ cad_cv (OpenCV): walls + point labels
    import subprocess
    pre = "/tmp/q4_cpp_A"
    import os; subprocess.run(["/mnt/disk-1/dev/slam-dev/cpp_frontend/build/cad_cv", a.map_bin, a.map_traj, pre] + os.environ.get("CAD_CV_ARGS", "").split(), check=True, capture_output=True)
    Jc = json.load(open(pre + ".json"))
    faces = []  # the laser sees faces: a thick wall is matched by its two faces, not its centreline
    for w in Jc["walls"]:
        n_, h_ = np.array(w.get("normal", [0, 0])), w.get("face_offset", 0.0)
        for sgn in ((1, -1) if w.get("faces", 1) == 2 else (0,)):
            faces.append(list(np.array(w["p0"]) + sgn * h_ * n_) + list(np.array(w["p1"]) + sgn * h_ * n_))
    maps["C++ CAD"] = field_from_prims(faces, [(q["c"][0], q["c"][1], q["r"], q["a0"], q["a1"]) for q in Jc.get("arcs", [])])
    Pc = np.fromfile(pre + ".pts", np.float32).reshape(-1, 2).astype(float); Lc = np.fromfile(pre + ".labels", np.uint8)
    Fp3 = field_from_points(Pc[Lc != 3]); Fc3 = maps["C++ CAD"]
    maps["C++ fused (- transient)"] = np.where(Fc3 < 0.10, Fc3, np.minimum(Fp3, np.maximum(Fc3, 0.10))).astype(np.float32)
    cpp_size = f"{Jc['n_walls']} walls, {Jc['length_m']} m; labels " + ", ".join(f"{k}: {100*v/max(1,sum(Jc['labels'].values())):.1f} %" for k, v in Jc["labels"].items())
if a.maps:
    keep = [m.strip() for m in a.maps.split(",")]; maps = {k_: v for k_, v in maps.items() if k_ in keep}
size = {"true plan": None, "CAD whole map": f"{len(segs)} lines + {len(arcs)} arcs", "CAD merged (C1)": f"{len(merged)} lines + {len(arcs)} arcs",
        "point map": f"{len(ptsA)} points"}
size["CV CAD"] = globals().get("cv_size")
size["C++ CAD"] = globals().get("cpp_size")

# ---- run B
stB, angB, scB, btB = W.read_bin(a.bin)
with open(a.bin, "rb") as fh:
    nB, nbB = np.fromfile(fh, "<i4", 2); np.fromfile(fh, "<f8", 1 + nB + 2 * nbB); np.fromfile(fh, "<f4", nB * nbB); ODB = np.fromfile(fh, "<f8", nB * 3).reshape(nB, 3)
tgB, GB = tum(a.gt); kB = np.clip(np.searchsorted(tgB, stB), 0, len(tgB) - 1); GBm = to_map(GB[kB])                # truth in A's frame
sel = np.arange(0, len(angB), 3); okB = np.isfinite(scB[:, sel]) & (scB[:, sel] < 15) & (scB[:, sel] > 0.1)
rr = np.where(okB, scB[:, sel], 0); PL = np.stack([rr * np.cos(angB[sel]), rr * np.sin(angB[sel])], -1)            # laser frame (no deskew)

PRIOR = np.diag([1 / 0.05 ** 2, 1 / 0.05 ** 2, 1 / math.radians(1.0) ** 2])  # odometry prediction: 5 cm, 1 deg
def gn(F, x, i, iters=12, prior=None):
    x0 = x.copy(); p = PL[i][okB[i]]
    if len(p) < 20: return x, 0.0
    for _ in range(iters):
        c, s = math.cos(x[2]), math.sin(x[2]); w_ = np.c_[x[0] + c * p[:, 0] - s * p[:, 1], x[1] + s * p[:, 0] + c * p[:, 1]]
        u, v = (w_[:, 0] - lo[0]) / RES - 0.5, (w_[:, 1] - lo[1]) / RES - 0.5
        d = map_coordinates(F, [v, u], order=1, mode="nearest"); gx = (map_coordinates(F, [v, u + 1], order=1, mode="nearest") - map_coordinates(F, [v, u - 1], order=1, mode="nearest")) / (2 * RES)
        gy = (map_coordinates(F, [v + 1, u], order=1, mode="nearest") - map_coordinates(F, [v - 1, u], order=1, mode="nearest")) / (2 * RES)
        J = np.c_[gx, gy, gx * (-s * p[:, 0] - c * p[:, 1]) + gy * (c * p[:, 0] - s * p[:, 1])]
        wt = (d < 0.3) * np.where(d < 0.05, 1.0, 0.05 / np.maximum(d, 1e-6))
        H = (J * wt[:, None]).T @ J / 0.02 ** 2 + 1e-4 * np.eye(3); g = (J * wt[:, None]).T @ d / 0.02 ** 2
        if prior is not None:  # the odometry keeps what the map cannot see (along a corridor)
            dx = x - x0; dx[2] = wrap(dx[2]); H = H + prior; g = g + prior @ dx
        x = x - np.linalg.solve(H, g)
    c, s = math.cos(x[2]), math.sin(x[2]); w_ = np.c_[x[0] + c * p[:, 0] - s * p[:, 1], x[1] + s * p[:, 0] + c * p[:, 1]]
    d = map_coordinates(F, [(w_[:, 1] - lo[1]) / RES - 0.5, (w_[:, 0] - lo[0]) / RES - 0.5], order=1, mode="nearest")
    return x, float((d < 0.05).mean())

def reloc(F, i, around=None, win=2.5, wdeg=15.0):  # brute force on the GPU: 10 cm, 2 deg, truncated distance; then GN
    Ft = torch.tensor(F, device=dev)[None, None]; p = torch.tensor(PL[i][okB[i]][::2], dtype=torch.float32, device=dev)
    gx = torch.arange(float(lo[0]) + 1, float(hi[0]) - 1, 0.1, device=dev); gy = torch.arange(float(lo[1]) + 1, float(hi[1]) - 1, 0.1, device=dev)
    C = torch.stack(torch.meshgrid(gx, gy, indexing="xy"), -1).reshape(-1, 2); th = torch.arange(0, 2 * math.pi, math.radians(2), device=dev)
    if around is not None:  # a loop-closure search: a window around a predicted pose
        C = C[(torch.abs(C[:, 0] - around[0]) <= win) & (torch.abs(C[:, 1] - around[1]) <= win)]
        th = around[2] + torch.arange(-math.radians(wdeg), math.radians(wdeg) + 1e-9, math.radians(2), device=dev)
    Fc = torch.tensor(F, device=dev); ci = ((C - torch.tensor(lo, device=dev, dtype=torch.float32)) / RES).long()
    C = C[Fc[ci[:, 1].clamp(0, NY - 1), ci[:, 0].clamp(0, NX - 1)] > 0.15]                                         # off the walls
    best = (1e9, None)
    for t_ in th.split(30):
        c, s = torch.cos(t_), torch.sin(t_); rot = torch.stack([c[:, None] * p[:, 0] - s[:, None] * p[:, 1], s[:, None] * p[:, 0] + c[:, None] * p[:, 1]], -1)
        for c0 in range(0, len(C), 15000):
            cc = C[c0:c0 + 15000]; Pw = cc[:, None, None] + rot[None]
            g = torch.stack([(Pw[..., 0] - lo[0]) / (NX * RES) * 2 - 1, (Pw[..., 1] - lo[1]) / (NY * RES) * 2 - 1], -1)
            d = torch.nn.functional.grid_sample(Ft, g.reshape(1, -1, 1, 2), align_corners=False, padding_mode="border").reshape(Pw.shape[:-1])
            sc_ = d.clamp(max=0.3).mean(-1); kk = int(torch.argmin(sc_))
            if float(sc_.flatten()[kk]) < best[0]:
                best = (float(sc_.flatten()[kk]), np.array([float(cc[kk // len(t_), 0]), float(cc[kk // len(t_), 1]), float(t_[kk % len(t_)])]))
    return gn(F, best[1], i)

def ate(T, Gt):
    R, t = rigid(T[:, :2], Gt[:, :2]); return 100 * float(np.sqrt(np.mean(np.sum((T[:, :2] @ R.T + t - Gt[:, :2]) ** 2, 1))))

qi = rng.choice(np.arange(len(stB)), a.nreloc, replace=False)
print(f"run A {len(stA)} scans -> maps; run B {len(stB)} scans; " + "; ".join(f"{k}: {v}" for k, v in size.items() if v))
for name, F in maps.items():
    t0 = time.perf_counter(); ok_r = []
    for i in qi:
        x, inl = reloc(F, i); e = GBm[i]; ok_r.append(math.hypot(x[0] - e[0], x[1] - e[1]) < 0.3 and abs(math.degrees(wrap(x[2] - e[2]))) < 3)
    t_rel = (time.perf_counter() - t0) / len(qi)
    ok_lc = []  # loop closure: the prediction off by about 1 m and 8 deg, a +-2.5 m / +-15 deg window
    for i in qi:
        e = GBm[i]; off = rng.normal(0, [0.7, 0.7, math.radians(5)]); x, inl = reloc(F, i, around=e + off)
        ok_lc.append(math.hypot(x[0] - e[0], x[1] - e[1]) < 0.15 and abs(math.degrees(wrap(x[2] - e[2]))) < 2)
    # tracking: start relocalized on the first scan (if that fails, the truth is used and counted)
    x, inl = reloc(F, 0); start_ok = math.hypot(x[0] - GBm[0, 0], x[1] - GBm[0, 1]) < 0.3
    if not start_ok: x = GBm[0].copy()
    idx = np.arange(0, len(stB), a.every); T = [x]; lost = 0; inls = []
    for j in range(1, len(idx)):
        du = compose(inv(ODB[idx[j - 1]]), ODB[idx[j]]); pred = compose(T[-1], du)
        x, inl = gn(F, pred, idx[j], prior=PRIOR); inls.append(inl)
        if inl < 0.3: x = pred; lost += 1
        T.append(x)
    T = np.array(T); err_abs = np.hypot(*(T[:, :2] - GBm[idx, :2]).T)
    print(f"{name:16s} | reloc {100*np.mean(ok_r):3.0f} % ({t_rel:.2f} s/scan) | loop closure {100*np.mean(ok_lc):3.0f} % | tracking: start {'reloc' if start_ok else 'TRUTH'}, "
          f"lost {100*lost/len(idx):4.1f} %, inliers {100*np.median(inls):3.0f} %, error in A's frame median {100*np.median(err_abs):5.1f} cm "
          f"p95 {100*np.percentile(err_abs,95):5.1f} cm, ATE(rigid) {ate(T, GBm[idx]):5.1f} cm")
