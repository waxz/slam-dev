"""Q7: free space as an image. Islands (non-free regions enclosed by free space) = clutter; walls = the non-free
structure connected to the outside. Segments on islands are dropped; scored against the true plan."""
import sys, json, math, numpy as np
from scipy import ndimage
sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts")
import walls as W
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
D, traj, tag = sys.argv[1], sys.argv[2], sys.argv[3]
env = json.load(open(f"{D}/env.json")); gw = np.array(env["walls"], float).reshape(-1, 4); go = np.array(env.get("obstacles", []), float).reshape(-1, 4)
ga = np.array(env.get("arcs", []), float).reshape(-1, 5) if env.get("arcs") else None
st, ang, sc, bt = W.read_bin(f"{D}/scans_odom_imu_bt.bin"); gt_t, G = W.read_tum(f"{D}/gt.tum"); seen = W.map_points(st, ang, sc, gt_t, G, every=4, beam_time=bt)
tt, P = W.read_tum(traj)
if traj.endswith("gt.tum"): pass
else:  # into the world frame
    k = np.clip(np.searchsorted(gt_t, tt), 0, len(gt_t) - 1); ok = np.abs(gt_t[k] - tt) < 0.02
    A, B = P[ok, :2], G[k[ok], :2]; ma, mb = A.mean(0), B.mean(0); U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb)); R = (U @ Vt).T
    if np.linalg.det(R) < 0: Vt[-1] *= -1; R = (U @ Vt).T
    P = np.c_[(P[:, :2] - ma) @ R.T + mb, P[:, 2] + math.atan2(R[1, 0], R[0, 0])]
pts = W.map_points(st, ang, sc, tt, P, beam_time=bt)
# free-space image: beams marked free up to 10 cm before their hit (every 3rd scan and beam, 5 cm cells)
RES = 0.05; lo = pts.min(0) - 2; hi = pts.max(0) + 2; NX, NY = np.ceil((hi - lo) / RES).astype(int)
free = np.zeros((NY, NX), np.int32); hit = np.zeros((NY, NX), np.int32)
k = np.clip(np.searchsorted(tt, st), 0, len(tt) - 1)
STEP = int(sys.argv[4]) if len(sys.argv) > 4 else 1   # every STEP-th scan and beam
ss = np.arange(0, 15, 0.04); acc = np.zeros(NX * NY, np.int64)
for i in range(0, len(st), STEP):
    x, y, h = P[k[i]]; r = sc[i, ::STEP]; a = ang[::STEP]; okb = np.isfinite(r) & (r > 0.1) & (r < 15)
    r, a = r[okb], a[okb] + h
    L = ss[None, :] < (r[:, None] - 0.10)
    X = x + ss[None, :] * np.cos(a)[:, None]; Y = y + ss[None, :] * np.sin(a)[:, None]
    ix = ((X[L] - lo[0]) / RES).astype(np.int64); iy = ((Y[L] - lo[1]) / RES).astype(np.int64)
    m = (ix >= 0) & (ix < NX) & (iy >= 0) & (iy < NY)
    acc += np.bincount(iy[m] * NX + ix[m], minlength=NX * NY)
free = acc.reshape(NY, NX)
ij = ((pts - lo) / RES).astype(int); np.add.at(hit, (ij[:, 1], ij[:, 0]), 1)
HIT = hit >= 2
F = (free >= 2) & ~HIT                    # a hit cell is never free (grazing rays pass through wall faces)
# non-free components; those not touching the border and fully enclosed by free space are islands (clutter)
lab, n = ndimage.label(~F)
border = set(np.unique(np.r_[lab[0], lab[-1], lab[:, 0], lab[:, -1]]))
area = ndimage.sum(np.ones_like(lab), lab, index=np.arange(1, n + 1))
island = np.zeros(n + 1, bool)
sl = ndimage.find_objects(lab)
for c in range(1, n + 1):
    if c in border or area[c - 1] * RES * RES >= float(sys.argv[6] if len(sys.argv) > 6 else 2.5) or sl[c - 1] is None: continue
    ys_, xs_ = np.nonzero(lab[sl[c - 1]] == c); Q = np.c_[xs_, ys_] * RES
    if len(Q) < 4: continue
    V = np.linalg.svd(Q - Q.mean(0), full_matrices=False)[2]; width = np.ptp((Q - Q.mean(0)) @ V[1]) + RES
    # enclosed by free space, hit, and two-dimensional (a box, a column); a thin enclosed line is a wall stub
    island[c] = int((HIT[sl[c - 1]] & (lab[sl[c - 1]] == c)).sum()) >= 10 and width > 0.20
isl = island[lab]
segs, arcs, _, _ = W.extract_field(pts)
def on_island(s):
    q = np.linspace(s["p0"], s["p1"], max(3, int(s["len"] / 0.05))); ii = ((q - lo) / RES).astype(int)
    ii = np.clip(ii, 0, [NX - 1, NY - 1])
    # a 1-cell dilation: the ridge may sit on the island's edge
    v = ndimage.binary_dilation(isl, iterations=int(sys.argv[5]) if len(sys.argv) > 5 else 0)[ii[:, 1], ii[:, 0]] if (int(sys.argv[5]) if len(sys.argv) > 5 else 0) > 0 else isl[ii[:, 1], ii[:, 0]]
    return v.mean() > 0.5
keep = [s for s in segs if not on_island(s)]
def M(S, A):
    m = W.metrics(S, [], gw, go, seen, arcs=list(A), gt_arcs=ga)
    return " ".join(f"{k_}={m.get(k_)}" for k_ in ("segments", "coverage_pct", "precision_pct", "on_clutter_pct", "spurious_pct"))
print(f"[{tag}] islands {island.sum()} ({isl.sum()*RES*RES:.1f} m2)")
print(f"  all segments        {M(segs, arcs)}")
print(f"  islands removed     {M(keep, arcs)}")
img = np.zeros((NY, NX, 3)); img[F] = (0.85, 0.92, 1.0); img[hit >= 2] = (0.2, 0.2, 0.2); img[isl & (hit >= 2)] = (0.9, 0.3, 0.1)
plt.figure(figsize=(9, 9)); plt.imshow(img, origin="lower"); plt.axis("off"); plt.title(f"{tag}: free (blue), structure (dark), islands = clutter (orange)")
plt.savefig(f"q7_{tag}.png", dpi=70, bbox_inches="tight")
