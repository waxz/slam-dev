"""Exhaustive loop search on the GPU over an exported SLAM result, then a pose-graph re-solve (docs/gpu_loop_search.md).

    gpu_loop_search.py <scans.bin> <trajectory.tum> <out.tum> [--gt gt.tum]

1. keyframes every --kf-dist m / --kf-deg deg; each gets a local map (scans within --win m of path, in its frame, from
   the input trajectory: locally accurate) -> a distance field (4 cm, +-16 m) and a min-pooled coarse field (a lower
   bound over 20 cm, as branch and bound uses);
2. pairs: keyframes apart in time (path > --min-sep m) whose estimated positions are within --radius m;
3. per pair, on the GPU: a coarse search over a window around the estimated relative pose (+-window m, +-window-deg),
   the best and the best distinct second; Gauss-Newton refinement on the fine field;
4. accepted if: inlier share (< 5 cm) >= --min-inl, the second peak clearly worse (ambiguity), not degenerate
   (the Hessian's weakest direction);
5. pose graph over the keyframes: the input trajectory's relative motions + the accepted loops (Cauchy), scipy;
   every scan moved with its keyframe.
"""
import argparse, json, math, time, numpy as np, torch
from scipy.ndimage import distance_transform_edt, minimum_filter
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

ap = argparse.ArgumentParser(); ap.add_argument("bin"); ap.add_argument("traj"); ap.add_argument("out"); ap.add_argument("--gt")
ap.add_argument("--kf-dist", type=float, default=0.5); ap.add_argument("--kf-deg", type=float, default=15)
ap.add_argument("--win", type=float, default=1.0); ap.add_argument("--min-sep", type=float, default=10.0)
ap.add_argument("--radius", type=float, default=6.0); ap.add_argument("--window", type=float, default=4.0)
ap.add_argument("--window-deg", type=float, default=30.0); ap.add_argument("--min-inl", type=float, default=0.6)
ap.add_argument("--amb", type=float, default=1.3); ap.add_argument("--min-eig", type=float, default=0.08)
ap.add_argument("--rmax", type=float, default=15.0); ap.add_argument("--json")
ap.add_argument("--chain", default="slam", choices=["slam", "odom", "both"],
                help="pose-graph chain edges: the input trajectory's relative motions, the wheel odometry's, or both")
ap.add_argument("--map-traj", default="slam", choices=["slam", "odom"], help="keyframe local maps from this trajectory")
ap.add_argument("--odom-sig", type=float, nargs=3, default=[0.02, 0.01, 0.5], help="odometry chain: m, per m, deg per m")
ap.add_argument("--exact-loops", action="store_true", help="diagnostic: the accepted pairs' loops replaced by the ground truth")
ap.add_argument("--odom-dist", action="store_true",
                help="input trajectory rebuilt with the wheel odometry's travelled distance (SLAM heading and direction)")
ap.add_argument("--gate", type=float, nargs=2, default=[0.5, 0.02],
                help="a loop may move the estimate by at most a + b x (path between the keyframes) m (drift bound)")
ap.add_argument("--compare", help="write the before / after maps, trajectories, loops and the aligned ground truth here (.npz)")
ap.add_argument("--map-vox", type=float, default=0.05, help="map voxel size for --compare (m)")
ap.add_argument("--oracle", action="store_true", help="diagnostic: keep only accepted loops right to 20 cm by the ground truth")
a = ap.parse_args(); dev = "cuda" if torch.cuda.is_available() else "cpu"; T0 = time.perf_counter()
import sys
def progress(stage, frac):  # for the web UI's job list: "progress <stage> <fraction>" on stderr
    print(f"progress {stage} {frac:.3f}", file=sys.stderr, flush=True)
RES, HALF = 0.04, 16.0; NC = int(2 * HALF / RES)

with open(a.bin, "rb") as f:
    n, nb = np.fromfile(f, "<i4", 2); np.fromfile(f, "<f8", 1); st = np.fromfile(f, "<f8", n)
    ang = np.fromfile(f, "<f8", nb); bt = np.fromfile(f, "<f8", nb); sc = np.fromfile(f, "<f4", n * nb).reshape(n, nb)
    OD = np.fromfile(f, "<f8", n * 3).reshape(n, 3)
def tum(p):
    x = np.loadtxt(p, ndmin=2); x = x[np.argsort(x[:, 0])]
    return x[:, 0], np.c_[x[:, 1], x[:, 2], np.unwrap(2 * np.arctan2(x[:, 6], x[:, 7]))]
tt, TT = tum(a.traj); keep = (st >= tt[0]) & (st <= tt[-1]); st, sc, OD = st[keep], sc[keep], OD[keep]; n = len(st)
OD[:, 2] = np.unwrap(OD[:, 2])
X = np.c_[[np.interp(st, tt, TT[:, k]) for k in range(3)]].T
X_in = X.copy()
sel = np.arange(0, nb, 2); ang, bt, sc = ang[sel], bt[sel], sc[:, sel]
ok = np.isfinite(sc) & (sc < a.rmax) & (sc > 0.05)

def ate(X):
    if not a.gt: return None
    tg, G = tum(a.gt); q = (tg >= st[0]) & (tg <= st[-1]); tq = tg[q]
    E = np.c_[[np.interp(tq, st, X[:, k]) for k in range(2)]].T; Gq = G[q, :2]
    ma, mb = E.mean(0), Gq.mean(0); U, _, Vt = np.linalg.svd((E - ma).T @ (Gq - mb))
    R = Vt.T @ np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    return round(float(np.sqrt(np.mean(np.sum(((E - ma) @ R.T + mb - Gq) ** 2, 1))) * 100), 2)

def compose(A, B):
    c, s = np.cos(A[..., 2]), np.sin(A[..., 2])
    return np.stack([A[..., 0] + c * B[..., 0] - s * B[..., 1], A[..., 1] + s * B[..., 0] + c * B[..., 1], A[..., 2] + B[..., 2]], -1)
def inv(A):
    c, s = np.cos(A[..., 2]), np.sin(A[..., 2])
    return np.stack([-c * A[..., 0] - s * A[..., 1], s * A[..., 0] - c * A[..., 1], -A[..., 2]], -1)
def wrap(x): return (x + np.pi) % (2 * np.pi) - np.pi

if a.odom_dist:  # per scan step: the SLAM step's direction and heading change, the odometry step's length
    rs = compose(inv(X[:-1]), X[1:]); ro = compose(inv(OD[:-1]), OD[1:])
    ls, lo_ = np.hypot(rs[:, 0], rs[:, 1]), np.hypot(ro[:, 0], ro[:, 1])
    k_ = np.where(ls > 1e-4, lo_ / np.maximum(ls, 1e-9), 1.0); rs[:, :2] *= k_[:, None]
    Xh = [X[0]]
    for r_ in rs:
        Xh.append(compose(Xh[-1], r_))
    X = np.array(Xh)
# deskewed scan points (scan frame)
dt = np.gradient(st); v = np.gradient(X, axis=0) / dt[:, None]
c0, s0 = np.cos(X[:, 2]), np.sin(X[:, 2]); vx, vy = c0 * v[:, 0] + s0 * v[:, 1], -s0 * v[:, 0] + c0 * v[:, 1]
w_ = v[:, 2:3] * bt[None]; r_ = np.where(ok, sc, 0)
P = np.stack([vx[:, None] * bt + np.cos(w_ + ang) * r_, vy[:, None] * bt + np.sin(w_ + ang) * r_], -1)

# keyframes
path = np.r_[0, np.cumsum(np.hypot(*np.diff(X[:, :2], axis=0).T))]
kf = [0]
for i in range(1, n):
    if path[i] - path[kf[-1]] >= a.kf_dist or abs(wrap(X[i, 2] - X[kf[-1], 2])) >= math.radians(a.kf_deg):
        kf.append(i)
kf = np.array(kf); K = len(kf)
fine = np.zeros((K, NC, NC), np.float16); coarse = np.zeros((K, NC, NC), np.float16); Q = []
rng = np.random.default_rng(0)
for k, i in enumerate(kf):
    if k % 25 == 0:
        progress("maps", k / K)
    win = np.flatnonzero(np.abs(path - path[i]) <= a.win)[::2]
    MT = OD if a.map_traj == "odom" else X
    rel = compose(inv(MT[i])[None], MT[win])                                                  # scans in kf frame
    c, s = np.cos(rel[:, 2])[:, None], np.sin(rel[:, 2])[:, None]
    pw = np.stack([rel[:, None, 0] + c * P[win, :, 0] - s * P[win, :, 1], rel[:, None, 1] + s * P[win, :, 0] + c * P[win, :, 1]], -1)[ok[win]]
    ij = np.floor((pw + HALF) / RES).astype(int); m = (ij >= 0).all(1) & (ij < NC).all(1); ij = ij[m]
    occ = np.zeros((NC, NC), bool); occ[ij[:, 1], ij[:, 0]] = True
    d = np.minimum(distance_transform_edt(~occ) * RES, 0.5)
    fine[k] = d; coarse[k] = minimum_filter(d, size=5)                                         # lower bound over 20 cm
    vox = np.unique(np.floor(pw[m] / 0.15).astype(int), axis=0, return_index=True)[1]         # query cloud: 15 cm voxels
    q = pw[m][vox]; Q.append(q[rng.choice(len(q), min(256, len(q)), replace=False)] if len(q) else np.zeros((1, 2)))
t_maps = time.perf_counter() - T0
Ft = torch.tensor(fine, device=dev)[:, None]; Ct = torch.tensor(coarse, device=dev)[:, None]
NP = 256; Qt = torch.zeros((K, NP, 2), device=dev); Qm = torch.zeros((K, NP), device=dev)
for k, q in enumerate(Q):
    Qt[k, :len(q)] = torch.tensor(q, dtype=torch.float32); Qm[k, :len(q)] = 1

# candidate pairs: far apart along the path, near in the estimate
KX = X[kf]; D = np.hypot(KX[:, None, 0] - KX[None, :, 0], KX[:, None, 1] - KX[None, :, 1])
sep = np.abs(path[kf][:, None] - path[kf][None, :])
J, Kq = np.nonzero((D < a.radius) & (sep > a.min_sep) & (np.arange(K)[:, None] < np.arange(K)[None, :]))  # ref j < query k
init = compose(inv(KX[J]), KX[Kq])                                                            # k in j's frame (estimate)

# coarse grid of offsets around the estimate
gx = torch.arange(-a.window, a.window + 1e-6, 0.2, device=dev); gth = torch.arange(-a.window_deg, a.window_deg + 1e-6, 3.0, device=dev) * math.pi / 180
G = torch.stack(torch.meshgrid(gx, gx, gth, indexing="ij"), -1).reshape(-1, 3)                # (NG,3)
sub = torch.arange(0, NP, 4, device=dev)                                                      # 64 query points for the coarse pass

def sample(F, idx, pts):  # F (K,1,H,W); idx (B,); pts (B,M,2) in ref frame -> (B,M)
    g = (pts + HALF) / (2 * HALF) * 2 - 1
    return torch.nn.functional.grid_sample(F[idx].float(), g[:, :, None], align_corners=False, padding_mode="border")[:, 0, :, 0]

def tf(pose, pts):  # pose (B,...,3), pts (B,M,2) broadcast
    c, s = torch.cos(pose[..., 2:3]), torch.sin(pose[..., 2:3])
    return torch.stack([pose[..., 0:1] + c * pts[..., 0] - s * pts[..., 1], pose[..., 1:2] + s * pts[..., 0] + c * pts[..., 1]], -1)

loops = []; t1 = time.perf_counter(); BATCH = 8
It = torch.tensor(init, dtype=torch.float32, device=dev)
for b0 in range(0, len(J), BATCH):
    if (b0 // BATCH) % 50 == 0:
        progress("search", b0 / max(len(J), 1))
    jb = torch.tensor(J[b0:b0 + BATCH], device=dev); kb = torch.tensor(Kq[b0:b0 + BATCH], device=dev); B = len(jb)
    I0 = It[b0:b0 + BATCH]
    # poses: init (+) offset, as (B,NG,3)
    c, s = torch.cos(I0[:, None, 2]), torch.sin(I0[:, None, 2])
    Pz = torch.stack([I0[:, None, 0] + c * G[None, :, 0] - s * G[None, :, 1], I0[:, None, 1] + s * G[None, :, 0] + c * G[None, :, 1],
                      I0[:, None, 2] + G[None, :, 2]], -1)
    q = Qt[kb][:, sub]; qm = Qm[kb][:, sub]                                                    # (B,64,2)
    cc, ss = torch.cos(Pz[..., 2])[..., None], torch.sin(Pz[..., 2])[..., None]                # (B,NG,1)
    pts = torch.stack([Pz[..., 0:1] + cc * q[:, None, :, 0] - ss * q[:, None, :, 1], Pz[..., 1:2] + ss * q[:, None, :, 0] + cc * q[:, None, :, 1]], -1)
    d = sample(Ct, jb, pts.reshape(B, -1, 2)).reshape(B, len(G), -1)
    score = (d.clamp(max=0.3) * qm[:, None]).sum(-1) / qm.sum(-1, keepdim=True).clamp(min=1)  # (B,NG)
    best = score.argmin(1); bp = Pz[torch.arange(B), best]
    far = (torch.hypot(Pz[..., 0] - bp[:, None, 0], Pz[..., 1] - bp[:, None, 1]) > 0.6) | ((Pz[..., 2] - bp[:, None, 2]).abs() > math.radians(8))
    second = torch.where(far, score, torch.full_like(score, 1e9)).min(1).values; first = score[torch.arange(B), best]
    # refine on the fine field, all 256 points
    x = bp.clone(); q = Qt[kb]; qm = Qm[kb]
    for _ in range(12):
        p_ = tf(x, q); dd = sample(Ft, jb, p_)
        e = 1e-3; gxd = (sample(Ft, jb, p_ + torch.tensor([RES, 0], device=dev)) - sample(Ft, jb, p_ - torch.tensor([RES, 0], device=dev))) / (2 * RES)
        gyd = (sample(Ft, jb, p_ + torch.tensor([0, RES], device=dev)) - sample(Ft, jb, p_ - torch.tensor([0, RES], device=dev))) / (2 * RES)
        c, s = torch.cos(x[:, 2:3]), torch.sin(x[:, 2:3])
        dthx, dthy = -s * q[..., 0] - c * q[..., 1], c * q[..., 0] - s * q[..., 1]
        Jm = torch.stack([gxd, gyd, gxd * dthx + gyd * dthy], -1)
        w = qm * (dd < 0.3).float() * torch.where(dd < 0.05, 1.0, 0.05 / dd.clamp(min=1e-6))
        H = torch.einsum("bni,bnj,bn->bij", Jm, Jm, w) + 1e-4 * torch.eye(3, device=dev)
        x = x - torch.linalg.solve(H, torch.einsum("bni,bn,bn->bi", Jm, dd, w)[..., None])[..., 0]
    dd = sample(Ft, jb, tf(x, q)); inl = ((dd < 0.05).float() * qm).sum(1) / qm.sum(1).clamp(min=1)
    ev = torch.linalg.eigvalsh(H[:, :2, :2]); eig = ev[:, 0] / ev[:, 1].clamp(min=1e-9)
    for t in range(B):
        loops.append((int(jb[t]), int(kb[t]), x[t].tolist(), float(inl[t]), float(second[t] / first[t].clamp(min=1e-4)), float(eig[t])))
torch.cuda.synchronize(); t_search = time.perf_counter() - t1

L = np.array([(j, k, *p, i_, am, eg) for j, k, p, i_, am, eg in loops]) if loops else np.zeros((0, 8))
acc = (L[:, 5] >= a.min_inl) & (L[:, 6] >= a.amb) & (L[:, 7] >= a.min_eig)
if len(L):
    shift = compose(inv(init), L[:, 2:5]); bound = a.gate[0] + a.gate[1] * sep[J, Kq]
    acc &= np.hypot(shift[:, 0], shift[:, 1]) <= bound
ap2 = getattr(a, "oracle", False)
# ground truth check of the accepted loops (diagnostic only)
loop_err = None
if a.gt and acc.any():
    tg, Gt = tum(a.gt); GK = np.c_[[np.interp(st[kf], tg, Gt[:, c_]) for c_ in range(3)]].T
    tr = compose(inv(GK[L[acc, 0].astype(int)]), GK[L[acc, 1].astype(int)]); me = L[acc, 2:5]
    loop_err = np.hypot(tr[:, 0] - me[:, 0], tr[:, 1] - me[:, 1])

if a.gt and len(L):  # diagnostics: every pair's error against the truth, and whether the truth was inside the window
    tg, Gt = tum(a.gt); GK = np.c_[[np.interp(st[kf], tg, Gt[:, c_]) for c_ in range(3)]].T
    trA = compose(inv(GK[L[:, 0].astype(int)]), GK[L[:, 1].astype(int)])
    errA = np.hypot(trA[:, 0] - L[:, 2], trA[:, 1] - L[:, 3])
    offs = compose(inv(init), trA); inwin = (np.abs(offs[:, 0]) < a.window) & (np.abs(offs[:, 1]) < a.window) & (np.degrees(np.abs(wrap(offs[:, 2]))) < a.window_deg)
    np.savez(a.out + ".diag.npz", L=L, err=errA, inwin=inwin, acc=acc, trueD=np.hypot(trA[:, 0], trA[:, 1]), off=offs)
if a.oracle and a.gt:
    acc = acc & (errA <= 0.2)
# pose graph over keyframes
R0 = compose(inv(KX[:-1]), KX[1:]); dist = np.hypot(R0[:, 0], R0[:, 1])
sc_xy = 0.01 + 0.01 * dist; sc_th = math.radians(0.2) + math.radians(0.5) * dist
LA = L[acc]; li, lk, lm = LA[:, 0].astype(int), LA[:, 1].astype(int), LA[:, 2:5].copy()
if a.exact_loops and a.gt:
    lm = trA[acc]
KO = OD[kf]; RO = compose(inv(KO[:-1]), KO[1:]); do = np.hypot(RO[:, 0], RO[:, 1])
so_xy = a.odom_sig[0] * 0.5 + a.odom_sig[1] * do; so_th = math.radians(a.odom_sig[2]) * np.maximum(do, 0.1) + math.radians(0.1)
# edges: (i, j, measured j in i's frame, sigma xy, sigma th, robust?)
E_i, E_j, E_z, E_sx, E_st, E_rob = [], [], [], [], [], []
def add(i, j, z, sx, sth, rob):
    E_i.append(i); E_j.append(j); E_z.append(z); E_sx.append(sx); E_st.append(sth); E_rob.append(np.full(len(i), rob))
ch = np.arange(K - 1)
if a.chain in ("slam", "both"):
    add(ch, ch + 1, R0, sc_xy, np.full(K - 1, 1.0) * sc_th, False)
if a.chain in ("odom", "both"):
    add(ch, ch + 1, RO, so_xy, so_th, False)
if len(li):
    add(li, lk, lm, np.full(len(li), 0.03), np.full(len(li), math.radians(0.5)), True)
E_i, E_j, E_z = np.concatenate(E_i), np.concatenate(E_j), np.concatenate(E_z)
E_sx, E_st, E_rob = np.concatenate(E_sx), np.concatenate(E_st), np.concatenate(E_rob)
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

def residuals(Z):
    ti, tj = Z[E_i], Z[E_j]; c, s_ = np.cos(ti[:, 2]), np.sin(ti[:, 2]); d = tj[:, :2] - ti[:, :2]
    r = np.c_[c * d[:, 0] + s_ * d[:, 1] - E_z[:, 0], -s_ * d[:, 0] + c * d[:, 1] - E_z[:, 1], wrap(tj[:, 2] - ti[:, 2] - E_z[:, 2])]
    return r, c, s_, d

def solve(Z, scales=(300.0, 100.0, 30.0, 10.0, 3.0), iters=8):
    """Gauss-Newton, sparse Cholesky-like direct solve, IRLS Cauchy weights on the loop edges, scale annealed (GNC)."""
    m = len(E_i)
    for fs in scales:
        for _ in range(iters):
            r, c, s_, d = residuals(Z)
            wsx, wst = 1 / E_sx ** 2, 1 / E_st ** 2
            u2 = (r[:, 0] ** 2 + r[:, 1] ** 2) * wsx + r[:, 2] ** 2 * wst
            w = np.where(E_rob, 1 / (1 + u2 / fs ** 2), 1.0)
            # Jacobian blocks: rows (x, y, th) per edge; columns i (3) and j (3)
            Ji = np.zeros((m, 3, 3)); Jj = np.zeros((m, 3, 3))
            Ji[:, 0, 0], Ji[:, 0, 1] = -c, -s_; Ji[:, 1, 0], Ji[:, 1, 1] = s_, -c
            Ji[:, 0, 2] = -s_ * d[:, 0] + c * d[:, 1]; Ji[:, 1, 2] = -c * d[:, 0] - s_ * d[:, 1]; Ji[:, 2, 2] = -1
            Jj[:, 0, 0], Jj[:, 0, 1] = c, s_; Jj[:, 1, 0], Jj[:, 1, 1] = -s_, c; Jj[:, 2, 2] = 1
            Wd = np.stack([wsx, wsx, wst], -1) * w[:, None]                                     # (m,3) diagonal weights
            rows, cols, vals = [], [], []; g = np.zeros(3 * K)
            for A, ia in ((Ji, E_i), (Jj, E_j)):
                np.add.at(g, (3 * ia[:, None] + np.arange(3)).ravel(), np.einsum("mki,mk,mk->mi", A, Wd, r).ravel())
                for B, ib in ((Ji, E_i), (Jj, E_j)):
                    blk = np.einsum("mki,mk,mkj->mij", A, Wd, B)
                    rr = (3 * ia[:, None, None] + np.arange(3)[None, :, None]).repeat(3, 2)
                    cc = (3 * ib[:, None, None] + np.arange(3)[None, None, :]).repeat(3, 1)
                    rows.append(rr.ravel()); cols.append(cc.ravel()); vals.append(blk.ravel())
            rows = np.concatenate(rows + [np.arange(3)]); cols = np.concatenate(cols + [np.arange(3)])
            vals = np.concatenate(vals + [np.full(3, 1e8)])                                    # gauge: the first keyframe
            H = coo_matrix((vals, (rows, cols)), shape=(3 * K, 3 * K)).tocsc()
            dz = spsolve(H, -g).reshape(-1, 3)
            Z = Z + dz
            if np.abs(dz).max() < 1e-6:
                break
    r, *_ = residuals(Z)
    u2 = (r[:, 0] ** 2 + r[:, 1] ** 2) / E_sx ** 2 + r[:, 2] ** 2 / E_st ** 2
    return Z, u2

t2 = time.perf_counter(); progress("graph", 0.0)
sol, u2 = solve(KX.copy())
loop_u = u2[E_rob]
print(json.dumps({"loops_inlying_after_solve_3sigma": int((loop_u < 9).sum()), "loops": int(E_rob.sum())}))
owner = np.searchsorted(kf, np.arange(n), side="right") - 1
Xn = compose(sol[owner], compose(inv(KX[owner]), X)); t_graph = time.perf_counter() - t2
if a.compare:  # the maps from the same scans at the input and at the refined poses, for the viewer's comparison
    progress("export", 0.0)
    def cloud(T):
        idx = np.arange(0, n, max(1, n // 1500))                                                # at most ~1500 scans
        c, s_ = np.cos(T[idx, 2])[:, None], np.sin(T[idx, 2])[:, None]
        W = np.stack([T[idx, None, 0] + c * P[idx, :, 0] - s_ * P[idx, :, 1], T[idx, None, 1] + s_ * P[idx, :, 0] + c * P[idx, :, 1]], -1)[ok[idx]]
        v = np.floor(W / a.map_vox).astype(np.int64)
        _, first, cnt = np.unique(v, axis=0, return_index=True, return_counts=True)
        return W[first[cnt >= 2]].astype(np.float32)                                            # cells hit at least twice
    extra = {}
    if a.gt:
        tg, Gt = tum(a.gt); q = (tg >= st[0]) & (tg <= st[-1]); tq = tg[q][:: max(1, q.sum() // 5000)]
        E = np.c_[[np.interp(tq, st, Xn[:, k]) for k in range(2)]].T; Gq = np.c_[[np.interp(tq, tg, Gt[:, k]) for k in range(2)]].T
        mb, ma = E.mean(0), Gq.mean(0); U, _, Vt = np.linalg.svd((Gq - ma).T @ (E - mb))                # ground truth onto the result
        R = Vt.T @ np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
        extra["gt"] = ((Gq - ma) @ R.T + mb).astype(np.float32)
    LA_ = L[acc] if len(L) else np.zeros((0, 8))
    lp = np.c_[KX[LA_[:, 0].astype(int), :2], KX[LA_[:, 1].astype(int), :2]] if len(LA_) else np.zeros((0, 4))
    lq = np.c_[sol[LA_[:, 0].astype(int), :2], sol[LA_[:, 1].astype(int), :2]] if len(LA_) else np.zeros((0, 4))
    step = max(1, n // 20000)
    np.savez_compressed(a.compare, map_in=cloud(X_in), map_out=cloud(Xn), traj_in=X_in[::step, :2].astype(np.float32),
                        traj_out=Xn[::step, :2].astype(np.float32), loops_in=lp.astype(np.float32),
                        loops_out=lq.astype(np.float32), **extra)
with open(a.out, "w") as f:
    for t, (x_, y_, h) in zip(st, Xn):
        f.write(f"{t:.6f} {x_:.6f} {y_:.6f} 0 0 0 {math.sin(h/2):.9f} {math.cos(h/2):.9f}\n")
def gt_report(T):
    """Errors against the ground truth: absolute after a rigid fit (position and heading), relative over 1 m and 10 m of
    path (drift, independent of the fit), path length against the truth, and the error along the path (for a chart)."""
    tg, Gt = tum(a.gt); q = (tg >= st[0]) & (tg <= st[-1]); tq = tg[q]
    E = np.c_[[np.interp(tq, st, T[:, k]) for k in range(3)]].T; G = np.c_[[np.interp(tq, tg, Gt[:, k]) for k in range(3)]].T
    ma, mb = E[:, :2].mean(0), G[:, :2].mean(0); U, _, Vt = np.linalg.svd((E[:, :2] - ma).T @ (G[:, :2] - mb))
    R = Vt.T @ np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    e = np.hypot(*((E[:, :2] - ma) @ R.T + mb - G[:, :2]).T)
    dth = math.atan2(R[1, 0], R[0, 0]); eh = np.degrees(np.abs(wrap(E[:, 2] + dth - G[:, 2])))
    eh = np.abs(eh - np.median(eh)) if len(eh) else eh                                         # heading: offset removed
    # path distances on poses >= 10 cm apart (a jittery reference, e.g. OpenLORIS's, inflates its length otherwise)
    keep = [0]
    for i_ in range(1, len(G)):
        if math.hypot(G[i_, 0] - G[keep[-1], 0], G[i_, 1] - G[keep[-1], 1]) >= 0.10:
            keep.append(i_)
    keep = np.array(keep); Gk, Ek = G[keep], E[keep]
    dk = np.r_[0, np.cumsum(np.hypot(*np.diff(Gk[:, :2], axis=0).T))]
    dist = np.interp(np.arange(len(G)), keep, dk)                                               # every pose's distance
    def rpe(d):
        j = np.searchsorted(dk, dk + d); ok_ = j < len(dk); i_, j_ = np.flatnonzero(ok_), j[ok_]
        if not len(i_):
            return None
        re_ = compose(inv(Ek[i_]), Ek[j_]); rg = compose(inv(Gk[i_]), Gk[j_])
        et = np.hypot(re_[:, 0] - rg[:, 0], re_[:, 1] - rg[:, 1]); er = np.degrees(np.abs(wrap(re_[:, 2] - rg[:, 2])))
        return {"t_mean_cm": round(float(et.mean()) * 100, 2), "t_rmse_cm": round(float(np.sqrt(np.mean(et ** 2))) * 100, 2),
                "t_pct": round(float(et.mean() / d) * 100, 2), "r_mean_deg": round(float(er.mean()), 3), "n": int(len(i_))}
    k = np.linspace(0, len(e) - 1, min(400, len(e))).astype(int)
    return {"ate_rmse_cm": round(float(np.sqrt(np.mean(e ** 2))) * 100, 2), "ate_mean_cm": round(float(e.mean()) * 100, 2),
            "ate_median_cm": round(float(np.median(e)) * 100, 2), "ate_p95_cm": round(float(np.percentile(e, 95)) * 100, 2),
            "ate_max_cm": round(float(e.max()) * 100, 2), "heading_rmse_deg": round(float(np.sqrt(np.mean(eh ** 2))), 3),
            "rpe_1m": rpe(1.0), "rpe_10m": rpe(10.0),
            "length_ratio": round(float(np.sum(np.hypot(*np.diff(Ek[:, :2], axis=0).T)) / max(dk[-1], 1e-9)), 4),
            "path_m": round(float(dk[-1]), 1), "poses": int(len(e)),
            "series": {"dist_m": np.round(dist[k], 2).tolist(), "err_cm": np.round(e[k] * 100, 2).tolist(),
                       "t_s": np.round(tq[k] - tq[0], 2).tolist()}}

report = None
if a.gt:
    progress("report", 0.0)
    report = {"before": gt_report(X_in), "after": gt_report(Xn), "gt": a.gt}
out = {"ate_input_cm": ate(X_in), "keyframes": K, "pairs": int(len(J)), "accepted": int(acc.sum()), "ate_before_cm": ate(X), "ate_after_cm": ate(Xn),
       "accepted_loop_err_cm_p50": None if loop_err is None else round(float(np.median(loop_err)) * 100, 1),
       "accepted_loops_wrong_gt_20cm": None if loop_err is None else int((loop_err > 0.2).sum()),
       "t_maps_s": round(t_maps, 1), "t_gpu_search_s": round(t_search, 1), "t_graph_s": round(t_graph, 1)}
print(json.dumps(out))
out["gt_report"] = report
if a.json: json.dump(out, open(a.json, "w"))
