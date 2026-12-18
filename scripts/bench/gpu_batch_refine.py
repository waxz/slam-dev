"""Batch refinement of an exported SLAM result on the GPU (docs/gpu_batch_refine.md).

    gpu_batch_refine.py <scans.bin> <trajectory.tum> <out.tum> [--gt gt.tum] [--iters 4] [--folds 8]

Each outer iteration:
  1. point map from all scans at the current poses (2.5 cm grid), K time folds: fold k's map leaves out fold k's own
     scans (no self-attraction); truncated distance fields (scipy EDT);
  2. every scan matched at once against its fold's field on the GPU (batched Gauss-Newton, Huber): a pose z_i and its
     information H_i;
  3. smoothing: poses x minimise sum (x_i - z_i)' H_i (x_i - z_i) + the consecutive relative motions of the input
     trajectory as priors (sparse least squares).
The input trajectory's local shape is kept; scan-to-map evidence from other times (revisits) moves it.
"""
import argparse, json, math, time, numpy as np, torch
from scipy.ndimage import distance_transform_edt
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

ap = argparse.ArgumentParser(); ap.add_argument("bin"); ap.add_argument("traj"); ap.add_argument("out")
ap.add_argument("--gt"); ap.add_argument("--iters", type=int, default=4); ap.add_argument("--folds", type=int, default=8)
ap.add_argument("--res", type=float, default=0.025); ap.add_argument("--rel-xy", type=float, default=0.005)
ap.add_argument("--rel-th", type=float, default=0.1, help="deg"); ap.add_argument("--pt-sigma", type=float, default=0.05)
ap.add_argument("--every", type=int, default=2, help="beam stride"); ap.add_argument("--rmax", type=float, default=15)
a = ap.parse_args(); dev = "cuda"

with open(a.bin, "rb") as f:
    n, nb = np.fromfile(f, "<i4", 2); np.fromfile(f, "<f8", 1); st = np.fromfile(f, "<f8", n)
    ang = np.fromfile(f, "<f8", nb); bt = np.fromfile(f, "<f8", nb); sc = np.fromfile(f, "<f4", n * nb).reshape(n, nb)
def tum(p):
    x = np.loadtxt(p, ndmin=2); x = x[np.argsort(x[:, 0])]
    return x[:, 0], np.c_[x[:, 1], x[:, 2], np.unwrap(2 * np.arctan2(x[:, 6], x[:, 7]))]
tt, TT = tum(a.traj)
keep = (st >= tt[0]) & (st <= tt[-1]); st, sc = st[keep], sc[keep]; n = len(st)
X = np.c_[[np.interp(st, tt, TT[:, k]) for k in range(3)]].T                                  # poses at the scan stamps
sel = np.arange(0, nb, a.every); ang, bt, sc = ang[sel], bt[sel], sc[:, sel]
ok = np.isfinite(sc) & (sc < a.rmax) & (sc > 0.05)
Pl0 = np.stack([np.where(ok, sc, 0) * np.cos(ang), np.where(ok, sc, 0) * np.sin(ang)], -1)     # (n,nb,2)

def ate(X):
    if not a.gt: return None
    tg, G = tum(a.gt); q = (tg >= st[0]) & (tg <= st[-1]); tq = tg[q]
    E = np.c_[[np.interp(tq, st, X[:, k]) for k in range(2)]].T; Gq = G[q, :2]
    ma, mb = E.mean(0), Gq.mean(0); U, _, Vt = np.linalg.svd((E - ma).T @ (Gq - mb))
    R = Vt.T @ np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    return float(np.sqrt(np.mean(np.sum(((E - ma) @ R.T + mb - Gq) ** 2, 1))) * 100)

def deskewed(X):  # each beam moved from its own time to the scan stamp, with the trajectory's own twist
    dt = np.gradient(st); v = np.gradient(X, axis=0) / dt[:, None]
    c, s = np.cos(X[:, 2]), np.sin(X[:, 2]); vx, vy = c * v[:, 0] + s * v[:, 1], -s * v[:, 0] + c * v[:, 1]
    w = v[:, 2:3] * bt[None]; tx, ty = vx[:, None] * bt[None], vy[:, None] * bt[None]
    P = np.stack([tx + np.cos(w) * Pl0[..., 0] - np.sin(w) * Pl0[..., 1], ty + np.sin(w) * Pl0[..., 0] + np.cos(w) * Pl0[..., 1]], -1)
    return np.where(ok[..., None], P, 0)

def world(X, P):
    c, s = np.cos(X[:, 2])[:, None], np.sin(X[:, 2])[:, None]
    return np.stack([X[:, None, 0] + c * P[..., 0] - s * P[..., 1], X[:, None, 1] + s * P[..., 0] + c * P[..., 1]], -1)

fold = (np.arange(n) * a.folds) // n
def fields(Pw):
    lo = Pw[ok].min(0) - 1; hi = Pw[ok].max(0) + 1; W, H = (np.ceil((hi - lo) / a.res)).astype(int)
    ij = np.floor((Pw - lo) / a.res).astype(int); F = []
    cnt_all = np.zeros((a.folds, H, W), np.int32)
    for k in range(a.folds):
        m = ok & (fold[:, None] == k); np.add.at(cnt_all[k], (ij[m][:, 1], ij[m][:, 0]), 1)
    tot = cnt_all.sum(0)
    for k in range(a.folds):
        occ = (tot - cnt_all[k]) >= 2
        F.append(np.minimum(distance_transform_edt(~occ) * a.res, 0.3).astype(np.float32))
    return lo, (W, H), torch.tensor(np.stack(F), device=dev)[:, None]                          # (K,1,H,W)

def match(X, P, lo, WH, F, iters=10, huber=0.05):
    W, H = WH; Xt = torch.tensor(X, dtype=torch.float32, device=dev); Pt = torch.tensor(P, dtype=torch.float32, device=dev)
    okt = torch.tensor(ok, device=dev); ft = torch.tensor(fold, device=dev); lot = torch.tensor(lo, dtype=torch.float32, device=dev)
    def look(Pw):  # per-fold lookup: (n,nb,2) -> d, grad
        out_d = torch.zeros(Pw.shape[:2], device=dev); out_g = torch.zeros(Pw.shape, device=dev)
        for k in range(a.folds):
            m = ft == k; g = (Pw[m] - lot) / (torch.tensor([W, H], device=dev) * a.res) * 2 - 1
            def s(ox, oy):
                q = g.clone(); q[..., 0] += ox * 2 / W; q[..., 1] += oy * 2 / H
                return torch.nn.functional.grid_sample(F[k:k + 1], q.reshape(1, -1, 1, 2), align_corners=False, padding_mode="border").reshape(q.shape[:-1])
            out_d[m] = s(0, 0); out_g[m] = torch.stack([(s(1, 0) - s(-1, 0)), (s(0, 1) - s(0, -1))], -1) / (2 * a.res)
        return out_d, out_g
    for _ in range(iters):
        c, s_ = torch.cos(Xt[:, 2])[:, None], torch.sin(Xt[:, 2])[:, None]
        Pw = torch.stack([Xt[:, None, 0] + c * Pt[..., 0] - s_ * Pt[..., 1], Xt[:, None, 1] + s_ * Pt[..., 0] + c * Pt[..., 1]], -1)
        d, gr = look(Pw)
        dth = torch.stack([-s_ * Pt[..., 0] - c * Pt[..., 1], c * Pt[..., 0] - s_ * Pt[..., 1]], -1)
        J = torch.stack([gr[..., 0], gr[..., 1], (gr * dth).sum(-1)], -1)
        w = okt.float() * (d < 0.29).float() * torch.where(d.abs() < huber, 1.0, huber / d.abs().clamp(min=1e-9))
        Hm = torch.einsum("bni,bnj,bn->bij", J, J, w) + 1e-4 * torch.eye(3, device=dev)
        Xt = Xt - torch.linalg.solve(Hm, torch.einsum("bni,bn,bn->bi", J, d, w)[..., None])[..., 0]
    inl = (w > 0).float().sum(1)
    return Xt.cpu().numpy(), (Hm / a.pt_sigma ** 2).cpu().numpy(), (w * d * d).sum(1).cpu().numpy() / inl.clamp(min=1).cpu().numpy(), inl.cpu().numpy()

def rel(X):
    d = X[1:, :2] - X[:-1, :2]; c, s = np.cos(X[:-1, 2]), np.sin(X[:-1, 2])
    return np.c_[c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], X[1:, 2] - X[:-1, 2]]

def smooth(X0, Z, Hz, R0):
    L = np.linalg.cholesky(Hz + 1e-9 * np.eye(3)).transpose(0, 2, 1)                             # L' L = H
    sr = np.array([a.rel_xy, a.rel_xy, math.radians(a.rel_th)])
    def res(x):
        x = x.reshape(-1, 3); u = np.einsum("bij,bj->bi", L, x - Z).ravel()
        return np.r_[u, ((rel(x) - R0) / sr).ravel(), (x[0] - X0[0]) * 1e3]
    S = lil_matrix((3 * n + 3 * (n - 1) + 3, 3 * n), dtype=np.int8)
    for i in range(n):
        S[3 * i:3 * i + 3, 3 * i:3 * i + 3] = 1
    for i in range(n - 1):
        S[3 * n + 3 * i:3 * n + 3 * i + 3, 3 * i:3 * i + 6] = 1
    S[-3:, :3] = 1
    return least_squares(res, X0.ravel(), jac_sparsity=S, method="trf", x_scale="jac", max_nfev=30).x.reshape(-1, 3)

R0 = rel(X); log = [{"iter": 0, "ate_cm": ate(X)}]; print(json.dumps(log[-1]))
for it in range(1, a.iters + 1):
    t0 = time.perf_counter(); P = deskewed(X); lo, WH, F = fields(world(X, P)); t1 = time.perf_counter()
    torch.cuda.synchronize(); Z, Hz, cost, inl = match(X, P, lo, WH, F); torch.cuda.synchronize(); t2 = time.perf_counter()
    bad = inl < 30; Hz[bad] = 1e-6 * np.eye(3)                                                  # nothing to match: prior only
    X = smooth(X, Z, Hz, R0); t3 = time.perf_counter()
    log.append({"iter": it, "ate_cm": ate(X), "map_rms_cm": round(float(np.sqrt(np.median(cost))) * 100, 2), "unmatched": int(bad.sum()),
                "t_fields_s": round(t1 - t0, 2), "t_gpu_match_s": round(t2 - t1, 2), "t_smooth_s": round(t3 - t2, 2)})
    print(json.dumps(log[-1]))
with open(a.out, "w") as f:
    for t, (x, y, h) in zip(st, X):
        f.write(f"{t:.6f} {x:.6f} {y:.6f} 0 0 0 {math.sin(h/2):.9f} {math.cos(h/2):.9f}\n")
