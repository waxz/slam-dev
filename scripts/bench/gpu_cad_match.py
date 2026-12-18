"""Scan matching against a CAD map on the GPU (docs/cad_gpu_matching.md).

The CAD map (line segments) -> an exact distance field on the GPU; matching = bilinear lookups.
  1. tracking: every scan of a run matched at once (batched Gauss-Newton) from perturbed poses;
  2. global localization: brute-force search over (x, y, heading), then Gauss-Newton refinement.
Run with:  python gpu_cad_match.py <sim_dir>   (env.json, gt.tum, scans_odom_imu_bt.bin)
"""
import sys, json, math, time, numpy as np, torch
dev = "cuda"; torch.manual_seed(0); rng = np.random.default_rng(0)
D = sys.argv[1]
env = json.load(open(f"{D}/env.json"))
S = torch.tensor(env["walls"] + env["obstacles"], dtype=torch.float32, device=dev)          # (K,4)
ARC = torch.tensor(env.get("arcs") or np.zeros((0, 5)), dtype=torch.float32, device=dev)  # cx cy r a0 a1 (deg)
with open(f"{D}/scans_odom_imu_bt.bin", "rb") as f:
    n, nb = np.fromfile(f, "<i4", 2); np.fromfile(f, "<f8", 1); np.fromfile(f, "<f8", n)
    ang = np.fromfile(f, "<f8", nb); bt = np.fromfile(f, "<f8", nb); sc = np.fromfile(f, "<f4", n * nb).reshape(n, nb)
    od = np.fromfile(f, "<f8", n * 3).reshape(n, 3)
g = np.loadtxt(f"{D}/gt.tum"); GT = np.c_[g[:, 1], g[:, 2], 2 * np.arctan2(g[:, 6], g[:, 7])]
m = min(len(GT), n); GT, sc, od = GT[:m], sc[:m], od[:m]
# deskew with the odometry: the twist (laser frame) from consecutive odometry poses, applied over each beam's time
dt_s = np.median(np.diff(g[:, 0])); dth = np.diff(np.unwrap(od[:, 2]), append=0) / dt_s
c0, s0 = np.cos(od[:, 2]), np.sin(od[:, 2]); dxy = np.diff(od[:, :2], axis=0, append=od[-1:, :2]) / dt_s
vx, vy = c0 * dxy[:, 0] + s0 * dxy[:, 1], -s0 * dxy[:, 0] + c0 * dxy[:, 1]
DESKEW = "--no-deskew" not in sys.argv
print(f"{D}: {m} scans x {nb} beams, CAD map {len(S)} segments + {len(ARC)} arcs, deskew {DESKEW}")

# ---- distance field from the segments, 2 cm
RES = 0.02; lo = S.view(-1, 2).min(0).values - 2; hi = S.view(-1, 2).max(0).values + 2
H, W = int((hi[1] - lo[1]) / RES), int((hi[0] - lo[0]) / RES)
torch.cuda.synchronize(); t0 = time.perf_counter()
ys = lo[1] + RES * (torch.arange(H, device=dev) + 0.5); xs = lo[0] + RES * (torch.arange(W, device=dev) + 0.5)
DF = torch.full((H, W), 1e9, device=dev)
for k0 in range(0, len(S), 16):
    a, b = S[k0:k0 + 16, :2], S[k0:k0 + 16, 2:]; e = b - a; L2 = (e * e).sum(1).clamp(min=1e-9)
    px = xs[None, None, :, None] - a[:, 0].view(1, 1, 1, -1); py = ys[None, :, None, None] - a[:, 1].view(1, 1, 1, -1)
    t = ((px * e[:, 0] + py * e[:, 1]) / L2).clamp(0, 1)
    d = torch.sqrt((px - t * e[:, 0]) ** 2 + (py - t * e[:, 1]) ** 2).amin(-1)[0]
    DF = torch.minimum(DF, d)
for cx, cy, r, a0, a1 in ARC.tolist():
    X_, Y_ = xs[None, :] - cx, ys[:, None] - cy; ph = torch.rad2deg(torch.atan2(Y_, X_)); inside = torch.remainder(ph - a0, 360) <= (a1 - a0) % 360
    e0 = torch.hypot(X_ - r * math.cos(math.radians(a0)), Y_ - r * math.sin(math.radians(a0)))
    e1 = torch.hypot(X_ - r * math.cos(math.radians(a1)), Y_ - r * math.sin(math.radians(a1)))
    DF = torch.minimum(DF, torch.where(inside, (torch.hypot(X_, Y_) - r).abs(), torch.minimum(e0, e1)))
torch.cuda.synchronize(); print(f"distance field {W} x {H} at {RES*100:.0f} cm: {1000*(time.perf_counter()-t0):.0f} ms")
DFi = DF[None, None]

def lookup(P):  # P (...,2) world -> distance (...) and gradient (...,2), bilinear
    gx = (P[..., 0] - lo[0]) / (W * RES) * 2 - 1; gy = (P[..., 1] - lo[1]) / (H * RES) * 2 - 1
    grid = torch.stack([gx, gy], -1).reshape(1, -1, 1, 2)
    def s(off):
        q = grid.clone(); q[..., 0] += off[0] * 2 / W; q[..., 1] += off[1] * 2 / H
        return torch.nn.functional.grid_sample(DFi, q, align_corners=False, padding_mode="border").reshape(P.shape[:-1])
    d = s((0, 0)); dx = (s((1, 0)) - s((-1, 0))) / (2 * RES); dy = (s((0, 1)) - s((0, -1))) / (2 * RES)
    return d, torch.stack([dx, dy], -1)

A = torch.tensor(ang, dtype=torch.float32, device=dev); R = torch.tensor(sc, dtype=torch.float32, device=dev)
ok = torch.isfinite(R) & (R < 15)
Pl = torch.stack([R * torch.cos(A), R * torch.sin(A)], -1)
if DESKEW:   # each beam carried from its own time back to the scan's stamp (small-motion twist)
    T = torch.tensor(bt, dtype=torch.float32, device=dev)[None]; w_ = torch.tensor(dth, dtype=torch.float32, device=dev)[:, None] * T
    tx = torch.tensor(vx, dtype=torch.float32, device=dev)[:, None] * T; ty = torch.tensor(vy, dtype=torch.float32, device=dev)[:, None] * T
    Pl = torch.stack([tx + torch.cos(w_) * Pl[..., 0] - torch.sin(w_) * Pl[..., 1], ty + torch.sin(w_) * Pl[..., 0] + torch.cos(w_) * Pl[..., 1]], -1)
Pl = torch.where(ok[..., None], Pl, torch.zeros((), device=dev))                  # (m,nb,2) laser frame

def gauss_newton(X, idx, iters=15, huber=0.05):
    for it in range(iters):
        c, s_ = torch.cos(X[:, 2]), torch.sin(X[:, 2]); p = Pl[idx]
        Pw = torch.stack([X[:, None, 0] + c[:, None] * p[..., 0] - s_[:, None] * p[..., 1],
                          X[:, None, 1] + s_[:, None] * p[..., 0] + c[:, None] * p[..., 1]], -1)
        d, gr = lookup(Pw)
        dPdth = torch.stack([-s_[:, None] * p[..., 0] - c[:, None] * p[..., 1], c[:, None] * p[..., 0] - s_[:, None] * p[..., 1]], -1)
        J = torch.stack([gr[..., 0], gr[..., 1], (gr * dPdth).sum(-1)], -1)                  # (B,nb,3)
        w = ok[idx].float() * torch.where(d.abs() < huber, 1.0, huber / d.abs().clamp(min=1e-9))
        Hm = torch.einsum("bni,bnj,bn->bij", J, J, w) + 1e-3 * torch.eye(3, device=dev)
        g = torch.einsum("bni,bn,bn->bi", J, d, w)
        X = X - torch.linalg.solve(Hm, g[..., None])[..., 0]
    return X, (w * d * d).sum(1) / w.sum(1).clamp(min=1)

def err(X, idx):
    G = torch.tensor(GT[idx.cpu().numpy()], dtype=torch.float32, device=dev)
    dp = torch.hypot(X[:, 0] - G[:, 0], X[:, 1] - G[:, 1]); da = torch.remainder(X[:, 2] - G[:, 2] + math.pi, 2 * math.pi) - math.pi
    return dp.cpu().numpy(), np.degrees(np.abs(da.cpu().numpy()))

# ---- 1. tracking: all scans at once from perturbed poses
idx = torch.arange(m, device=dev)
for sig_xy, sig_th in ((0.05, 2.0), (0.2, 5.0), (0.5, 10.0)):
    X0 = torch.tensor(GT, dtype=torch.float32, device=dev) + torch.tensor(
        np.c_[rng.normal(0, sig_xy, (m, 2)), np.radians(rng.normal(0, sig_th, m))], dtype=torch.float32, device=dev)
    torch.cuda.synchronize(); t0 = time.perf_counter(); X, _ = gauss_newton(X0, idx); torch.cuda.synchronize(); dt = time.perf_counter() - t0
    dp, da = err(X, idx)
    print(f"tracking, start noise {100*sig_xy:.0f} cm / {sig_th:.0f} deg: median {10*np.median(dp):.1f} mm {np.median(da):.3f} deg, "
          f"converged (<5 cm, <1 deg) {100*np.mean((dp<0.05)&(da<1)):.1f} %, all {m} scans in {1000*dt:.0f} ms ({1e6*dt/m:.0f} us/scan)")

# ---- 2. global localization: no prior
NQ = 50; q = torch.tensor(rng.choice(m, NQ, replace=False), device=dev)
sub = torch.arange(0, nb, 6, device=dev)                                                      # 91 beams
step, dth = 0.10, math.radians(2)
gx = torch.arange(float(lo[0]) + 2, float(hi[0]) - 2, step, device=dev); gy = torch.arange(float(lo[1]) + 2, float(hi[1]) - 2, step, device=dev)
th = torch.arange(0, 2 * math.pi, dth, device=dev)
free = DF[((gy - lo[1]) / RES).long()][:, ((gx - lo[0]) / RES).long()] > 0.2                  # candidate positions off the walls
cand = torch.stack(torch.meshgrid(gx, gy, indexing="xy"), -1)[free]                          # (C,2)
print(f"global search: {len(cand)} positions x {len(th)} headings = {len(cand)*len(th)/1e6:.1f} M poses, {len(sub)} beams")
succ, times, rep = [], [], []
for qi in q:
    torch.cuda.synchronize(); t0 = time.perf_counter()
    p = Pl[qi, sub]; v = ok[qi, sub].float()
    best_s, best_x = torch.tensor(1e9, device=dev), None
    for t_ in th.split(30):
        c, s_ = torch.cos(t_), torch.sin(t_)
        rot = torch.stack([c[:, None] * p[:, 0] - s_[:, None] * p[:, 1], s_[:, None] * p[:, 0] + c[:, None] * p[:, 1]], -1)   # (T,nbeam,2)
        for c0 in range(0, len(cand), 20000):
            cc = cand[c0:c0 + 20000]
            Pw = cc[:, None, None] + rot[None]                                                 # (C,T,nb,2)
            gxx = (Pw[..., 0] - lo[0]) / (W * RES) * 2 - 1; gyy = (Pw[..., 1] - lo[1]) / (H * RES) * 2 - 1
            d = torch.nn.functional.grid_sample(DFi, torch.stack([gxx, gyy], -1).reshape(1, -1, 1, 2), align_corners=False,
                                                padding_mode="border").reshape(Pw.shape[:-1])
            score = (d.clamp(max=0.3) * v).sum(-1)                                              # truncated distance
            k = torch.argmin(score); sv = score.flatten()[k]
            if sv < best_s:
                best_s = sv; ci, ti = k // len(t_), k % len(t_); best_x = torch.stack([cc[ci, 0], cc[ci, 1], t_[ti]])
    X, cost = gauss_newton(best_x[None], qi[None])
    torch.cuda.synchronize(); times.append(time.perf_counter() - t0)
    dp, da = err(X, qi[None]); succ.append((dp[0] < 0.05) & (da[0] < 1))
    G = torch.tensor(GT[qi.item()][None], dtype=torch.float32, device=dev); _, ctrue = gauss_newton(G, qi[None])
    rep.append((dp[0], da[0], cost.item(), ctrue.item()))
print(f"global localization: success (<5 cm, <1 deg) {100*np.mean(succ):.0f} % of {NQ} scans, median {1000*np.median(times):.0f} ms per scan")

rep = np.array(rep); f = rep[:, 0] >= 0.05
print("failures: position error median %.2f m, heading error median %.0f deg; found cost / true-pose cost median %.2f (<=1: equally good or better)"
      % (np.median(rep[f, 0]) if f.any() else 0, np.median(rep[f, 1]) if f.any() else 0, np.median(rep[f, 2] / rep[f, 3]) if f.any() else 0))
