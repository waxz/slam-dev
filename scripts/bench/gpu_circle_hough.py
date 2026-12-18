"""GPU circle Hough with normals (prototype; docs/cad_fusion.md): each ridge point votes for centres p + s r n at every radius; candidates refitted and checked (normal towards the centre, a contiguous run of arc)."""
import sys, json, math, time, numpy as np, torch
sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts")
import walls as W
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
run = sys.argv[1]; m = json.load(open(f"{run}/meta.json"))
t, ang, sc, bt = W.read_bin(m["argv"][1]); tt, P0 = W.read_tum(f"{run}/out.tum")
pts = W.map_points(t, ang, sc, tt, P0, beam_time=bt)
R, N, _ = W.ridge_points(pts); print("ridge points", len(R))
dev = "cuda"; t0 = time.perf_counter()
Pt = torch.tensor(R, dtype=torch.float32, device=dev); Nt = torch.tensor(N, dtype=torch.float32, device=dev)
RES = 0.05; radii = torch.arange(1.0, 15.0, 0.05, device=dev)
lo = Pt.min(0).values - 16; hi = Pt.max(0).values + 16; Wd, Hd = ((hi - lo) / RES).long().tolist()
best = []
for k, r in enumerate(radii):
    acc = torch.zeros(Hd * Wd, dtype=torch.float32, device=dev)
    for s in (1.0, -1.0):
        C = Pt + s * r * Nt; ij = ((C - lo) / RES).long()
        ok = (ij[:, 0] >= 0) & (ij[:, 0] < Wd) & (ij[:, 1] >= 0) & (ij[:, 1] < Hd)
        acc.index_add_(0, ij[ok, 1] * Wd + ij[ok, 0], torch.ones(int(ok.sum()), device=dev))
    acc = acc.view(1, 1, Hd, Wd)
    acc = torch.nn.functional.avg_pool2d(acc, 7, 1, 3) * 49                                       # 35 cm tolerance
    v, idx = acc.view(-1).topk(12)
    for vv, ii in zip(v.tolist(), idx.tolist()):
        best.append((vv, float(lo[0]) + (ii % Wd + 0.5) * RES, float(lo[1]) + (ii // Wd + 0.5) * RES, float(r)))
torch.cuda.synchronize(); print(f"vote {len(radii)} radii on a {Wd}x{Hd} grid: {time.perf_counter() - t0:.2f} s")
# candidates: support (points within 4 cm of the circle) and angular span, then non-maximum suppression
best.sort(reverse=True); found = []
print("N norms", np.round(np.percentile(np.linalg.norm(N, axis=1), [5, 50, 95]), 3))
for v, cx, cy, r in best[:8]:
    d = np.abs(np.hypot(R[:, 0] - cx, R[:, 1] - cy) - r); print("top vote %.0f c=(%.2f,%.2f) r=%.2f within4cm %d" % (v, cx, cy, r, (d < 0.04).sum()))
for v, cx, cy, r in best:
    if v < 30: break
    d = np.abs(np.hypot(R[:, 0] - cx, R[:, 1] - cy) - r); sel = d < 0.15
    if sel.sum() < 30: continue
    for _ in range(3):  # refit to the support, tighten
        (cx, cy), r = W.fit_circle(R[sel]); d = np.abs(np.hypot(R[:, 0] - cx, R[:, 1] - cy) - r)
        sel = d < 0.04
        if sel.sum() < 30: break
    if sel.sum() < 30: continue
    rad = (R - [cx, cy]) / np.maximum(np.hypot(R[:, 0] - cx, R[:, 1] - cy), 1e-9)[:, None]
    sel &= np.abs(np.sum(rad * N, 1)) > 0.95                 # the normal points at the centre (clutter crossing: no)
    if sel.sum() < 30: continue
    a = np.sort(np.arctan2(R[sel, 1] - cy, R[sel, 0] - cx))
    step = 0.15 / r                                           # gaps up to 15 cm of arc
    br = np.flatnonzero(np.diff(a) > step); starts = np.r_[0, br + 1]; ends = np.r_[br, len(a) - 1]
    runs = [(a[e] - a[s_], s_, e) for s_, e in zip(starts, ends)]
    if len(runs) > 1 and (a[0] + 2 * np.pi - a[-1]) <= step:
        runs.append((a[ends[0]] + 2 * np.pi - a[starts[-1]], starts[-1], ends[0]))
    Lr, s0, e0 = max(runs); span = math.degrees(Lr)
    if span < 30 or r * Lr < 1.5: continue
    # straight-line check: points on a circle of large radius over a short span are a line
    X = R[sel]; c0 = X.mean(0); _, sv, _ = np.linalg.svd(X - c0); line_rms = sv[1] / math.sqrt(len(X))
    if line_rms < 0.02: continue
    if r < 0.8 or r > 15 or any(math.hypot(cx - f[1], cy - f[2]) < 0.5 and abs(r - f[3]) < 0.5 for f in found): continue
    found.append((int(sel.sum()), cx, cy, r, span, line_rms))
for f in found[:10]: print("circle support %d  c=(%.2f, %.2f) r=%.2f  span %.0f deg  (as a line: rms %.1f cm)" % (f[0], f[1], f[2], f[3], f[4], 100 * f[5]))
fig, ax = plt.subplots(figsize=(10, 10)); ax.scatter(pts[::3, 0], pts[::3, 1], s=0.2, c="#9ca3af")
for f in found[:10]:
    ax.add_patch(plt.Circle((f[1], f[2]), f[3], fill=False, color="#dc2626", lw=1.5))
ax.set_xlim(-12, 46); ax.set_ylim(-30, 46); ax.set_aspect("equal"); plt.savefig("hough.png", dpi=60, bbox_inches="tight")
