import sys, math, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
z = np.load("/mnt/disk-1/datasets/freiburg/aces/data.npz"); t, S, ang = z["t"], z["scans"], z["angles"]
_, E = ER.load_tum("/mnt/disk-1/datasets/slam_runs/20261218-022617-aces-fefix_gt03/out.tum")
cx, cy = 0.0, -18.5; H = 9.0; res = 0.05; G = int(2 * H / res)
cell = lambda x, y: (np.floor((x - cx + H) / res).astype(int), np.floor((y - cy + H) / res).astype(int))
hits = np.zeros((G, G), np.int32); miss = np.zeros((G, G), np.int32)
P_all = []  # map points near the hub: x, y, scan, discontinuity flag, grazing flag
near = np.where(np.hypot(E[:, 0] - cx, E[:, 1] - cy) < 15)[0]
for i in near:
    r = S[i].astype(float); ok = np.isfinite(r) & (r > 0.15) & (r < 14)
    th = E[i, 2] + ang
    X, Y = E[i, 0] + r * np.cos(th), E[i, 1] + r * np.sin(th)
    # shadow / veil (laser_filters ScanShadowsFilter): at a jump between neighbouring beams, the angle between the beam
    # and the line to its neighbour's point; under 10 deg the far point is a mixed pixel / veil candidate
    dA = ang[1] - ang[0]
    r1, r2 = r[:-1], r[1:]
    a12 = np.degrees(np.abs(np.arctan2(r2 * np.sin(dA), r1 - r2 * np.cos(dA))))
    sh = (a12 < 10) | (a12 > 170)
    disc = np.zeros(len(r), bool)
    far = np.where(r1 > r2, 0, 1)
    idx = np.where(sh)[0]
    disc[idx + far[idx]] = True
    disc &= np.isfinite(r)
    # grazing: the local surface from the neighbours' points vs the beam (incidence under 10 deg)
    px, py = r * np.cos(ang), r * np.sin(ang)
    sx, sy = np.gradient(px), np.gradient(py)
    inc = np.degrees(np.arcsin(np.clip(np.abs(np.cos(ang) * sy - np.sin(ang) * sx) / np.maximum(np.hypot(sx, sy), 1e-9), 0, 1)))
    graze = (inc < 10) & ~disc
    inwin = ok & (np.abs(X - cx) < H) & (np.abs(Y - cy) < H)
    for j in np.where(inwin)[0]:
        P_all.append((X[j], Y[j], i, disc[j], graze[j]))
    # free space: samples along each beam up to 15 cm before its return (a scan counts once per cell)
    sel = np.where(ok)[0]
    if not len(sel): continue
    steps = np.arange(0.1, 14, res / 2)
    R = r[sel][:, None]; m = steps[None, :] < R - 0.15
    xs = E[i, 0] + steps[None, :] * np.cos(th[sel])[:, None]; ys = E[i, 1] + steps[None, :] * np.sin(th[sel])[:, None]
    gx, gy = cell(xs[m], ys[m]); w = (gx >= 0) & (gx < G) & (gy >= 0) & (gy < G)
    u = np.unique(gx[w] * G + gy[w]); miss.flat[u] += 1
    hx, hy = cell(X[inwin], Y[inwin]); u = np.unique(hx * G + hy); hits.flat[u] += 1
P = np.array(P_all); gx, gy = cell(P[:, 0], P[:, 1])
mi, hi = miss[gx, gy], hits[gx, gy]
ghost = (mi >= 3) & (mi > 4 * hi)
disc, graze = P[:, 3] > 0, P[:, 4] > 0
print(f"scans near the hub {len(near)}, map points {len(P)}")
print(f"ghosts (seen through by >= 3 scans, misses > 4x hits): {ghost.sum()} ({100*ghost.mean():.1f} %)")
gs = P[ghost, 2].astype(int); tt = t[gs] - t[0]
print(f"  of them from scans at a range discontinuity: {100*disc[ghost].mean():.0f} %, at a grazing angle: {100*graze[ghost].mean():.0f} % (all points: {100*disc.mean():.0f} %, {100*graze.mean():.0f} %)")
hist, edges = np.histogram(tt, bins=np.arange(0, 1400, 50))
print("  ghosts by log time (50 s bins, top 6):", sorted(zip(hist, edges[:-1].astype(int)), reverse=True)[:6])
print("  scans contributing ghosts:", len(np.unique(gs)), "of", len(near), "| ghosts per contributing scan: median", int(np.median(np.bincount(gs)[np.unique(gs)])))
np.save("pts.npy", np.c_[P, ghost])
fig, ax = plt.subplots(1, 2, figsize=(17, 8.5))
for a_, (title, col) in zip(ax, (("free-space test: ghosts (red), log time of each ghost (colour)", None), ("shadow / mixed pixels at range jumps (orange), grazing returns (purple)", 1))):
    a_.scatter(P[:, 0], P[:, 1], s=0.3, c="#bbbbbb", lw=0)
    if col is None:
        sc = a_.scatter(P[ghost, 0], P[ghost, 1], s=2.5, c=t[P[ghost, 2].astype(int)] - t[0], cmap="turbo", lw=0); plt.colorbar(sc, ax=a_, label="log s")
    else:
        a_.scatter(P[graze & ~disc, 0], P[graze & ~disc, 1], s=1.2, c="#7c3aed", lw=0)
        a_.scatter(P[disc, 0], P[disc, 1], s=1.2, c="#f47230", lw=0)
    a_.plot(E[near, 0], E[near, 1], c="#257de0", lw=0.4)
    a_.set_xlim(cx - 8, cx + 8); a_.set_ylim(cy - 8, cy + 8); a_.set_aspect("equal"); a_.set_title(title, fontsize=10)
fig.tight_layout(); fig.savefig("hub.png", dpi=90)

# the round wall: fit a circle to the points 3.5-5.5 m from the hub centre that are not ghosts, per pass (time clusters)
d = np.hypot(P[:, 0] - cx, P[:, 1] - cy); m = (d > 3.0) & (d < 5.5) & ~ghost
tt = t[P[:, 2].astype(int)] - t[0]
def fit(x, y):
    A = np.c_[2 * x, 2 * y, np.ones(len(x))]; b = x ** 2 + y ** 2
    sol, *_ = np.linalg.lstsq(A, b, rcond=None); xc, yc = sol[0], sol[1]; R = np.sqrt(sol[2] + xc ** 2 + yc ** 2)
    return xc, yc, R, np.abs(np.hypot(x - xc, y - yc) - R)
xc, yc, R, res = fit(P[m, 0], P[m, 1]); keep = res < 0.3
xc, yc, R, res = fit(P[m, 0][keep], P[m, 1][keep])
print(f"round wall: centre ({xc:.2f}, {yc:.2f}), radius {R:.2f} m, residual median {100*np.median(res):.1f} cm")
passes = np.split(np.sort(np.unique(np.round(tt[m][keep] / 20) * 20)), np.where(np.diff(np.sort(np.unique(np.round(tt[m][keep] / 20) * 20))) > 60)[0] + 1)
for ps in passes:
    sel = (tt[m][keep] >= ps[0] - 10) & (tt[m][keep] <= ps[-1] + 10)
    if sel.sum() < 200: continue
    a, b_, Rr, rr = fit(P[m, 0][keep][sel], P[m, 1][keep][sel])
    print(f"  pass {ps[0]:5.0f}-{ps[-1]:5.0f} s: {sel.sum():6d} points, centre offset {100*np.hypot(a - xc, b_ - yc):5.1f} cm, radius {Rr:.2f} m, residual median {100*np.median(rr):.1f} cm")
