"""Where does the north-wing misalignment come from? Per scan: agreement with the map built from scans > 5 s away
(isolated bad scans = poses wrong inside a submap). Per pass through the region: the rigid offset that aligns its map
to the other passes' (an offset = the passes were merged with the wrong relative pose)."""
import sys
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
from map_verify import load_tum, pose_at

D = "/mnt/disk-1/datasets/freiburg/" + (sys.argv[3] if len(sys.argv) > 3 else "mit-csail")
T = load_tum(sys.argv[1])
BOX = [float(v) for v in sys.argv[2].split(",")] if len(sys.argv) > 2 else [3, 18, 28, 43]  # x0 y0 x1 y1
with np.load(f"{D}/data.npz") as z:
    t, S, ang, bt = z["t"], z["scans"], z["angles"], z["beam_time"]
t0 = t[0]
def scan_pts(i):
    r = S[i].astype(float); ok = np.isfinite(r) & (r > 0.2) & (r < 20)
    tq = t[i] + bt[ok]
    P = pose_at(T, tq)
    a = P[:, 2] + ang[ok]
    return np.c_[P[:, 0] + r[ok] * np.cos(a), P[:, 1] + r[ok] * np.sin(a)]
inb = lambda p: (p[:, 0] > BOX[0]) & (p[:, 0] < BOX[2]) & (p[:, 1] > BOX[1]) & (p[:, 1] < BOX[3])
idx = [i for i in range(len(t)) if T[0, 0] <= t[i] <= T[-1, 0]]
pts = {i: scan_pts(i) for i in idx}
pos = pose_at(T, t[idx])
inside = [i for k, i in enumerate(idx) if inb(pos[k:k + 1])[0] or inb(pts[i]).mean() > 0.5]
print(f"scans with the robot in or looking into the box {BOX}: {len(inside)}")
# passes: runs of consecutive inside scans (gaps > 3 s split)
passes, cur = [], [inside[0]]
for a, b in zip(inside[:-1], inside[1:]):
    if t[b] - t[a] > 3.0: passes.append(cur); cur = []
    cur.append(b)
passes.append(cur)
print("passes (time from start):", [(round(t[p[0]] - t0, 1), round(t[p[-1]] - t0, 1), len(p)) for p in passes])
# per scan agreement with the map of scans > 5 s away
allP = np.vstack([pts[i] for i in idx]); allT = np.concatenate([np.full(len(pts[i]), t[i]) for i in idx])
m = inb(allP); allP, allT = allP[m], allT[m]
bad = []
for i in inside:
    q = pts[i][inb(pts[i])]
    if len(q) < 20: continue
    far = np.abs(allT - t[i]) > 5.0
    if far.sum() < 100: continue
    tree = cKDTree(allP[far])
    d, _ = tree.query(q, k=1)
    bad.append((t[i] - t0, np.mean(d < 0.08), len(q)))
bad = np.array(bad)
print(f"per scan: agreement with the rest of the map (share of points within 8 cm): median {np.median(bad[:,1]):.2f}; "
      f"scans below 0.4: {np.sum(bad[:,1] < 0.4)} of {len(bad)}")
low = bad[bad[:, 1] < 0.4]
if len(low):
    # group the poor scans in time
    groups, g = [], [low[0]]
    for a, b in zip(low[:-1], low[1:]):
        if b[0] - a[0] > 1.5: groups.append(g); g = []
        g.append(b)
    groups.append(g)
    print("  poor scans grouped in time (start-end s, scans, mean agreement):",
          [(round(g[0][0], 1), round(g[-1][0], 1), len(g), round(float(np.mean([x[1] for x in g])), 2)) for g in groups])
# per pass: rigid offset of its map to the others' (point-to-point ICP, 2-D)
def icp(A, B, iters=40):
    tree = cKDTree(B); R = np.eye(2); tr = np.zeros(2)
    for _ in range(iters):
        Ai = A @ R.T + tr
        d, j = tree.query(Ai, k=1)
        ok = d < max(0.5, np.percentile(d, 70))
        a, b = Ai[ok], B[j[ok]]
        ma, mb = a.mean(0), b.mean(0)
        U, _, Vt = np.linalg.svd((a - ma).T @ (b - mb))
        Ri = Vt.T @ np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
        R, tr = Ri @ R, Ri @ (tr - ma) + mb
    d, _ = tree.query(A @ R.T + tr, k=1)
    return np.degrees(np.arctan2(R[1, 0], R[0, 0])), tr, np.mean(d < 0.08)
for k, p in enumerate(passes):
    A = np.vstack([pts[i][inb(pts[i])] for i in p])
    others = [i for q in passes if q is not p for i in q]
    if len(A) < 200 or not others: continue
    B = np.vstack([pts[i][inb(pts[i])] for i in others])
    tree = cKDTree(B); d0, _ = tree.query(A, k=1)
    ang_, tr, fit = icp(A, B)
    # the translation at the pass's centre (not at the origin)
    c = A.mean(0); R = np.array([[np.cos(np.radians(ang_)), -np.sin(np.radians(ang_))], [np.sin(np.radians(ang_)), np.cos(np.radians(ang_))]])
    shift = (R @ c + tr) - c
    print(f"pass {k} ({t[p[0]]-t0:.0f}-{t[p[-1]]-t0:.0f} s, {len(p)} scans): fit to the other passes {np.mean(d0 < 0.08):.2f} as merged -> "
          f"{fit:.2f} after aligning; the alignment needs {np.hypot(*shift)*100:.0f} cm and {ang_:+.2f} deg")
