import sys
import numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
from map_verify import load_tum, pose_at
tag = sys.argv[1]
X0, X1 = -160, -125
with np.load("/mnt/disk-1/datasets/freiburg/mit-killian/data.npz") as z:
    t, S, ang, bt = z["t"], z["scans"], z["angles"], z["beam_time"]
t0 = t[0]
T = load_tum(f"mit-killian_{tag}.tum")
passes = {"pass 0 (2253-2322 s)": (2253, 2322), "pass 1 (5329-5374 s)": (5329, 5374), "pass 2 (5448-5736 s)": (5448, 5736),
          "pass 3 (6704-7198 s)": (6704, 7198)}
for name, (a, b) in passes.items():
    ys, sides = [], []
    for i in np.flatnonzero((t - t0 >= a) & (t - t0 <= b)):
        if t[i] < T[0, 0] or t[i] > T[-1, 0]:
            continue
        r = S[i].astype(float); ok = np.isfinite(r) & (r > 0.2) & (r < 8)
        P = pose_at(T, t[i] + bt[ok]); al = P[:, 2] + ang[ok]
        x, y = P[:, 0] + r[ok] * np.cos(al), P[:, 1] + r[ok] * np.sin(al)
        m = (x > X0) & (x < X1) & (P[:, 0] > X0 - 5) & (P[:, 0] < X1 + 5) & (y > 8) & (y < 32)
        ys.append(y[m]); sides.append(np.sign(P[m, 1] - y[m]))  # +1: seen from above (free side up), -1: from below
    ys = np.concatenate(ys) if ys else np.zeros(0); sides = np.concatenate(sides) if sides else np.zeros(0)
    if len(ys) < 200:
        print(f"{name}: too few points ({len(ys)})"); continue
    h, e = np.histogram(ys, bins=np.arange(8, 32.01, 0.1))
    peaks = []
    for k in np.argsort(-h):
        if h[k] < 0.15 * h.max(): break
        c = 0.5 * (e[k] + e[k + 1])
        if all(abs(c - p) > 0.6 for p, _ in peaks):
            near = np.abs(ys - c) < 0.15
            peaks.append((c, np.mean(sides[near])))
        if len(peaks) >= 4: break
    peaks.sort()
    desc = ", ".join(f"y {c:5.2f} ({'free side up' if s > 0.5 else 'free side down' if s < -0.5 else 'mixed'})" for c, s in peaks)
    print(f"{name}: {len(ys)} points; walls at {desc}")
