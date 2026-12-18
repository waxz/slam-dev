"""Dense heading reference for 690-990 s: each scan registered (point-to-line ICP) to a map made of the scans outside
that window at their final poses."""
import sys, numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
B = "/mnt/disk-1/datasets/slam_runs/20261218-014836-aces-run/"
z = np.load("/mnt/disk-1/datasets/freiburg/aces/data.npz"); t, S, ang = z["t"], z["scans"], z["angles"]
tf, Ef = ER.load_tum(B + "out.tum"); t0 = t[0]
assert len(tf) == len(t)
W0, W1 = 690, 990
def pts(i, P):
    r = S[i]; ok = np.isfinite(r) & (r > 0.15) & (r < 14)
    a = ang[ok] + P[2]; return np.c_[P[0] + r[ok] * np.cos(a), P[1] + r[ok] * np.sin(a)]
out = (t - t0 < W0 - 5) | (t - t0 > W1 + 5)
M = np.vstack([pts(i, Ef[i]) for i in np.where(out)[0][::2]])
M = np.unique(np.round(M / 0.03), axis=0) * 0.03
tree = cKDTree(M)
# normals of the map
_, nb = tree.query(M, k=8)
Q = M[nb] - M[nb].mean(1, keepdims=True); C = np.einsum("nki,nkj->nij", Q, Q)
w, v = np.linalg.eigh(C); Nrm = v[:, :, 0]; lin = w[:, 0] < 0.3 * w[:, 1]
res = []
for i in np.where(~out & (t - t0 >= W0) & (t - t0 <= W1))[0]:
    P = Ef[i].copy(); r = S[i]; ok = np.isfinite(r) & (r > 0.15) & (r < 14); L = np.c_[r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])]
    for it in range(25):
        c, s = np.cos(P[2]), np.sin(P[2]); X = L @ np.array([[c, s], [-s, c]]) + P[:2]
        d, k = tree.query(X, distance_upper_bound=0.3 if it < 5 else 0.12)
        m = np.isfinite(d) & lin[np.minimum(k, len(M) - 1)]
        if m.sum() < 30: break
        n = Nrm[k[m]]; e = np.einsum("ij,ij->i", X[m] - M[k[m]], n)
        dX = np.c_[-(X[m, 1] - P[1]), X[m, 0] - P[0]]
        J = np.c_[n, np.einsum("ij,ij->i", dX, n)]
        dp = np.linalg.lstsq(J, -e, rcond=None)[0]; P += dp
        if np.abs(dp).max() < 1e-5: break
    res.append((i, m.sum(), np.sqrt(np.mean(e ** 2)) if m.sum() >= 30 else np.nan, P[0], P[1], P[2]))
np.save(sys.argv[1], np.array(res)); print("scans", len(res), "map pts", len(M))
R = np.array(res); good = (R[:, 1] > 40) & (R[:, 2] < 0.04)
print("well localised:", good.sum(), "of", len(R))
