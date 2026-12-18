"""Corner candidates re-scored offline: the matched submap rebuilt from the reference poses, the query scan placed
where the match put it, the translation information ratio computed (a) GICP-regularised (Omega = (C + k^2 I)^-1),
(b) from line normals only. Does (b) separate the corridor slides from the correct matches?"""
import json, sys
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER

f, ref = sys.argv[1], sys.argv[2]; T0, T1 = float(sys.argv[3]), float(sys.argv[4])
z = np.load("/mnt/disk-1/datasets/freiburg/mit-killian/data.npz"); S, ang = z["scans"], z["angles"]
_, R = ER.load_tum(ref)
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
def comp(a, b):
    c, s = np.cos(a[2]), np.sin(a[2]); return np.array([a[0] + c*b[0] - s*b[1], a[1] + s*b[0] + c*b[1], wrap(a[2] + b[2])])
def inv(a):
    c, s = np.cos(a[2]), np.sin(a[2]); return np.array([-c*a[0] - s*a[1], s*a[0] - c*a[1], -a[2]])
def pts(i, P):
    r = S[i]; ok = np.isfinite(r) & (r > 0.15) & (r < 14); a = ang[ok] + P[2]
    return np.c_[P[0] + r[ok] * np.cos(a), P[1] + r[ok] * np.sin(a)]
ev, starts, t0 = [], {}, None
for l in open(f):
    try: e = json.loads(l)
    except ValueError: continue
    if e["e"] == "start": t0 = e["t0"]
    if e["e"] == "loop" and "oi" in e:
        starts[e["sm"]] = e["oi"]
        if T0 < e["t"] - t0 < T1 and e["k"] != "ok": ev.append(e)
for e in ev:
    oi = e["oi"]; nxt = starts.get(e["sm"] + 1, oi + 80)
    O = R[oi]; Mp = np.vstack([pts(k, comp(inv(O), R[k])) for k in range(oi, max(nxt, oi + 5))])
    tree = cKDTree(Mp)
    zm = comp(inv(np.array(e["o"])), np.array(e["q"]))  # the match: query keyframe in the origin's frame
    Q = pts(e["i"], zm)
    d, nb = tree.query(Q, k=10, distance_upper_bound=0.4)
    Gr, Nr = np.zeros((2, 2)), np.zeros((2, 2)); k2 = 0.03 ** 2
    for j in range(len(Q)):
        m = np.isfinite(d[j]);
        if m.sum() < 5: continue
        P = Mp[nb[j][m]]; C = np.cov(P.T); w, v = np.linalg.eigh(C)
        Gr += np.linalg.inv(C + k2 * np.eye(2))
        if w[0] < 0.1 * w[1]: Nr += np.outer(v[:, 0], v[:, 0])
    rg = np.linalg.eigvalsh(Gr); rn = np.linalg.eigvalsh(Nr)
    zr = comp(inv(R[oi]), R[e["i"]]); err = np.hypot(zm[0] - zr[0], zm[1] - zr[1])
    print(f"{e['t']-t0:7.1f} {e['k']:9s} corridor={e['dg']}  true error {err:6.2f} m | ratio GICP {rg[0]/rg[1]:.3f}  normals {rn[0]/max(rn[1],1e-9):.3f}")
