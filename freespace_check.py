"""Do free-space (ray) constraints separate false loop closures from true ones?

For each loop closure of the default Cartographer run on the full warehouse, place the node's scan at
the pose the constraint implies (in the true map) and score (a) endpoint fit (hits) and
(b) free-space violations: rays whose free segment passes through an obstacle.
"""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent / "cartographer"))
sys.path.insert(0, str(Path(__file__).parent))
import beam_event_feasibility as bf
import constraint_audit as ca

S = "/tmp/claude-0/s/840028564401/scratchpad/dx/"
A, nodes, subs, gtn, first = ca.audit(
    S + "gm_default/bag.pbstream", S + "gm_default/est.tum", S + "w_full/gt.tum"
)
cons, _, _ = ca.parse(S + "gm_default/bag.pbstream")
d = dict(np.load(S + "w_full/data.npz"))
F = bf.Field(d["segs"])
ang = d["angles"]
est = ca.load_tum(S + "gm_default/est.tum")
off = est[0, 0] - d["t"][0]
idx = np.clip(np.searchsorted(d["t"], est[:, 0] - off), 0, len(d["t"]) - 1)
M = ca.comp(nodes[0], ca.inv(d["gt"][0]))  # aligned = M o sim
Minv = ca.inv(M)
inter = A[A[:, 2] == 1]
bad = (inter[:, 3] > 0.3) | (inter[:, 4] > np.radians(5))
rng = np.random.default_rng(0)
cmap = {(c[0], c[1]): c[3] for c in cons}


def score(row):
    s, n = int(row[0]), int(row[1])
    z = cmap[(s, n)]
    origin = np.r_[gtn[int(row[8])][:2], 0.0]
    hyp_aligned = ca.comp(origin, z)
    hyp = ca.comp(Minv, hyp_aligned)  # pose in sim frame implied by the constraint
    r = d["scans"][idx[n]].astype(float)
    ok = np.isfinite(r) & (r > 0.3) & (r < 15)
    th = hyp[2] + ang[ok]
    rr = r[ok]
    pts = np.c_[hyp[0] + rr * np.cos(th), hyp[1] + rr * np.sin(th)]
    hits = np.mean(F.q(pts, grad=False) < 0.08)
    viol = 0
    for k in range(0, len(rr), 4):
        ss = np.arange(0.3, rr[k] - 0.25, 0.1)
        if len(ss) == 0:
            continue
        p = np.c_[hyp[0] + ss * np.cos(th[k]), hyp[1] + ss * np.sin(th[k])]
        if (F.q(p, grad=False) < 0.03).any():
            viol += 1
    return hits, viol / len(range(0, len(rr), 4))


res = {}
for name, sel in (("true loop closures", ~bad), ("false loop closures", bad)):
    ii = rng.choice(np.flatnonzero(sel), 300, replace=False)
    sc = np.array([score(inter[i]) for i in ii])
    res[name] = sc
    print(
        f"{name:20s} endpoint fit (share <8 cm from a wall): median {np.median(sc[:, 0]):.2f} "
        f"p10 {np.percentile(sc[:, 0], 10):.2f} | rays through obstacles: median {np.median(sc[:, 1]):.3f} "
        f"p90 {np.percentile(sc[:, 1], 90):.3f}",
        flush=True,
    )
t, f = res["true loop closures"], res["false loop closures"]
ft, vt = np.percentile(t[:, 0], 5), np.percentile(t[:, 1], 95)
print(
    f"free-space + fit test calibrated to keep 90% of true: rejects {np.mean((f[:, 0] < ft) | (f[:, 1] > vt)) * 100:.0f}% of false"
)
