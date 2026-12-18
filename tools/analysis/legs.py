import sys
import numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
from map_verify import load_tum, pose_at
T = load_tum("mit-csail_repaired_adaptive.tum")
R = np.loadtxt("/mnt/disk-1/datasets/freiburg/raw/mit-csail.relations", ndmin=2)
t0 = R[:, :2].min()
with np.load("/mnt/disk-1/datasets/freiburg/mit-csail/data.npz") as z:
    t = z["t"]
t0 = t[0]
# the robot's path in the long pass: where it is every 3 s
for s in np.arange(140, 222, 3):
    p = pose_at(T, np.array([t0 + s]))[0]
    print(f"  t {s:5.0f} s  x {p[0]:6.1f}  y {p[1]:6.1f}  heading {np.degrees(p[2]) % 360:6.1f}")
# relation errors (the ground truth) for relations with both stamps in 140-222 s, by their time span
te, E = ER.load_tum("mit-csail_repaired_adaptive.tum")
def idx(tq):
    k = np.clip(np.searchsorted(te, tq), 1, len(te) - 1)
    return np.where(np.abs(te[k - 1] - tq) < np.abs(te[k] - tq), k - 1, k)
m = (R[:, 0] - t0 > 140) & (R[:, 1] - t0 > 140) & (R[:, 0] - t0 < 222) & (R[:, 1] - t0 < 222)
S = R[m]
r = ER.rel(E, idx(S[:, 0]), idx(S[:, 1]))
c, s_ = np.cos(S[:, 7]), np.sin(S[:, 7]); dx, dy = r[:, 0] - S[:, 2], r[:, 1] - S[:, 3]
et = np.hypot(c * dx + s_ * dy, -s_ * dx + c * dy); er = np.degrees(np.abs(ER.wrap(r[:, 2] - S[:, 7])))
span = np.abs(S[:, 1] - S[:, 0])
print(f"relations inside 140-222 s: {len(S)}; short (<= 3 s) mean {et[span<=3].mean()*100:.1f} cm {er[span<=3].mean():.2f} deg; "
      f"long (> 10 s) n {np.sum(span>10)} mean {et[span>10].mean()*100 if np.any(span>10) else float('nan'):.1f} cm "
      f"{er[span>10].mean() if np.any(span>10) else float('nan'):.2f} deg")
for k in np.argsort(-et)[:8]:
    print(f"   {S[k,0]-t0:6.1f} -> {S[k,1]-t0:6.1f} s: error {et[k]*100:5.1f} cm {er[k]:5.2f} deg")
