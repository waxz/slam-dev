import sys, numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
A = "/mnt/disk-1/datasets/freiburg/aces/"
tr, Er = ER.load_tum("/mnt/disk-1/datasets/slam_runs/20261218-014322-aces-loops/out.tum")
to, Eo = ER.load_tum(A + "odom.tum"); tf, Ef = ER.load_tum(sys.argv[1]); t0 = to[0]
print(len(tr), len(to), len(tf))
def th(t, T, E): return np.interp(t, T, np.unwrap(E[:, 2]))
m = (tf - t0 > 836) & (tf - t0 < 850)
ts = tf[m]
ref, od, fe = th(ts, tr, Er), th(ts, to, Eo), th(ts, tf, Ef)
d = lambda a: np.degrees(np.diff(a))
print("  t s    dt    ref dθ  odom dθ   fe dθ | odom-ref  fe-ref (per scan, °)   cum fe-ref")
c = 0
for i in range(1, len(ts)):
    a, b, f = d(ref)[i-1], d(od)[i-1], d(fe)[i-1]; c += f - a
    print(f"{ts[i]-t0:7.2f} {ts[i]-ts[i-1]:5.2f} {a:8.2f} {b:8.2f} {f:8.2f} | {b-a:7.2f} {f-a:7.2f}   {c:7.2f}")
