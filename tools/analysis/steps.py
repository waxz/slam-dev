import sys, numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
B = sys.argv[1]
tf, Ef = ER.load_tum(B + "out.tum"); to, Eo = ER.load_tum(B + "out.tum.online.tum")
od_t, Eod = ER.load_tum("/mnt/disk-1/datasets/freiburg/aces/odom.tum"); t0 = tf[0]
uf, uo, ud = (np.unwrap(E[:, 2]) for E in (Ef, Eo, Eod))
df, do, dd = np.degrees(np.diff(uf)), np.degrees(np.diff(uo)), np.degrees(np.diff(ud))
dt = np.diff(tf); rate = np.abs(df) / dt
err = do - df  # the online increment minus the optimised one: front-end error (positive and negative)
# keyframe/optimisation boundaries smear some error; look at scans where |err| > 0.4°
big = np.where(np.abs(err) > 0.4)[0]
print(f"scans {len(err)}; per-scan |online-final| > 0.4°: {len(big)}; their sum {err[big].sum():.1f}°, all-scans sum {err.sum():.1f}°")
print(" time s    dt   turn°/s  final dθ  online dθ  odom dθ   err")
for k in big: print(f"{tf[k+1]-t0:8.2f} {dt[k]:5.2f} {rate[k]:7.1f} {df[k]:9.2f} {do[k]:9.2f} {dd[k]:8.2f} {err[k]:6.2f}")
# error vs turn rate, all scans
bins = [0, 5, 20, 40, 60, 1000]
print("\nturn rate °/s   scans   mean |err|°   sum err°   share of |err| total")
tot = np.abs(err).sum()
for a, b in zip(bins, bins[1:]):
    m = (rate >= a) & (rate < b)
    print(f"{a:4d}-{b:<5d}  {m.sum():7d}   {np.abs(err[m]).mean():9.3f}   {err[m].sum():8.2f}   {np.abs(err[m]).sum()/tot*100:6.1f}%")
