import sys, numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
B = "/mnt/disk-1/datasets/slam_runs/20261218-014836-aces-run/"
tf, Ef = ER.load_tum(B + "out.tum"); to, Eo = ER.load_tum(B + "out.tum.online.tum")
tp, Ep = ER.load_tum(sys.argv[1]); t0 = tf[0]
odt, Eod = ER.load_tum("/mnt/disk-1/datasets/freiburg/aces/odom.tum")
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
d = np.degrees(wrap(Eo[:, 2] - Ef[:, 2]))
dp = np.degrees(np.unwrap(Ep[:, 2]) - np.unwrap(Ef[:, 2]))
lat = np.hypot(Eo[:, 0] - Ef[:, 0], Eo[:, 1] - Ef[:, 1])
# heading jumps of the online estimate relative to final, scan to scan
jd = np.diff(d); big = np.where(np.abs(jd) > 1.0)[0]
print("online-final heading: scans where it changes by > 1° in one scan (time s, change °, online-final after, pos err m):")
for k in big: print(f"  {to[k+1]-t0:8.2f}  {jd[k]:6.2f}  {d[k+1]:7.2f}  {lat[k+1]:6.2f}")
print("\nonline-final heading and position error every 20 s:")
for t in range(0, 1370, 20):
    k = np.searchsorted(to - t0, t); k = min(k, len(to) - 1)
    print(f"  {t:5d} s  heading {d[k]:7.2f}°  pos {lat[k]:6.2f} m   pure fe - final heading {dp[k]-dp[0]:8.2f}°")
