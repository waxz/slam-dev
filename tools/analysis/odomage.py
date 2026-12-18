"""Per FLASER: the age of its embedded odometry (which ODOM message it is) and the odometry re-interpolated at the
laser stamp from the ODOM stream. Heading increments vs the reference (final SLAM run) in fast turns."""
import sys, numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
ds = sys.argv[1]; ref = sys.argv[2] if len(sys.argv) > 2 else None
od, fl = [], []
for line in open(f"/mnt/disk-1/datasets/freiburg/raw/{ds}.clf"):
    f = line.split()
    if not f: continue
    if f[0] == "ODOM": od.append([float(f[7]), float(f[1]), float(f[2]), float(f[3])])
    elif f[0] == "FLASER":
        n = int(f[1]); x = f[2 + n:]
        fl.append([float(x[6]), float(x[3]), float(x[4]), float(x[5]), float(x[0]), float(x[1]), float(x[2])])
od, fl = np.array(od), np.array(fl)
# which ODOM is embedded: the last one at or before the laser stamp with the same pose
k = np.searchsorted(od[:, 0], fl[:, 0], side="right") - 1
same = np.all(np.abs(od[np.maximum(k, 0), 1:4] - fl[:, 1:4]) < 1e-6, axis=1)
age = fl[:, 0] - od[np.maximum(k, 0), 0]
print(f"{ds}: scans {len(fl)}, odom msgs {len(od)}; embedded odom == last ODOM before the scan: {same.mean()*100:.1f}%")
print(f"  odom age at the laser stamp: median {np.median(age)*1000:.0f} ms, p10 {np.percentile(age,10)*1000:.0f}, p90 {np.percentile(age,90)*1000:.0f}, max {age.max()*1000:.0f} ms")
dt_od = np.diff(od[:, 0]); print(f"  ODOM period median {np.median(dt_od)*1000:.0f} ms (p10 {np.percentile(dt_od,10)*1000:.0f}, p90 {np.percentile(dt_od,90)*1000:.0f})")
# odometry interpolated at the laser stamp (odometric frame: the ODOM x y th)
th = np.unwrap(od[:, 3])
thi = np.interp(fl[:, 0], od[:, 0], th)
the = np.unwrap(fl[:, 3])
if ref:
    tr, Er = ER.load_tum(ref); thr = np.unwrap(Er[:, 2])
    dr, de, di = np.diff(thr), np.diff(the), np.diff(thi)
    rate = np.abs(dr) / np.diff(fl[:, 0])
    for lo, hi in ((0, 0.1), (0.1, 0.5), (0.5, 9)):
        m = (rate >= lo) & (rate < hi)
        print(f"  turn {np.degrees(lo):3.0f}-{np.degrees(hi):4.0f}°/s ({m.sum():5d} scans): per-scan heading error vs reference: embedded "
              f"rms {np.degrees(np.sqrt(np.mean((de-dr)[m]**2))):.2f}° max {np.degrees(np.abs(de-dr)[m].max()):.1f}° | interpolated "
              f"rms {np.degrees(np.sqrt(np.mean((di-dr)[m]**2))):.2f}° max {np.degrees(np.abs(di-dr)[m].max()):.1f}°")
    # best constant time offset for the interpolated odometry
    best = min(((np.sqrt(np.mean((np.diff(np.interp(fl[:, 0] + s, od[:, 0], th)) - dr)[rate > 0.1] ** 2)), s) for s in np.arange(-0.15, 0.151, 0.01)))
    print(f"  best extra time offset for the interpolated odometry: {best[1]*1000:+.0f} ms (rms {np.degrees(best[0]):.2f}° in turns)")
np.save(f"{ds}_odom.npy", np.c_[fl[:, 0], age, thi, the])
