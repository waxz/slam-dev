import sys, numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
z = np.load("/mnt/disk-1/datasets/freiburg/aces/data.npz"); t = z["t"]; t0 = t[0]
R = np.load("relocal.npy"); g = (R[:, 1] > 40) & (R[:, 2] < 0.04); R = R[g]; idx = R[:, 0].astype(int); tt = t[idx] - t0
Rel = np.loadtxt("/mnt/disk-1/datasets/freiburg/raw/aces.relations", ndmin=2)
w = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
for f in sys.argv[1:]:
    te, P = ER.load_tum(f); e = np.degrees(w(P[idx, 2] - R[:, 5]))
    a = np.median(e[(tt > 838) & (tt < 843)]); b = np.median(e[(tt > 846) & (tt < 852)])
    k = lambda tq: np.clip(np.searchsorted(te, tq), 0, len(te) - 1)
    r = ER.rel(P, k(Rel[:, 0]), k(Rel[:, 1])); dth = np.degrees(np.abs(w(r[:, 2] - Rel[:, 7])))
    sh = np.abs(Rel[:, 1] - Rel[:, 0]) < 3
    print(f"{f:34s} spin 843 s: heading error before {a:6.2f}°, after {b:6.2f}°, change {b-a:6.2f}° | relations (short) |dθ| mean {dth[sh].mean():.3f}°, p99 {np.percentile(dth[sh],99):.2f}°, max {dth[sh].max():.1f}°")
