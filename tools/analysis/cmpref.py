import sys, numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
z = np.load("/mnt/disk-1/datasets/freiburg/aces/data.npz"); t = z["t"]; t0 = t[0]
R = np.load("relocal.npy"); g = (R[:, 1] > 40) & (R[:, 2] < 0.04); R = R[g]; idx = R[:, 0].astype(int)
B = "/mnt/disk-1/datasets/slam_runs/20261218-014836-aces-run/"
srcs = {"final": B + "out.tum", "online (live)": B + "out.tum.online.tum", "pure front end": "aces_fe.tum",
        "wheel odom": "/mnt/disk-1/datasets/freiburg/aces/odom.tum"}
srcs.update({k: v for k, v in (a.split("=") for a in sys.argv[1:])})
ref = np.unwrap(R[:, 5])
tt = t[idx] - t0
print(f"{'t s':>6s}" + "".join(f"{k:>16s}" for k in srcs) + "   (heading error °, zeroed at the first reference scan)")
E = {}
for k, f in srcs.items():
    te, P = ER.load_tum(f); h = np.interp(t[idx], te, np.unwrap(P[:, 2]))
    e = np.degrees(h - ref); E[k] = e - e[0]
for a in range(690, 990, 10):
    m = (tt >= a) & (tt < a + 10)
    if m.sum() < 3: continue
    print(f"{a:6d}" + "".join(f"{np.median(E[k][m]):16.2f}" for k in srcs) + f"   n={m.sum()}")
