import sys, json, numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
A = "work/adapt/"
tr, Er = ER.load_tum(A + "mit-killian_qc_degen_side.tum")
z = np.load("/mnt/disk-1/datasets/freiburg/mit-killian/data.npz"); t0 = z["t"][0]
ev = [json.loads(l) for l in open("/mnt/disk-1/datasets/slam_runs/20261218-021529-mit-killian-run/events.jsonl") if '"prog"' in l]
L = np.array([[e["t"], e["x"], e["y"], e["th"]] for e in ev])
srcs = {k: v for k, v in (a.split("=") for a in sys.argv[3:])}
a, b = float(sys.argv[1]), float(sys.argv[2])
ts = np.arange(a, b, 5) + t0
ref = np.interp(ts, tr, np.unwrap(Er[:, 2])); rx = np.interp(ts, tr, Er[:, 1 - 1 + 0]) if False else None
X = np.c_[np.interp(ts, tr, Er[:, 0]), np.interp(ts, tr, Er[:, 1])]
dist = np.r_[0, np.cumsum(np.hypot(*np.diff(X, axis=0).T))]
cols = {}
for k, f in srcs.items():
    te, E = ER.load_tum(f); h = np.interp(ts, te, np.unwrap(E[:, 2])); e = np.degrees(h - ref); cols[k] = e - e[0]
h = np.interp(ts, L[:, 0], np.unwrap(L[:, 3])); e = np.degrees(h - ref); cols["live run"] = e - e[0]
print(f"{'t s':>6s} {'path m':>7s} {'ref°':>7s} {'x':>7s} {'y':>7s}" + "".join(f"{k:>18s}" for k in cols))
for i in range(0, len(ts), max(1, len(ts) // 30)):
    print(f"{ts[i]-t0:6.0f} {dist[i]:7.1f} {np.degrees((ref[i]+np.pi)%(2*np.pi)-np.pi):7.1f} {X[i,0]:7.1f} {X[i,1]:7.1f}" + "".join(f"{cols[k][i]:18.2f}" for k in cols))
