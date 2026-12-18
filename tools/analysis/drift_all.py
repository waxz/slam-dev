import sys, json, numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
A = "work/adapt/"
tr, Er = ER.load_tum(A + "mit-killian_qc_degen_side.tum"); t0 = tr[0]
ev = [json.loads(l) for l in open("/mnt/disk-1/datasets/slam_runs/20261218-021529-mit-killian-run/events.jsonl") if '"prog"' in l]
L = np.array([[e["t"], e["x"], e["y"], e["th"]] for e in ev])
src = {"pure fe": ER.load_tum("kf_mit-killian_voxel.tum"), "kf tracker": ER.load_tum("kf_mit-killian_kfmap.tum.online.tum"),
       "kf tracker+fix": ER.load_tum("kf_mit-killian_kfmap_fix.tum.online.tum"), "live run": (L[:, 0], L[:, 1:])}
ts = np.arange(0, min(L[-1, 0] - t0, tr[-1] - t0), 10.0) + t0
ref = np.interp(ts, tr, np.unwrap(Er[:, 2])); X = np.c_[np.interp(ts, tr, Er[:, 0]), np.interp(ts, tr, Er[:, 1])]
E = {k: np.degrees(np.interp(ts, T, np.unwrap(P[:, 2])) - ref) for k, (T, P) in src.items()}
for k in E: E[k] -= E[k][0]
print(f"{'t s':>6s} {'x':>7s} {'y':>7s}" + "".join(f"{k:>16s}" for k in E) + "   (heading error vs reference, deg)")
for i in range(0, len(ts), 3):
    row = [E[k][i] for k in E]
    j = max(i - 3, 0); ch = [abs(E[k][i] - E[k][j]) for k in E]
    if i % 30 == 0 or max(ch[:3]) > 1.5:
        print(f"{ts[i]-t0:6.0f} {X[i,0]:7.1f} {X[i,1]:7.1f}" + "".join(f"{v:16.2f}" for v in row) + ("   <-- front-end step" if max(ch[:3]) > 1.5 else ""))
