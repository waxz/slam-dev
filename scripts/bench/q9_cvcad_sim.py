"""Q9 on the sims: CV-initial + point-refined CAD vs the gradient-field extraction, against the true plan."""
import sys, json, math, time, numpy as np
sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts"); sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts")
import walls as W, cvcad
D, traj = sys.argv[1], sys.argv[2]; env = json.load(open(f"{D}/env.json"))
gw = np.array(env["walls"], float).reshape(-1, 4); go = np.array(env.get("obstacles", []), float).reshape(-1, 4)
ga = np.array(env.get("arcs", []), float).reshape(-1, 5) if env.get("arcs") else None
st, ang, sc, bt = W.read_bin(f"{D}/scans_odom_imu_bt.bin"); gt_t, G = W.read_tum(f"{D}/gt.tum"); seen = W.map_points(st, ang, sc, gt_t, G, every=4, beam_time=bt)
tt, P = W.read_tum(traj)
k = np.clip(np.searchsorted(gt_t, tt), 0, len(gt_t) - 1); ok = np.abs(gt_t[k] - tt) < 0.02
A, B = P[ok, :2], G[k[ok], :2]; ma, mb = A.mean(0), B.mean(0); U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb)); R = (U @ Vt).T
if np.linalg.det(R) < 0: Vt[-1] *= -1; R = (U @ Vt).T
P = np.c_[(P[:, :2] - ma) @ R.T + mb, P[:, 2] + math.atan2(R[1, 0], R[0, 0])]
def M(S, A_):
    m = W.metrics(S, [], gw, go, seen, arcs=list(A_), gt_arcs=ga)
    return " ".join(f"{k_}={m.get(k_)}" for k_ in ("segments", "coverage_pct", "precision_pct", "on_clutter_pct", "spurious_pct", "offset_cm_mean", "arcs"))
pts = W.map_points(st, ang, sc, tt, P, beam_time=bt); t0 = time.perf_counter(); s0, a0, _, _ = W.extract_field(pts); t1 = time.perf_counter()
r = cvcad.build(st, ang, sc, bt, tt, P); t2 = time.perf_counter()
lab = r["labels"]; u, c = np.unique(lab, return_counts=True)
print(f"  field (today)     {M(s0, a0)}  [{t1-t0:.1f} s]")
print(f"  CV + refine       {M(r['lines'], r['arcs'])}  [{t2-t1:.1f} s]")
print("  point labels:", {k_: f"{100*v/len(lab):.1f} %" for k_, v in zip(u, c)})
