"""Q10: the C++ cad_cv (OpenCV) on a sim run: walls into the world frame, metrics against the plan."""
import sys, json, math, subprocess, time, numpy as np
sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts")
import walls as W
D, traj, out = sys.argv[1], sys.argv[2], sys.argv[3]; extra = sys.argv[4:]
BIN = "/mnt/disk-1/dev/slam-dev/cpp_frontend/build/cad_cv"
t0 = time.perf_counter(); r = subprocess.run([BIN, f"{D}/scans_odom_imu_bt.bin", traj, out, *extra], capture_output=True, text=True); t1 = time.perf_counter()
J = json.load(open(out + ".json"))
env = json.load(open(f"{D}/env.json")); gw = np.array(env["walls"], float).reshape(-1, 4); go = np.array(env.get("obstacles", []), float).reshape(-1, 4)
ga = np.array(env.get("arcs", []), float).reshape(-1, 5) if env.get("arcs") else None
st, ang, sc, bt = W.read_bin(f"{D}/scans_odom_imu_bt.bin"); gt_t, G = W.read_tum(f"{D}/gt.tum"); seen = W.map_points(st, ang, sc, gt_t, G, every=4, beam_time=bt)
tt, P = W.read_tum(traj); k = np.clip(np.searchsorted(gt_t, tt), 0, len(gt_t) - 1); ok = np.abs(gt_t[k] - tt) < 0.02
A, B = P[ok, :2], G[k[ok], :2]; ma, mb = A.mean(0), B.mean(0); U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb)); R = (U @ Vt).T
if np.linalg.det(R) < 0: Vt[-1] *= -1; R = (U @ Vt).T
def tw(p): return ((np.array(p) - ma) @ R.T + mb).tolist()
segs = []
for w in J["walls"]:
    p0, p1 = tw(w["p0"]), tw(w["p1"]); d = np.subtract(p1, p0)
    segs.append({"p0": p0, "p1": p1, "len": w["len"], "angle": math.atan2(d[1], d[0]), "thickness": w["thickness"], "rms": w["rms"], "cells": w["support"]})
th = math.atan2(R[1, 0], R[0, 0]); arcs = []
for q in J.get("arcs", []):
    arcs.append({**q, "c": tw(q["c"]), "a0": q["a0"] + math.degrees(th), "a1": q["a1"] + math.degrees(th)})
m = W.metrics(segs, [], gw, go, seen, arcs=arcs, gt_arcs=ga)
def ends_closed(S, tol):  # the share of wall ends that meet another wall (as q5_wall_topology.py)
    S = np.asarray(S, float).reshape(-1, 4); E = np.r_[S[:, :2], S[:, 2:]]; own = np.r_[np.arange(len(S)), np.arange(len(S))]
    def dseg(p, s_):
        a_, b_ = s_[:2], s_[2:]; e = b_ - a_; t = np.clip((p - a_) @ e / max(e @ e, 1e-12), 0, 1); return np.linalg.norm(p - (a_ + t * e))
    return sum(min((dseg(p, S[j]) for j in range(len(S)) if j != own[k]), default=9) <= tol for k, p in enumerate(E)) / max(len(E), 1)
S5 = [s_["p0"] + s_["p1"] for s_ in segs if s_["len"] >= 0.5]
L = J["labels"]; n = sum(L.values())
print(f"  cad_cv (C++)  segments={m['segments']} coverage_pct={m.get('coverage_pct')} precision_pct={m.get('precision_pct')} on_clutter_pct={m.get('on_clutter_pct')} spurious_pct={m.get('spurious_pct')} offset_cm_mean={m.get('offset_cm_mean')}  [{t1-t0:.1f} s; images {J['t_images_s']} s, hough {J['t_hough_s']} s]")
print(f"  arcs={m.get('arcs')} arc_centre_err_cm={m.get('arc_centre_err_cm')} arc_radius_err_cm={m.get('arc_radius_err_cm')} | circles {J.get('circles')}, gap-merged {J.get('gap_merged')}, thick walls {J.get('thick_walls')}, snapped ends {J.get('snapped_ends')} | wall ends meeting another wall within 10 cm: {100*ends_closed(S5,0.10):.0f} % (plan {100*ends_closed(gw,0.10):.0f} %)")
VL = J.get("virtual_lines", [])
print(f"  constraints: directions {len(J.get('directions_deg', []))}, perpendicular pairs {J.get('perpendicular_pairs')}, virtual lines {len(VL)} (walls in them {sum(len(v['walls']) for v in VL)}), gaps {J.get('gaps')}")
print("  labels:", {k_: f"{100*v/n:.1f} %" for k_, v in L.items()}, "islands", J["islands"])
