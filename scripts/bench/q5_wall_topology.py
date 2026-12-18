"""Q5: is the extracted map a drawing? Wall ends that meet another wall (a corner or T), at the true plan vs extracted."""
import sys, json, math, numpy as np
sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts")
import walls as W
def ends_closed(S, tol):
    S = np.asarray(S, float).reshape(-1, 4); E = np.r_[S[:, :2], S[:, 2:]]; own = np.r_[np.arange(len(S)), np.arange(len(S))]
    def dseg(p, s):
        a, b = s[:2], s[2:]; e = b - a; t = np.clip((p - a) @ e / max(e @ e, 1e-12), 0, 1); return np.linalg.norm(p - (a + t * e))
    closed = 0
    for k, p in enumerate(E):
        d = min((dseg(p, S[j]) for j in range(len(S)) if j != own[k]), default=9)
        closed += d <= tol
    return closed / max(len(E), 1)
D, traj = sys.argv[1], sys.argv[2]; env = json.load(open(f"{D}/env.json"))
st, ang, sc, bt = W.read_bin(f"{D}/scans_odom_imu_bt.bin")
for name, (tt, P) in (("true poses", W.read_tum(f"{D}/gt.tum")), ("SLAM poses", W.read_tum(traj))):
    pts = W.map_points(st, ang, sc, tt, P, beam_time=bt); segs, arcs, _, _ = W.extract_field(pts)
    S = [s["p0"] + s["p1"] for s in segs if s["len"] >= 0.5]
    print(f"{name:11s} extracted {len(S)} lines >= 0.5 m: ends meeting another wall within 10 cm {100*ends_closed(S,0.10):.0f} %, within 30 cm {100*ends_closed(S,0.30):.0f} %")
G = [w for w in env["walls"]]
print(f"true plan   {len(G)} walls: ends meeting another wall within 10 cm {100*ends_closed(G,0.10):.0f} %")
