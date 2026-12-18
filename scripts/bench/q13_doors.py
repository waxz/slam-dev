"""Doors found on virtual lines (gaps seen through) against the plan's doorways (gaps between collinear plan walls)."""
import sys, json, math, numpy as np
D, J = sys.argv[1], json.load(open(sys.argv[2]))
env = json.load(open(f"{D}/env.json")); Wp = np.array(env["walls"], float).reshape(-1, 4)
def true_doors(Wp, ang_tol=1.0, off_tol=0.05, gmin=0.5, gmax=3.0):
    out = []
    for i in range(len(Wp)):
        for j in range(i + 1, len(Wp)):
            a, b = Wp[i], Wp[j]; da = a[2:] - a[:2]; db = b[2:] - b[:2]
            ta, tb = math.atan2(da[1], da[0]) % math.pi, math.atan2(db[1], db[0]) % math.pi
            if min(abs(ta - tb), math.pi - abs(ta - tb)) > math.radians(ang_tol): continue
            d = da / np.linalg.norm(da); n = np.array([-d[1], d[0]])
            if max(abs((b[:2] - a[:2]) @ n), abs((b[2:] - a[:2]) @ n)) > off_tol: continue
            ua = sorted([0, np.linalg.norm(da)]); ub = sorted([(b[:2] - a[:2]) @ d, (b[2:] - a[:2]) @ d])
            g0, g1 = (ua[1], ub[0]) if ub[0] > ua[1] else (ub[1], ua[0])
            if gmin <= g1 - g0 <= gmax:
                # no other plan wall between them on this line
                out.append(a[:2] + d * (g0 + g1) / 2)
    return out
T = true_doors(Wp)
F = []
for v in J.get("virtual_lines", []):
    t = math.radians(v["theta_deg"]); dk = np.array([math.cos(t), math.sin(t)]); nk = np.array([math.sin(t), -math.cos(t)])
    for g in v["gaps"]:
        if g["type"] == "door" and 0.4 <= g["u1"] - g["u0"] <= 3.0:
            F.append(nk * v["rho"] + dk * (g["u0"] + g["u1"]) / 2)
match = sum(1 for t in T if F and min(np.linalg.norm(np.array(f) - t) for f in F) < 0.5)
fp = sum(1 for f in F if not T or min(np.linalg.norm(np.array(f) - t) for t in T) >= 0.5)
print(f"{D.split('/')[-1]}: doorways in the plan {len(T)}, door gaps found {len(F)}: {match} of the plan's found (within 0.5 m), {fp} not in the plan")
