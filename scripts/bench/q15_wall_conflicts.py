"""Q15: one wall, several definitions? Walls extracted per submap (final submap poses), copies across passes associated;
agreeing (<= 6 cm) or conflicting (6-40 cm apart); does a loop link the two submaps?"""
import sys, json, math, numpy as np
sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts")
import walls as W
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
R = sys.argv[1]
sm_pts, sm_order, cur, loops = {}, {}, -1, []
last_poses = None
for line in open(f"{R}/events.jsonl"):
    e = json.loads(line); k = e.get("e")
    if k == "sm":
        i = int(e["id"]); sm_pts[i] = np.asarray(e["pts"], float).reshape(-1, e.get("dim", 2))[:, :2] / 100.0
        if i not in sm_order: sm_order[i] = len(sm_order); cur = max(cur, i)
    elif k == "poses":
        last_poses = np.asarray(e["sm"], float).reshape(-1, 3)
    elif k == "loop":
        if e.get("k") in ("ok", "degen", "big") and "sm" in e:
            loops.append((int(e["sm"]), cur, e.get("k")))  # matched submap, the submap being built
P = last_poses
def world(i):
    c, s = math.cos(P[i, 2]), math.sin(P[i, 2]); q = sm_pts[i]
    return np.c_[P[i, 0] + c * q[:, 0] - s * q[:, 1], P[i, 1] + s * q[:, 0] + c * q[:, 1]]
segs = []
for i in sorted(sm_pts):
    if i >= len(P) or len(sm_pts[i]) < 200: continue
    try: L, _, _, _ = W.extract_field(world(i))
    except Exception: continue
    for s in L:
        if s["len"] >= 1.0: s["sm"] = i; segs.append(s)
print(f"submaps {len(sm_pts)}, loops {len(loops)}, walls >= 1 m per submap {len(segs)}")
linked = set()
for a, b, _ in loops:
    for da in (-1, 0, 1):
        for db in (-1, 0, 1): linked.add((min(a + da, b + db), max(a + da, b + db)))
pairs = []
for i in range(len(segs)):
    A = segs[i]; p0, p1 = np.array(A["p0"]), np.array(A["p1"]); d = (p1 - p0) / np.linalg.norm(p1 - p0); n = np.array([-d[1], d[0]])
    for j in range(i + 1, len(segs)):
        B = segs[j]
        if abs(A["sm"] - B["sm"]) < 3: continue  # same pass (neighbouring submaps overlap anyway)
        if abs(math.remainder(A["angle"] - B["angle"], math.pi)) > math.radians(4): continue
        q0, q1 = np.array(B["p0"]), np.array(B["p1"]); off = 0.5 * ((q0 - p0) @ n + (q1 - p0) @ n)
        if abs(off) > 0.40: continue
        ua = sorted([0, np.linalg.norm(p1 - p0)]); ub = sorted([(q0 - p0) @ d, (q1 - p0) @ d])
        ov = min(ua[1], ub[1]) - max(ua[0], ub[0])
        if ov < 0.5: continue
        # the free space between them would make them two sides of a thin space (two walls), not two copies: skip
        # pairs whose offset is so large a corridor fits (> 0.4 m excluded above)
        key = (min(A["sm"], B["sm"]), max(A["sm"], B["sm"]))
        pairs.append((abs(off), ov, key in linked, A, B))
agree = [p for p in pairs if p[0] <= 0.06]; conf = [p for p in pairs if p[0] > 0.06]
print(f"cross-pass copies of a wall: {len(pairs)}; agreeing (<= 6 cm) {len(agree)}, conflicting (6-40 cm) {len(conf)}")
for name, S in (("agreeing", agree), ("conflicting", conf)):
    if S: print(f"  {name}: linked by a loop {100*np.mean([p[2] for p in S]):.0f} %, offset median {100*np.median([p[0] for p in S]):.1f} cm, overlap {np.sum([p[1] for p in S]):.0f} m")
conf.sort(key=lambda p: -p[1])
print("largest conflicts (offset, overlap, submaps, loop-linked):")
for off, ov, lk, A, B in conf[:12]:
    mid = (np.array(A["p0"]) + A["p1"]) / 2
    print(f"  {100*off:5.1f} cm  {ov:4.1f} m  submaps {A['sm']:3d} / {B['sm']:3d}  loop {'yes' if lk else 'NO '}  at ({mid[0]:.1f}, {mid[1]:.1f})")
fig, ax = plt.subplots(figsize=(13, 13))
for i in sm_pts:
    if i < len(P): q = world(i); ax.scatter(q[:, 0], q[:, 1], s=0.2, c="#9ca3af")
for off, ov, lk, A, B in conf:
    for S, c in ((A, "#dc2626" if not lk else "#f59e0b"), (B, "#dc2626" if not lk else "#f59e0b")):
        ax.plot([S["p0"][0], S["p1"][0]], [S["p0"][1], S["p1"][1]], c=c, lw=2)
ax.set_aspect("equal"); ax.set_title("walls defined twice across passes (6-40 cm apart): red = no loop links the submaps, orange = linked")
plt.savefig(sys.argv[2], dpi=60, bbox_inches="tight")
