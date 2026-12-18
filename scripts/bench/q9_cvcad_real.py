"""Q9 on a real run without a plan: CV + refine vs the field extraction; point labels; a figure."""
import sys, json, time, numpy as np
sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts"); sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts")
import walls as W, cvcad
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
run, out = sys.argv[1], sys.argv[2]; m = json.load(open(f"{run}/meta.json"))
st, ang, sc, bt = W.read_bin(m["argv"][1]); tt, P = W.read_tum(f"{run}/out.tum")
pts = W.map_points(st, ang, sc, tt, P, beam_time=bt); t0 = time.perf_counter(); s0, a0, _, _ = W.extract_field(pts); t1 = time.perf_counter()
r = cvcad.build(st, ang, sc, bt, tt, P); t2 = time.perf_counter()
def stats(S, A):
    L = np.array([s["len"] for s in S]); return f"{len(S)} lines, {L.sum():.0f} m, median {np.median(L):.2f} m, >2 m: {(L > 2).sum()} ({L[L > 2].sum():.0f} m), arcs {len(A)}"
print(f"field (today): {stats(s0, a0)} [{t1-t0:.1f} s]")
print(f"CV + refine  : {stats(r['lines'], r['arcs'])} [{t2-t1:.1f} s]; rms median {100*np.median([s['rms'] for s in r['lines']]):.1f} cm, thickness median {100*np.median([s['thickness'] for s in r['lines']]):.1f} cm")
lab = r["labels"]; u, c = np.unique(lab, return_counts=True); print("point labels:", {k: f"{100*v/len(lab):.1f} %" for k, v in zip(u, c)})
fig, ax = plt.subplots(1, 2, figsize=(22, 13))
for a_, (title, S, A) in zip(ax, (("field (today)", s0, a0), ("CV initial + point refinement; points by label", r["lines"], r["arcs"]))):
    if title.startswith("CV"):
        col = {"structure": "#9ca3af", "clutter": "#f59e0b", "transient": "#ef4444", "other": "#60a5fa"}
        for k in ("other", "clutter", "transient", "structure"):
            Q = r["pts"][lab == k][::3]; a_.scatter(Q[:, 0], Q[:, 1], s=0.3, c=col[k], label=k)
        a_.legend(markerscale=20, loc="lower right")
    else:
        a_.scatter(pts[::3, 0], pts[::3, 1], s=0.3, c="#9ca3af")
    for s in S: a_.plot([s["p0"][0], s["p1"][0]], [s["p0"][1], s["p1"][1]], c="#7c3aed", lw=2)
    for q in A:
        t = np.radians(np.linspace(q["a0"], q["a1"], 60)); a_.plot(q["c"][0] + q["r"] * np.cos(t), q["c"][1] + q["r"] * np.sin(t), c="#16a34a", lw=2.5)
    a_.set_aspect("equal"); a_.set_title(f"{title}: {len(S)} lines, {len(A)} arcs")
plt.savefig(out, dpi=55, bbox_inches="tight")
