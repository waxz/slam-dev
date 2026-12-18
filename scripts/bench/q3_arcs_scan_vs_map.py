"""Q3: arcs from single scans (what per-scan extractors see) vs from the accumulated map (ours), sim hub, true poses."""
import sys, json, math, numpy as np
sys.path.insert(0, "/mnt/disk-1/dev/slam-dev/scripts")
import walls as W
D = sys.argv[1]; env = json.load(open(f"{D}/env.json")); arcs = np.array(env["arcs"], float)
st, ang, sc, bt = W.read_bin(f"{D}/scans_odom_imu_bt.bin"); gt_t, G = W.read_tum(f"{D}/gt.tum")
cx, cy, r0 = arcs[0, :3]; print(f"true circle c=({cx},{cy}) r={r0}  ({len(arcs)} arcs: doorways cut it)")
k = np.clip(np.searchsorted(gt_t, st), 0, len(gt_t) - 1)
errs, spans, npts, seen_scans = [], [], [], 0
for i in range(0, len(st), 3):
    x, y, h = G[k[i]]; rr = sc[i]; okb = np.isfinite(rr) & (rr < 20)
    th = h + ang[okb]; X = np.c_[x + rr[okb] * np.cos(th), y + rr[okb] * np.sin(th)]
    on = np.abs(np.hypot(X[:, 0] - cx, X[:, 1] - cy) - r0) < 0.05                 # beams on the round wall (oracle label)
    if on.sum() < 12: continue
    seen_scans += 1
    idx = np.flatnonzero(on); br = np.flatnonzero(np.diff(idx) > 2); runs = np.split(idx, br + 1)
    run = max(runs, key=len)
    if len(run) < 12: continue
    P = X[run]; c, r = W.fit_circle(P)
    a = np.unwrap(np.arctan2(P[:, 1] - cy, P[:, 0] - cx)); spans.append(math.degrees(np.ptp(a)))
    errs.append((math.hypot(c[0] - cx, c[1] - cy), abs(r - r0))); npts.append(len(P))
errs = np.array(errs); spans = np.array(spans)
print(f"scans seeing the round wall: {seen_scans}; with one run >= 12 beams: {len(errs)}")
print(f"single-scan run: span median {np.median(spans):.0f} deg (p10 {np.percentile(spans,10):.0f}, p90 {np.percentile(spans,90):.0f}), beams median {np.median(npts):.0f}")
print(f"single-scan circle fit (true poses!): centre error median {100*np.median(errs[:,0]):.1f} cm, p90 {100*np.percentile(errs[:,0],90):.1f} cm; radius error median {100*np.median(errs[:,1]):.1f} cm, p90 {100*np.percentile(errs[:,1],90):.1f} cm")
for lim in (30, 45):
    m = spans >= lim; print(f"  runs spanning >= {lim} deg (an arc test like ours): {100*m.mean():.0f} % of them")
# a split-and-merge line extractor's view of the same arc: segments needed within 2 cm (sagitta) of a circle of r0
for tol in (0.01, 0.02):
    L = 2 * math.sqrt(2 * r0 * tol); print(f"lines-only representation of r={r0} m within {100*tol:.0f} cm: chords of {L:.2f} m -> {math.ceil(2*math.pi*r0/L)} segments per full circle")
# ours: the map-level fit (gradient-field extraction on the accumulated map, true poses)
pts = W.map_points(st, ang, sc, gt_t, G, beam_time=bt); segs, A, _, _ = W.extract_field(pts)
for a_ in A:
    print(f"map-level arc: c=({a_['c'][0]:.3f},{a_['c'][1]:.3f}) r={a_['r']:.3f}  -> centre error {100*math.hypot(a_['c'][0]-cx, a_['c'][1]-cy):.2f} cm, radius error {100*abs(a_['r']-r0):.2f} cm, span {a_['a1']-a_['a0']:.0f} deg")
