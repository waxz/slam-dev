# Exhaustive loop search on the GPU, and why office_ring and hub fail (December 2026)

**Fixed in the front end** (`--degen-remap`, automatic since this study, [options.md](options.md)): in a corridor the
scan's information along its weak direction is dropped and the wheel odometry decides the forward motion. Full SLAM
(the viewer's defaults, Ceres): office_ring 177 → **5.6 cm**, hub 94.5 → **6.2 cm**, corridor 17.0 → 15.8 cm; rooms
0.31 → 0.32 cm and OpenLORIS cafe1-1 / cafe1-2 unchanged (4.5 / 5.4 cm). The C++ back end needed no change: its own
loops then close the map, better than this offline pass (11 cm). Off with `--odom-tau` (the CARMEN logs, where
forcing it costs 0.1–0.3 cm). The offline GPU search remains as a tool, in the viewer's GPU tab.

**On the fixed SLAM output it makes things worse** (same settings): rooms 0.32 → 1.09 cm, hub 6.2 → 11.5 cm (254 wrong
loops), office_ring 5.6 → 105 cm (1,152 wrong loops), corridor unchanged (no loop accepted). With an accurate input the
drift gate (0.5 m + 2 % of the path) is far looser than the trajectory's error, so repeated structure (doors at a fixed
spacing) gets through, and loops measured on 4 cm fields are noisier than the trajectory. Use it as a diagnostic, not as
a correction; the online back end is better.

Script: `scripts/bench/gpu_loop_search.py <scans.bin> <trajectory.tum> <out.tum> [--gt gt.tum]`. It runs offline on an
exported SLAM result (the scans and our trajectory). Error is trajectory RMSE after a rigid fit, against the exact
simulated truth.

## Method

1. **Keyframes and local maps.** A keyframe every 0.5 m or 15°. Each has a local map built from the scans within
   ±3 m of path (`--win 3`), in its own frame, as a distance field (4 cm, ±16 m) plus a min-pooled coarse field.
2. **Pairs.** Keyframes more than 10 m apart along the path, and within 6 m of each other according to the trajectory.
3. **GPU search.** Centred on the trajectory's own relative pose: ±4 m and ±30° coarse (20 cm, 3°), then
   Gauss–Newton on the fine field. Each pair keeps its best pose and its best distinct second.
4. **Acceptance.** Inlier share ≥ 0.6, the second peak 1.3 times worse, not degenerate, and a **drift gate**: the loop
   may move the trajectory's estimate by at most 0.5 m + 2 % of the path between the two keyframes.
5. **Pose graph.** Keyframes, with the trajectory's relative motions as chain edges and the loops as Cauchy-robust
   edges. Gauss–Newton with a sparse direct solve, iteratively reweighted, the Cauchy scale annealed from 300 down to
   3 (graduated non-convexity): about 1 s. Every scan then moves with its keyframe.

Cost: local maps 20–30 s (CPU EDT); GPU search 8–43 s for 2,000–10,700 pairs (RTX 3070, unfused PyTorch).

## Results (sim)

| world | our SLAM | + GPU loops | wheel-odometry distance | + GPU loops |
|---|---|---|---|---|
| rooms | 0.31 | 0.91 | 6.1 | 2.5 |
| corridor | 17.0 | 17.0 (no loop accepted) | 20.4 | 20.4 |
| hub | 94.5 | 61.2 | 43.8 | **4.6** |
| office_ring | 177.1 | 174.6 | 32.8 | **11.3** |

"Wheel-odometry distance": the input trajectory rebuilt step by step with SLAM's heading and direction of travel, and
the wheel odometry's travelled distance (`--odom-dist`).

OpenLORIS cafe1-1 and cafe1-2: no pairs pass (the sequences are short, with few revisits more than 10 m apart along
the path). `--odom-dist` makes them worse (4.5 → 14.5 cm, 5.4 → 20.5 cm): that robot's odometry under-reads distance
by 2–3 %.

## What was wrong, in order of discovery

1. **The solver.** scipy's `least_squares` with a Cauchy loss stopped at its evaluation limit. Worse, correct loops
   start 1–2 m off (30–60 σ), so a robust kernel treats them as outliers from the first step. Even perfect loops (from
   the ground truth) only reached 166 cm. Fix: our own Gauss–Newton with IRLS and an annealed scale. Perfect loops then
   reach 1.7 cm on office_ring (after the odometry-distance fix).
2. **The front end shortens corridors, the same way on every lap.** office_ring's SLAM trajectory is **4.2 % too
   short**: in corridors the scan matcher under-reads forward motion (up to 71 cm in one second). Every lap is
   shortened alike, so loops between laps *agree* with the shrunken map. Correct loops alone left 175 cm. Loop closure
   cannot fix a systematic error that repeats on every pass; the forward distance must come from the wheels.
3. **Repetitive structure.** A ring corridor with evenly spaced doors aliases by one door spacing (about 3.4 m), and
   the long corridor by about 4 m. Those false matches have the same inlier share and peak ratio as true ones.
   - Fix: the drift gate. The corridor then accepts no loops (it had 112 loops, all wrong, giving 185 cm).
   - A tighter search window (±1.2–2 m) is worse (42–71 cm). The false matches left are then near the truth too, and
     the robust kernel can no longer separate them. A wide window plus the gate is better: false matches stay far off
     and are rejected.
4. **The trajectory as the initial pose works.** Its relative pose between overlapping keyframes is within 2.1 m and
   1.6° (p99) on office_ring as SLAM gives it, and within 1.2 m with the odometry distance.

## Conclusions and next steps

- The large simulator failures are **front-end degeneracy**, not missed loops: hub 95 → 4.6 cm and office_ring 177 →
  11 cm once the forward distance is right and the loops are searched exhaustively.
- `--odom-dist` here is a blunt global substitution. It hurts where the scan matcher is right (rooms 0.3 → 6 cm) and
  where the odometry is biased (OpenLORIS). The fix belongs in the C++ front end: **degeneracy-aware fusion**. Take the
  wheel odometry only along the directions the scan does not constrain (the Hessian's weak eigenvector, as in the
  degeneracy literature; our `--lc-degenerate` flags already compute it for loops), and keep the scan elsewhere.
- **The GPU loop search** (with the drift gate and the GNC solver) is a good offline back end for exported runs. It also
  serves as the reference for what the online loop detector misses. On rooms it adds a little noise (0.31 → 0.91 cm):
  loops measured on a 4 cm field are noisier than a 3 mm trajectory. Weight loops by their own Hessian before using it
  as a default.
