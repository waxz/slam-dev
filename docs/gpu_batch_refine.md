# Batch refinement of an exported map and trajectory on the GPU (evaluation, December 2026)

Question: we export the scans and the trajectory (the point map follows from them). Can a GPU batch job re-match
everything against the map and improve the map and the trajectory? Tested with `scripts/bench/gpu_batch_refine.py`
on our own SLAM outputs (Ceres, `--lc-adaptive --lc-bnb --async --free-space`, the viewer's defaults). Trajectory error
is RMSE after a rigid fit, against the exact simulated truth or OpenLORIS's ground truth.

## Method

Each outer iteration does three steps:

1. **Build the maps.** The point map is built from all scans at the current poses: a 2.5 cm grid, turned into a
   truncated distance field. The run is cut into K time folds. Each fold gets its own field without its own scans,
   so a scan is never matched against itself.
2. **Match every scan at once on the GPU.** Batched Gauss–Newton, deskewed with the trajectory's own velocity. Each
   scan gives a pose and its information matrix.
3. **Smooth.** A sparse least-squares solve combines those poses with the input trajectory's consecutive relative
   motions, used as priors. The trajectory keeps its local shape; evidence from revisits moves it.

Speed per iteration: fields 0.4–2.5 s (CPU EDT); matching all scans on the GPU 0.06–0.25 s, for 2,000–6,500 scans
of 270 beams; smoothing 0.2–0.9 s.

## Results

Default settings (K = 8; priors 5 mm and 0.1° per step; 5 cm per point):

| run | SLAM | after 1 | after 4 iterations | map residual (cm) |
|---|---|---|---|---|
| sim rooms | 0.31 | 0.50 | 0.62 | 0.51 → 0.52 |
| sim corridor | 17.0 | 18.8 | 33.0 | 0.25 → 0.22 |
| sim hub | 94.5 | 102.7 | 105.3 | 0.90 → 0.82 |
| sim office_ring | 177.1 | 185.8 | 190.7 | 1.49 → 0.67 |
| OpenLORIS cafe1-1 | 4.5 | 5.4 | 5.8 | 1.57 → 1.51 |
| OpenLORIS cafe1-2 | 5.4 | 6.9 | 7.7 | 1.10 → 0.96 |

Stiffer priors and fewer folds (two iterations each):

| settings | rooms | corridor | cafe1-2 |
|---|---|---|---|
| priors 2 mm / 0.05°, 20 cm per point | 0.31 → 0.38 → 0.46 | 17.0 → 15.5 → 18.9 | 5.4 → 6.7 → 7.1 |
| priors 1 mm / 0.02°, 50 cm per point | 0.31 → 0.31 → 0.34 | 17.0 → 13.4 → 14.1 | 5.4 → 6.1 → 6.5 |
| K = 2, priors 2 mm / 0.05° | 0.31 → 0.37 → 0.42 | 17.0 → 17.0 → 18.6 | 5.4 → 8.8 → 8.3 |

**It does not help.** The map becomes slightly sharper (the residual drops), but the trajectory moves away from the
truth in every case except one corridor setting. Even that one is only 17 → 13 cm after one iteration, and it loses
the gain on the next. The simulated truth is exact, so this is not a ground-truth artefact.

## Why

- **Consistent is not correct.** The map is made from the same poses being refined. A warped but self-consistent
  map is a minimum: the scans agree with each other, and the whole set drifts. Nothing anchors the low-frequency
  shape. Scan-to-map residuals constrain poses relative to other poses that are also moving.
- **Degenerate directions drift.** Along a corridor the map says nothing (corridor 17 → 33 cm). Only the
  relative-motion priors hold it, and over thousands of steps they allow a random walk.
- **Large errors are topological.** In the hub and office_ring the errors are missed or wrong loop closures, which
  leave doubled walls. Local matching against a map that contains the wrong copy pulls towards that copy. A local
  method cannot fix a global error.
- **There is little local error left.** Our front end already matches scan to submap and the back end closes loops.
  The remaining error is low-frequency (rooms 3 mm), which is exactly what this kind of refinement cannot see.

## What would improve the map and trajectory (and where the GPU helps)

1. **Find the missed loops.** The big errors (hub 95 cm, office_ring 177 cm) are loops not closed. The GPU's
   brute-force pose search ([cad_gpu_matching.md](cad_gpu_matching.md): 13–26 M poses in 0.5–0.9 s per scan) can
   test every keyframe pair against every submap, without a radius limit. The candidates go through the usual
   verification (branch-and-bound score, free space) into the Ceres pose graph. This is the experiment worth doing
   next.
2. **Use the map residual as a diagnostic.** The per-scan residual and inlier count from one GPU pass (0.1 s for a
   whole run) shows where the map disagrees with itself (doubled walls, a bad loop). It can trigger targeted loop
   searches; it should not be used to move poses directly.
3. **A real joint optimization.** Poses and map structure estimated together (walls and arcs as landmarks, stage C
   of [cad_fusion.md](cad_fusion.md); the plane / edge bundle adjustment of BALM and HBA in 3-D) with the pose graph's
   loop constraints in the same problem. That is a sparse solve (Ceres), not a GPU batch.

## Verdict

| idea | verdict |
|---|---|
| re-match all scans against the exported map, iterate | **no**: sharper map, worse trajectory (measured on six runs) |
| GPU batch residuals as a map-consistency check | **yes**: cheap (0.1 s for a run), points at the bad regions |
| GPU exhaustive loop search over the exported keyframes | **worth testing**: it targets the errors we actually have |
| joint poses + structure (stage C) | the principled fix; Ceres, not the GPU |
