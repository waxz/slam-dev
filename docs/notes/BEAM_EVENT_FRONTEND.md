# Beam-event local mapping front end: idea and feasibility

> **Note (2026-12-17):** the Python/Cython scripts behind this page (`beam_ekf_test.py`, `beam_event_feasibility.py`,
> `beam_slam_run.py`, `beam_interp_run.py`, `beam_pg_slam.py`, `beam_pg2.py`, `freespace_check.py`, the plot scripts
> `plot_interp_maps.py` / `plot_beam_vs_carto.py`, and `beam_ekf/beam_ekf.pyx`, `beam_ekf/scanmatch.pyx`) were removed.
> The C++ front end in `cpp_frontend/` replaces them (see `FRONTEND_REVIEW.md`); they remain in git history at commit
> `a25cb97`. Results marked "known map" here matched against the true walls: they are localization, not SLAM. All
> pipelines started at the true first pose; SLAM runs now start at the zero pose, with ground truth used only for scoring.


## Idea, restated

Today the front end consumes a *scan*: 1 080–1 440 beams are bundled, assigned one pose (or one
constant-velocity deskew) and matched as a batch. The proposal is to treat each beam as an **observation
event** `e = (t, angle, range, valid)` and make everything downstream event-driven:

1. **State.** A continuous-time pose (here SE(2) plus velocity) with covariance, propagated to
   each beam's own timestamp. No scan boundary, no deskew step, no "scan pose".
2. **Update.** Each beam is a scalar constraint (endpoint on the map surface) with its own gate and
   noise model; sequential Kalman updates are equivalent to a batch update for the linear case, so
   cost is O(1) per beam.
3. **Map.** Each beam writes two kinds of evidence: the endpoint (occupied) and the ray segment (free
   space), weighted by the *current pose covariance*, so uncertain beams blur the map instead of
   corrupting it. The submap is a probabilistic field (grid / distance field / Gaussians).
4. **Output to the back end.** Each submap carries its pose covariance, and keeps the ray evidence,
   so a loop closure can be checked against free space as well as against endpoints.

Why: it removes the deskew approximation, lets noisy beams be gated individually, and gives the
back end the free-space evidence it currently lacks (the bottleneck found in this folder is false loop
closures, which are endpoint matches shifted by one rack pitch).

## What exists already (not novel by itself)

Search results (abstract-level only, not full papers; arXiv IDs from search snippets):
- Per-point continuous-time estimation in 3-D: [CTE-MLO](https://arxiv.org/html/2408.04901v1) (each point queries a GP trajectory at its timestamp, with a Kalman filter), [RESPLE](https://arxiv.org/pdf/2504.11580v2) (B-spline + iterated EKF), a [point-wise LIO](https://isprs-archives.copernicus.org/articles/XLVIII-4-W10-2024/29/2024/isprs-archives-XLVIII-4-W10-2024-29-2024.pdf) using an iterated EKF, [asynchronous multi-LiDAR with per-point uncertainty](https://arxiv.org/pdf/2305.16792).
- GP motion priors and continuous-time distance fields: [Burnett et al.](https://arxiv.org/pdf/2402.06174), [2Fast-2Lamaa](https://arxiv.org/pdf/2410.05433), GPTR, a [spline/GP survey](https://arxiv.org/html/2411.03951v2).
- Ray-free or Gaussian map representations: [D-Map](https://arxiv.org/pdf/2307.08493), [GMMap](https://arxiv.org/pdf/2306.03740), [Splat-LOAM](https://arxiv.org/pdf/2503.17491).
- Reference discrete design: [FAST-LIO2](https://arxiv.org/pdf/2107.06829) (one iterated Kalman update per scan).

I found none that targets **2-D** lidar with per-beam updates for ground-robot fleets, or that uses the
beam/ray evidence to verify loop closures in repetitive scenes. That is the open space, but the
searches were shallow (a few queries, snippets only) and could miss a paper.

## Feasibility experiment 1: does per-beam updating work, and what does it cost?

`beam_event_feasibility.py`. Localisation in the known warehouse/rooms map (isolates the front end),
no IMU or odometry, start at the true pose, 1 500 scans (75 s), 1 440 beams at 20 Hz, true beam timing
(beam `j` measured at `t + j/N * dt`). Per-beam EKF (state x, y, θ, vx, vy, ω; constant-velocity model;
distance-field residual; per-beam χ² gate) versus scan-batch Gauss–Newton with Huber weights, with and
without constant-velocity deskew.

| noise level | scan batch, no deskew | scan batch + CV deskew | **per-beam EKF** |
|---|---|---|---|
| L1 skew, σ 2 cm | 2.70 cm (max 7.2) | 0.95 cm (max 8.6) | **0.26 cm (max 0.8)** |
| L2 σ 5 cm + 2 % outliers | 2.78 cm | 0.98 cm | **0.57 cm** |
| L3 σ 10 cm + 5 % outliers | 2.98 cm | 1.27 cm | **1.24 cm** (max 3.5 vs 9.2) |
| L0 (scan cast from one pose) | 0.31 cm | 2.64 cm | 4.15 cm |
| cost, python, 1 core | 3–5 ms/scan | 3–5 ms/scan | 25–35 ms/scan |

Reading: with the beam timestamps right, the event filter is 4–10× more accurate than un-deskewed
batch matching and about as accurate as deskewed batch at heavy noise, with much smaller peaks (the
deskewed batch is jerky because it feeds on its own noisy velocity estimate). On L0 it is worse, because
that data has no sweep, which shows the method depends on correct per-beam timestamps. The cost
(25–35 ms/scan, 1 440 scalar updates in Python) is above the 50 ms/scan budget only marginally; a
compiled implementation should be one to two orders of magnitude faster, but this was **not measured**.

Not shown: mapping (the map is given), loop closure, speed above 1 m/s, a real sensor timestamp model,
real data. The result says only that the estimator half is sound.

## Feasibility experiment 2: do ray (free-space) constraints help verify loop closures?

`freespace_check.py`. For 300 true and 300 false loop closures of the default run on the full
warehouse, the node's scan is placed at the pose each constraint implies, in the **true** map:

| | endpoint fit (share within 8 cm of a wall) | rays that cross an obstacle |
|---|---|---|
| true loop closures | median 1.00 | median 0.9 %, p90 2.2 % |
| false loop closures (4 m / 8 m shifts) | median 0.93, p10 0.67 | median 3.5 %, p90 10.9 % |

A test using both, set to keep 90 % of true loop closures, rejects 87 % of false ones. This is an
optimistic bound: it scores against the true map rather than the (noisy) submap, and it is one world.
It does show the aliased matches are *not* perfect (rack ends and the outer wall break the periodicity),
and that the free-space term adds separation beyond hits. It does not replace the odometry-based
gate (which reached 0.042 m ATE) when drift is small, but it is the piece that works without a good
prior.

## Risks

- **Timestamps.** Per-beam timing must be calibrated (real lidars give time-increment per beam; our sim
  supplies it exactly). Errors of a few ms translate to centimetres at 1 m/s.
- **Linearisation.** One beam has no curvature information; a single-pass EKF needs a good prior and
  may need iteration or a short window (fixed-lag smoother) when the robot turns fast.
- **Map consistency.** In the experiment the map is given. An online map written by the same estimator
  risks self-confirmation; this is exactly what the back end must catch.
- **Compute at fleet scale.** Tens of thousands of updates/s per robot; needs compiled code (C++/Rust or
  vectorised blocks of beams between which the state is not reordered).
- **Novelty.** The per-beam estimator exists in 3-D. The defensible contribution is the 2-D
  ground-fleet setting plus ray evidence feeding loop-closure verification and submap covariance.

## Verdict

Feasible and worth a staged build, with the contribution aimed at the back-end interface rather than the
filter itself:

1. Port the per-beam EKF to a compiled implementation and measure latency (target < 5 ms/scan).
2. Build the map online (endpoint + ray evidence, covariance-weighted) and compare with Cartographer's
   local SLAM on rooms, warehouse and the real museum bag; metrics: ATE, wall thickness, ghost fraction.
3. Add ray-based verification to loop closure and test on the aliased warehouse against the gate and the oracle.
4. Test at 1.5–2 m/s, with timestamp errors, and on real data.

Stop criterion: if step 2 does not beat Cartographer's front end on wall thickness and ghost fraction
under skew and heavy noise, the front end gains nothing and only step 3 is worth keeping.

## Update: Cython implementation with odometry as the motion input

`beam_ekf/beam_ekf.pyx` (build: `cd beam_ekf && python3 setup.py build_ext --inplace`), test
`beam_ekf_test.py`. The state is now (x, y, θ) only; between beams the pose is propagated with the
causal odometry velocity (from consecutive odometry poses), then each beam is one gated scalar update
against the distance field. A scan whose odometry speed is below 2 cm/s and 0.02 rad/s skips the
per-beam propagation (static scan, no deskew). Same data as before (known map, 2 800 scans = 140 s,
rooms, start at the true pose), parameters qv = qw = 0.1, σ = 0.1, gate 6:

| level | dead-reckoning odometry error | per-beam EKF RMSE (max) | time |
|---|---|---|---|
| L1 skew, σ 2 cm | 27.6 m wheel / 1.7 m wheel+gyro | 0.24 cm (4.2) | 0.12 ms/scan |
| L2 σ 5 cm + outliers | same | 0.50 cm (4.3) | 0.12 ms/scan |
| L3 σ 10 cm + outliers | same | 0.98 cm (4.3) | 0.14 ms/scan |

- **Speed:** 0.12–0.15 ms per scan of 1 440 beams (about 90 ns per beam), versus 25–35 ms for the Python
  version: roughly 200× faster, and 350–400× below the 50 ms scan period. Taking every 2nd or 4th beam
  halves/quarters the time (L3: 3.16 / 3.41 cm vs 3.30 cm with the first, untuned parameters).
- **Odometry quality hardly matters** here: wheel-only and wheel+gyro inputs give the same result
  (their dead-reckoning errors differ by 16×), because the map updates absorb the bias. This is with
  a known map, which is the easy case.
- **Static skip:** for a parked robot (400 identical scans) the skip gives 1.0 cm drift versus 3.1 cm
  when per-beam propagation stays on, since process noise is injected on every beam otherwise. The
  speed difference is small (0.10 vs 0.11 ms/scan); the gain is stability, not time.
- **Tuning caveat:** the first parameters (qv = qw = 0.3, σ = 0.05) gave 0.52 / 1.47 / 3.3 cm (max 43 cm at
  L3); the table uses parameters chosen on this same data, so treat it as an upper bound. A process noise of
  1.0 or more, or a gate that is too loose, makes the filter lose lock for good (errors of 20–40 m): it
  has no recovery step, so a real system needs a relocalisation or a fallback to batch matching.
- **Still not tested:** an online map, loop closure, speeds above 1 m/s, real data, timestamp errors.

## Result: online map built by the beam filter versus Cartographer

`beam_ekf/beam_slam.pyx` (filter + online map), `beam_slam_run.py`, `plot_beam_vs_carto.py`,
`figures/beam_filter_vs_cartographer.png`. Rooms world, 140 s, same data for both; both trajectories are scored
with the same deskewed scan projection (`map_metrics.evaluate_map`). Cartographer: ROS 2 Jazzy, IMU + wheel
odometry (gyro bias removed), default settings, loop closure on. Beam filter: wheel+gyro odometry as the
motion input, no IMU, no loop closure, 3 cm map, no map given (it builds it from the first scans).

The online map stores endpoint hits (with neighbouring endpoints joined into continuous wall curves) and
free-space ray misses, written after each 5-scan chunk at the per-beam poses; the matching field is the
distance to cells that are mostly hits, rebuilt after each chunk.

| level | beam filter ATE | wall thickness | ghost | ms/scan | Cartographer ATE | thickness | ghost | floor with true poses |
|---|---|---|---|---|---|---|---|---|
| L1 | 3.5 cm | 0.066 | 0.0 % | 18.3 | 0.9 cm | 0.056 | 0.3 % | 0.055 / 0.0 % |
| L2 | 16.8 cm | 0.152 | 2.3 % | 18.8 | 3.5 cm | 0.141 | 2.4 % | 0.137 / 2.0 % |
| L3 | 41.0 cm | 0.308 | 18.3 % | 19.0 | 2.3 cm | 0.286 | 12.8 % | 0.283 / 12.3 % |

**Verdict: no gain over Cartographer here.** Cartographer is 4–18× better in ATE at every level and
slightly better in map thickness and ghost points; at L3 the beam filter's ghost fraction is 18 % against a
floor of 12 %. The beam filter's trajectory is smooth and its map is usable at L1/L2 (thickness within
1–2 cm of the floor), but it drifts: it matches each beam once against a map made of its own past estimates,
with a single linearisation and no local optimisation or loop closure, and every pose error is written back
into the map. The stop criterion set above (beat Cartographer's front end on thickness and ghosts under
skew and heavy noise) is **not met**.

What worked and what did not:
- A 0.5-cell offset between the occupancy grid and the distance-field sampling made the first version
  worse than odometry (94 cm ATE at L1); fixing it brought L1 to 7.4 cm. With a 3 cm grid: 3.5 cm.
- Writing the map delayed (after each chunk) was needed in principle (a beam otherwise matches its own earlier
  beams) but did not change the numbers here.
- With the map written from true poses the same filter holds 3.75 cm, so most of the drift comes from the
  self-referential map, not from the filter or the grid.
- Cost: 18 ms/scan, almost all of it rebuilding the distance field (a full 40×20 m exact transform every
  5 scans); the filter plus the map writes take about 1–2 ms. A windowed or incremental field would remove
  most of that. Cartographer runs offline here, so its time is not comparable.
- Not done: no loop closure or submaps for the beam filter, so no test of the free-space verification idea
  in a full pipeline; Cartographer was not tuned beyond defaults.

Conclusion: per-beam events do not by themselves beat a mature scan-matching front end with local submap
optimisation. The estimator part is cheap and accurate with a given map (experiment above), but an online
map needs the submap/optimisation structure that Cartographer already has. The remaining value is in the
interface to the back end (per-submap covariance from the filter, ray evidence for loop-closure checks), not
in replacing the front end.

## Variant: scan-level matching first, per-beam poses by interpolation

Suggested alternative (`beam_interp_run.py`): estimate only one pose per scan, then, once the next scan's pose is
known, interpolate the pose at which each beam fired between the two scan poses and write the beams into the map
at those poses (a smoothed pose, not a filtered one). During matching, beam `j` is cast from `p_i + (j/N)·Δ_i`,
with Δ_i the odometry motion over the sweep (zero for a static scan, so no deskew there). Gauss–Newton on the
scan pose with a distance-field map, 3 cm grid, same data and scoring as above. Ablations change only how the
beams are written to the map: `interp` (between the two estimated scan poses), `odom` (spread with the odometry
motion only), `rigid` (all beams at the scan pose).

| level | variant | ATE | wall thickness | ghost |
|---|---|---|---|---|
| L1 | interpolated | 15.6 cm | **0.058** | 0.1 % |
| L1 | odometry spread | 15.3 cm | 0.058 | 0.1 % |
| L1 | rigid | 12.0 cm | 0.075 | 0.1 % |
| L2 | interpolated | 20.4 cm | **0.143** | 2.1 % |
| L2 | odometry spread | 20.5 cm | 0.142 | 2.1 % |
| L2 | rigid | 13.1 cm | 0.149 | 2.4 % |
| L3 | interpolated | 32.1 cm | **0.291** | 13.3 % |
| L3 | odometry spread | 32.1 cm | 0.290 | 13.3 % |
| L3 | rigid | 20.7 cm | 0.294 | 13.5 % |
| reference | per-beam EKF (L1 / L2 / L3) | 3.5 / 16.8 / 41.0 cm | 0.066 / 0.152 / 0.308 | 0.0 / 2.3 / 18.3 % |
| reference | Cartographer, IMU + odometry | 0.9 / 3.5 / 2.3 cm | 0.056 / 0.141 / 0.286 | 0.3 / 2.4 / 12.8 % |
| reference | floor with true poses | – | 0.055 / 0.137 / 0.283 | 0.0 / 2.0 / 12.3 % |

Reading:
- **Maps:** writing beams at their own (interpolated) poses gives crisper maps than the per-beam EKF and than
  rigid scans: thickness 0.058 / 0.143 / 0.291 against 0.056 / 0.141 / 0.286 for Cartographer, and at L3 the
  ghost fraction is 13.3 % against 12.8 %. Map quality is at the floor of what the sensor noise allows, so the
  skew correction works and the smoothing is not the weak part.
- **Interpolation versus odometry spread: no difference** (≤0.001 m). The estimated motion over a scan is close to
  the odometry motion, so the interpolation reproduces it; its benefit would show up with poor odometry or
  slip, which this data does not contain.
- **Rigid scans are worse for the map at L1** (0.075 vs 0.058) but have lower ATE than the deskewed runs
  (12 vs 15.6 cm). The deskewed runs' ATE is dominated by a global drift that the map cannot see; I did not
  find the cause.
- **Trajectory:** ATE is 12–32 cm against 0.9–3.5 cm for Cartographer: the local result is as good, but the
  pose drifts because every scan is matched to a map made of its own earlier poses (no submap
  optimisation, no loop closure). Time is 21 ms/scan, mostly the distance-field rebuild in Python.
- **Conclusion:** the idea gives the best map of the per-beam variants, at Cartographer's level on wall
  thickness and ghost points, but still not better than Cartographer; the missing piece for trajectory accuracy is
  the submap optimisation, not the per-beam model.

## Framework: local pose update, submaps and pose graph (`beam_pg_slam.py`)

**Local pose update (per scan, ~3 ms).**
1. *Predict.* The previous scan pose plus the odometry motion over one scan period (v, ω from consecutive odometry
   poses) gives the scan-start pose. A scan whose odometry speed is below 2 cm/s and 0.02 rad/s is static: its
   beams share one pose, no deskew.
2. *Beam timing.* Beam `j` of `N` fired at `t + j/N·dt`; during matching its pose is `p + (j/N)·Δ`, with Δ the
   odometry motion over the sweep.
3. *Match.* Gauss–Newton on the scan pose only, against the older of the two active submaps (Cartographer's
   scheme: every scan is written into two overlapping submaps, each submap takes 100 scans, a new one starts every
   50). The map is a field of distance to cells that are mostly hits (3 cm grid, ±14 m, beams up to 14 m), residual = the
   distance of each beam endpoint, Huber weights, a gate at 15 cm, and a prior on the odometry prediction
   (2 cm, 0.01 rad) that holds the pose in directions the geometry does not constrain.
4. *Write.* When the next scan pose is known, the pose of each beam is interpolated between the two scan poses
   and the beams are written into both active submaps in the submap frame: the endpoint (hit), the free-space
   ray (miss), and a segment joining neighbouring endpoints so walls are continuous.

**Pose graph (every 50 scans, and at the end).**
- Variables: submap poses and scan (node) poses. Intra constraints: each node in a submap, frozen at insertion,
  weights 1e5 / 1e5 (Cartographer's values). Inter constraints: every 10th node against each finished submap within 10 m
  that does not contain it: ±0.5 m, ±6° correlative search (240 beams), Gauss–Newton refinement, accepted at a
  fit score ≥ 0.35, weights 1e4 / 1e5.
- Solve: sparse Huber least squares (the solver of `pose_graph_replay.py`), warm start from the current estimate.
  The map and the trajectory in the table are the optimised ones, and beams are re-projected with the optimised
  scan poses interpolated.

**Results** (rooms world, 140 s, same scoring as before).

| level | local matching only | + submaps and pose graph | per-beam EKF, global map | interpolated, global map | Cartographer |
|---|---|---|---|---|---|
| L1 ATE | 106 cm | **4.2 cm** | 3.5 cm | 15.6 cm | 0.9 cm |
| L1 thickness / ghost | 0.180 / 46 % | 0.059 / 0.1 % | 0.066 / 0.0 % | 0.058 / 0.1 % | 0.056 / 0.3 % |
| L2 ATE | – | 12.9 cm | 16.8 cm | 20.4 cm | 3.5 cm |
| L2 thickness / ghost | – | 0.149 / 2.4 % | 0.152 / 2.3 % | 0.143 / 2.1 % | 0.141 / 2.4 % |
| L3 ATE | – | 39.3 cm | 41.0 cm | 32.1 cm | 2.3 cm |
| L3 thickness / ghost | – | 0.302 / 16.9 % | 0.308 / 18.3 % | 0.291 / 13.3 % | 0.286 / 12.8 % |

**Does it catch up with Cartographer? Not yet.** The pose graph removes most of the drift at low noise (106 → 4.2 cm
at L1, 2 153 inter constraints, 56 optimisations) and gives a map at Cartographer's level (0.059 vs 0.056).
At L2 it is better than the other beam variants (12.9 cm) and at L3 no better than they are (39 cm, thickness
0.302 vs 0.286). Cartographer remains 5–17× better in ATE.

What the experiments showed:
- The submap code is right: with ground-truth poses written into the submaps, the same matcher gives 1.15 cm.
- The drift of the local front end depends on the submap size (no optimisation; S = 100 / 200 / 400 / 800 scans: 86 / 24 / 15 / 9 cm;
  one global map: 7 cm). The matcher is too weak when it sees only a few seconds of data, and its small per-scan
  error accumulates. Cartographer has the same structure but a much stronger matcher.
- Changes that did not help: a blurred hit-probability grid instead of the distance field (worse, 99–190 cm), a
  tighter distance gate (38 cm at 0.1 m), a stronger prior (43 cm).
- Time: the constraint search is the cost: 290–350 ms/scan in Python (700 s of correlative search per run). It is
  an offline prototype, not real time; the per-scan local update itself is 3 ms.

**Likely causes at L3, not yet tested:** the map's occupancy test (≥2 hits, ratio >0.3) and the 5 cm match
sigma are tuned to light noise; at 10 cm noise the walls are 30 cm thick and the matcher cannot place a
scan to better than a few centimetres, so the intra-submap constraints (weight 1e5, σ 3 mm) are far too
confident. Cartographer's comparable constraints carry the same weights, but its local solution is better.
Next steps in order of expected value: (1) compile the correlative search and the field rebuild, (2) match
against both active submaps and use the scan-to-submap score as a covariance for the intra constraints, (3)
retune the occupancy test and the match sigma per noise level, (4) use IMU yaw in the prior.
