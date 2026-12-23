# 2-D lidar SLAM front end: design, head-to-head with Cartographer, error analysis

> The Cartographer code named here (`carto_offline.cc`, `run_carto.py`, `tune_carto.py`, `carto.lua`) moved to
> [cartographer-dev](https://github.com/waxz/cartographer-dev) in December 2026.

Status 2026-12-17. Work folder `usage/27_slam_comparison/`. This is the current design and evaluation reference;
`SIM_REALISM.md` covers the real data set and the simulator, and `BEAM_EVENT_FRONTEND.md` and `handover.md` are the
history of the earlier Python front ends.

## Summary

- **Our front end** (`cpp_frontend/ct_frontend.cpp`, C++17, no dependencies, about 600 lines) is local odometry
  without loop closure. On held-out simulated data it reaches 0.16 / 0.67 / 1.25 / 0.81 cm first-pose ATE
  (L1 / L2 / L3 / corridor C1) at about 1 ms per scan.
- **Cartographer 2D** runs without ROS through its `MapBuilder` API (`cpp_frontend/carto_offline.cc`). It was tuned
  by its official procedure with the same budget and rules. Its best is 0.69 cm (L1, defaults + loop closure);
  over all four data sets the tuned version averages 4.79 cm, against 0.57 cm for ours.
- **Error character.** Our error is local noise with no measurable drift: the 1 s relative error is about as large
  as the ATE, the end error is small, and the frame rotation is about 0. Cartographer's local SLAM drifts (frame
  rotation up to 0.8 deg). Loop closure removes the drift but leaves 1-2 cm. In look-alike aisles, false loop
  closures move it across the aisle by metres.
- **What made the difference,** in order:
  1. per-scan motion (a begin and an end pose);
  2. a voxel map with surface statistics;
  3. line matches weighted by line quality;
  4. a beam-median spike gate;
  5. an odometry prior that is robust but stays stiff in degenerate geometry.
- **Open:**
  - real data: the Stata reader and checks are done, but both front ends still need a run on the real bag;
  - floor-plan alignment;
  - loop closure for our front end.

## 1. Rules of the comparison

1. Every framework starts at the zero pose. Ground truth is used only in evaluation: first-pose alignment, ATE, map
   metrics and figures. Exporters write sensor data only, with odometry relative to its first reading.
2. Same inputs for both: scans with per-beam timing, odometry (`odom_imu`), and IMU for Cartographer.
3. Same tuning rules: one parameter set for all data sets ("tune for a platform, not a bag", Cartographer's guide).
   It is chosen on seed 100 by the geometric mean of first-pose ATE, and scored on held-out seed 101.
4. Same scoring code (`ate_compare.ates`, `map_metrics.evaluate_map`, `analyze_run.py`).

## 2. Design, part by part against Cartographer

| part | ours | Cartographer 2D (tuned values where changed) |
|---|---|---|
| **input filter** | 5-beam median gate (drops isolated spikes); range 0.15-14 m | adaptive voxel filter; tuned: `max_length` 0.2, `min_num_points` 400 (default 0.5 / 200 keeps about 200 of 1 440 beams) |
| **motion within a scan** | state per scan = begin pose b and end pose e; beam j at b + s_j (e - b), with s_j from the beam's timestamp (CT-ICP style) | per-point time with the pose extrapolator (odometry + IMU) |
| **local map** | voxel hash, 0.1 m cells with running sums (n, sum p, sum ppᵀ), at most 40 points each, cropped at 20 m around the robot; no submaps | two active probability-grid submaps, 0.05 m; tuned: `num_range_data` 180 (default 90) |
| **data association** | the cell of the projected point plus its 5x5 neighbours: mean and covariance -> a line if ev_min < 0.5 ev_max | none: the scan is scored against interpolated grid probabilities |
| **residual** | point-to-line distance; Geman-McClure kernel, scale = 1.48 x median residual; weight lowered by the line's scatter beyond the noise (soft line quality, GICP-like) | occupancy cost (Ceres) + translation and rotation deltas from the prediction |
| **priors** | continuity b_i = e_{i-1} (1 cm, 0.17 deg); odometry on inv(b)·e (lateral sigma 2 mm); both robust (dynamic covariance scaling, Phi = 3) **only** where the scan constrains translation in both directions (translation information ratio >= 0.15) | pose extrapolator prediction; Ceres `translation_weight` 10, `rotation_weight` 40 (kept) |
| **solver** | Gauss-Newton on 6 parameters, 6x6 Cholesky, at most 12 iterations, stop at 1e-4 (about 6 used) | Ceres, 20 iterations |
| **map update** | every beam at its own pose into the voxel hash | range data into both active submaps (motion filter off here: every scan is a node) |
| **back end** | none yet | pose graph: loop closure by branch-and-bound correlative search + Ceres; tuned: search window 1 m (default 7), `huber_scale` 1 (default 10) |
| **cost per scan** | about 1 ms, one thread (registration 0.75 ms, insert 0.06, filter 0.07) | about 5.5 ms local SLAM + background constraint search; 16-76 s final optimisation per 140 s run |

### 2b. Wider comparison (design only; not run here)

| part | ours (C++) | Cartographer 2D | slam_toolbox (Karto) | KISS-ICP / Kinematic-ICP | CT-ICP | FAST-LIO2 / Point-LIO / iG-LIO (3-D LIO) | slamx (lidar_slam_2d_cuda) |
|---|---|---|---|---|---|---|---|
| motion within a scan | begin + end pose per scan from beam times | per-point time, pose extrapolator | none documented; odometry (TF) gives each scan's initial pose | constant velocity; Kinematic-ICP: wheel odometry | begin + end pose per scan | IMU back-propagation; Point-LIO: each point at its own time | not stated |
| local map | voxel hash with surface statistics, cropped at 20 m | 2 probability-grid submaps | chain of the last 10 scans (`scan_buffer_size: 10`, within `scan_buffer_maximum_scan_distance: 10.0`) | voxel hash, N points per voxel | voxel map | ikd-tree (FAST-LIO2), incremental voxel covariance (iG-LIO) | TSDF over a sliding window |
| matching | point-to-line on 5x5 voxel-block lines, Gauss-Newton | Ceres on grid occupancy (+ optional correlative search) | Karto correlative matcher: coarse ±0.349 rad in 0.0349 steps, fine 0.00349; 0.5 m window at 0.01 m, smear 0.1; minimum response 0.1 | point-to-point ICP, adaptive threshold | point-to-plane + continuity | iterated EKF (FAST-LIO2), per-point EKF (Point-LIO), GICP (iG-LIO) | TSDF alignment + fixed-lag window |
| odometry / IMU | robust odometry prior, stiff where the scan is degenerate; solution remapping in corridors | extrapolator; IMU, odometry in the pose graph | odometry as initial guess and variance penalties | Kinematic-ICP: odometry prior with unicycle constraint | constant-velocity term | tightly coupled IMU | motion priors |
| loop closure | keyframes every 0.5 m; correlative search + ICP; rejects ambiguous peaks and degenerate matches | branch-and-bound correlative search + Ceres, min score 0.55 | within 3.0 m, chain >= 10 scans, coarse response 0.35, fine 0.45, 8 m search space | none | none | none (odometry) | TSDF-verified loop closures |
| back end | dense Gauss-Newton pose graph, Cauchy on loops | sparse pose graph (Ceres), Huber | Ceres (SPARSE_NORMAL_CHOLESKY, Levenberg-Marquardt, no loss) | - | - | - | global pose graph |
| deployment | C++17 binary, no dependencies, about 1-3 ms per scan | C++, ROS or `MapBuilder` API | C++, ROS 2 only | C++ | C++ | C++, ROS | Python (+CuPy), 126 ms per scan on GPU |

slam_toolbox values are from its README and `mapper_params_online_async.yaml` (ros2 branch). It throttles scans
(`minimum_travel_distance: 0.5`, `minimum_travel_heading: 0.5`), which suits mapping rather than per-scan odometry.
FAST-LIO2 and the other 3-D LIO systems need a 3-D lidar and an IMU; they are listed for their design ideas
(voxel maps, per-point motion), not as a 2-D baseline. Not run: slam_toolbox needs ROS 2, which this machine does
not have.

## 3. Data and metrics

| set | content | why |
|---|---|---|
| L1, L2, L3 | rooms world, 140 s, range noise 2 / 5 / 10 cm; L2 and L3 add random-range outliers (2 / 5 %) and dropout (5 / 10 %); motion skew | noise robustness |
| C1 | warehouse with only the rack walls visible (`--stress corridor`), L1 noise | degenerate geometry and look-alike aisles |
| S1 | `--profile stata --clutter 120`: sensor, motion, odometry and IMU fitted to the Stata data (see `SIM_REALISM.md`) | realism |
| Stata | MIT Stata Center bag 2012-01-27-07-37-01, ground truth 2-3 cm | real data (pending) |

Metrics: first-pose-aligned ATE (the deployment view: the start pose is known, nothing else), best-rigid ATE (shape
error), frame rotation, error percentiles and end error, 1 s relative pose error (RPE, local accuracy), heading
error, wall thickness and ghost points (map sharpness against the true walls), and grid precision and recall.

## 4. Head to head (held-out seed 101)

First-pose / best-rigid ATE (cm):

| | L1 | L2 | L3 | C1 | geo-mean (first-pose) |
|---|---|---|---|---|---|
| Cartographer default, local SLAM | 5.26 / 2.64 | 17.5 / 10.7 | 29.1 / 20.2 | 7.68 / 3.81 | 12.0 |
| Cartographer tuned, local SLAM | 3.16 / 2.33 | 7.42 / 4.41 | 24.9 / 17.3 | 3.74 / 2.84 | 6.84 |
| Cartographer default + loop closure | 0.69 / 0.55 | 3.15 / 1.43 | 2.05 / 1.43 | 527 / 327 | 6.96 |
| Cartographer tuned + loop closure | 2.43 / 0.96 | 2.42 / 1.72 | 6.81 / 3.81 | 13.2 / 6.35 | 4.79 |
| **ours, local only** | **0.16 / 0.16** | **0.67 / 0.54** | **1.25 / 1.20** | **0.81 / 0.62** | **0.57** |

Tuning seed 100 gives the same picture (ours 0.17 / 0.48 / 1.29 / 0.52 cm; tuned Cartographer + loop closure
1.65 / 2.40 / 5.31 / 13.7 cm).

More detail, from the per-run reports (`analyze_run.py`, seed 101):

| set | run | error p50 / p95 / end (cm) | 1 s RPE mean (cm, deg) | heading RMS (deg) | wall thickness, ghost | grid precision |
|---|---|---|---|---|---|---|
| L1 | ours | 0.13 / 0.31 / 0.11 | 0.19, 0.015 | 0.014 | 0.054, 0.0 % | 1.000 |
| L1 | Carto default + loop | 0.50 / 1.23 / 1.23 | 0.32, 0.022 | 0.093 | 0.055, 0.0 % | 1.000 |
| L2 | ours | 0.52 / 1.17 / 0.85 | 0.35, 0.022 | 0.039 | 0.140, 2.0 % | 0.939 |
| L2 | Carto tuned + loop | 1.76 / 4.56 / 3.16 | 0.52, 0.044 | 0.107 | 0.141, 2.0 % | 0.925 |
| L3 | ours | 1.02 / 2.16 / 0.67 | 0.66, 0.044 | 0.069 | 0.284, 12.3 % | 0.794 |
| L3 | Carto default + loop | 1.83 / 3.51 / 4.22 | 0.76, 0.086 | 0.145 | 0.286, 12.5 % | 0.782 |
| L3 | Carto tuned, local | 19.3 / 47.4 / 14.7 | 1.39, 0.136 | 1.012 | 0.378, 36.0 % | 0.401 |
| C1 | ours | 0.42 / 1.86 / 0.57 | 0.37, 0.018 | 0.074 | 0.051, 0.0 % | 1.000 |
| C1 | Carto tuned + loop | 11.5 / 18.4 / 10.5 | 0.44, 0.059 | 0.232 | 0.065, 0.9 % | 0.462 |
| C1 | Carto default + loop | 440 / 892 / 416 | 4.61, 0.852 | 5.37 | 0.433, 73.4 % | 0.234 |

Floors with true poses: wall thickness 0.055 / 0.137 / 0.283 m and ghost 0 / 2.0 / 12.3 % (L1 / L2 / L3). Ours
reaches them on every set; the map sharpness at L2 and L3 is limited by the sensor noise, not the poses.

Figures: `<data>/compare_<set>/compare_<set>.png` (grid maps side by side, position and heading error over time on
shared axes) and one `report.png` per run.

**Stata-profile simulation (S1), first-pose / best-rigid ATE (cm):** seed 100: ours 0.51 / 0.38; Cartographer default
local 19.2 / 6.6, + loop closure 3.23 / 1.53; tuned local 12.8 / 5.2, + loop closure 10.6 / 3.9. Seed 101: ours
0.39 / 0.35; Cartographer default local 10.7 / 3.7, + loop closure 2.27 / 0.95; tuned local 3.73 / 2.52, + loop
closure 6.27 / 1.93. The profile does not reproduce the real-data result (section 5c).

## 5. Error analysis

### 5.1 Where our remaining error comes from

- **No drift.** The 1 s relative error (0.19 / 0.35 / 0.66 cm) is of the order of the ATE, the end error is as small
  as the median, and the frame rotation is under 0.02 deg. The error is local registration noise; nothing builds
  up over 140 s.
- **It scales with range noise.** L1 -> L3 is a 5x increase in noise (2 -> 10 cm) and gives an 8x increase in ATE
  (0.16 -> 1.25 cm). L3 also has 5 % outliers and 10 % dropout. Map sharpness reaches the true-pose floor at every
  level, so pose error is no longer what limits the map.
- **Direction.** Along-track and cross-track errors are balanced (along-track share of the squared error 0.45-0.68).
  In the corridor (C1) the median is 0.42 cm, but the p95 is 1.86 cm: short bursts where the scan constrains
  position along the aisle poorly. The degeneracy gate keeps the odometry prior stiff there, which bounds them.
- **Ablations** (first-pose ATE in cm; seed 101 unless marked s100):

  | variant | L1 | L2 | L3 |
  |---|---|---|---|
  | default | 0.16 | 0.67 | 1.25 |
  | no per-scan motion (rigid scan) | 25.8 | 12.9 | 11.2 |
  | no odometry prior | 0.28 (s100) | - | 1.87 (s100) |
  | wheel-only odometry (no gyro) | 0.18 (s100) | - | 7.84 (s100) |
  | hard line test, planar 0.3 instead of soft weights | 0.21 | 1.92 | 12.6 |

  Per-scan motion matters most. The gyro matters only at L3, where the scans are weakest.

### 5.2 Where Cartographer's error comes from

- **Local SLAM drifts.** The frame rotation reaches 0.25 deg (L2) and 0.8 deg (L3) for the tuned local SLAM, and
  the end error reaches 15 cm (L3). Its 1 s relative error is 2-3x ours (0.57-1.39 cm), so per-scan matching against a
  probability grid is less precise as well.
- **Loop closure removes the drift but not the local noise.** With loop closure the error stays at 1-2 cm (p50)
  with p95 up to 4-6 cm; the 1 s error barely changes.
- **False loop closures in look-alike aisles.** Default Cartographer on C1 ends 4-9 m off, and 75 % of the squared
  error is cross-track: aisles are matched to the neighbouring aisle. Tuning (1 m search window, Huber 1) cuts this
  to 13 cm, but cross-track still dominates (77 %), and it costs accuracy on L1 and L3. One parameter set cannot
  serve both.
- **Heading spike at the end.** In most Cartographer runs, local and loop-closure alike, the heading error peaks at
  2.5-4.5 deg in the last second (visible at 140 s in the comparison figures). It does not move the ATE much, but
  it is an artefact of the trajectory's last pose(s), not of the matching.

### 5.3 Bottlenecks found and fixed (history, seed 100, first-pose ATE in cm)

| step | L1 | L2 | L3 | what was wrong |
|---|---|---|---|---|
| Python beam pipeline (`beam_pg2`) + pose graph | 6.74 | - | - | k-NN lines on stacked points: the map pulled heading 0.27 deg in the first second while standing still |
| + voxel-averaged map (still Python) | 2.40 | - | - | fixed the stacking |
| C++ front end, first version (3x3 block, planar 0.1) | 0.19 | 71 | 170 | the line test rejected every patch at 5-10 cm noise |
| 5x5 block, planar 0.5 | 0.22 | 3.62 | 1.19 | the loose test accepted corners and outlier-polluted patches |
| + stop tolerance 1e-4 | 0.22 | 3.59 | 1.20 | 12 iterations every scan -> about 6 (35 % faster) |
| + soft line-quality weight | 0.17 | 0.51 | 1.47 | weighting instead of accept/reject |
| + median spike gate | **0.17** | **0.48** | **1.29** | random-range returns polluted the voxel statistics |
| + gated robust priors | 0.17 | 0.48 | 1.29 | no change on clean runs; recovery from wrong predictions (5.4) |

Rejected on the way: a noise-scaled line test (good at L2, broke L3); median smoothing (L2 0.54 but L3 3.1); a
trust-region step cap (no effect).

Cartographer tuning (`cpp_frontend/tune_carto.py`): coordinate descent over the guide's parameter groups, one group
at a time.

- **local:** submap size, Ceres weights, adaptive voxel filter, voxel size, max range, grid resolution, online
  correlative matching, hit/miss probability;
- **global:** loop-closure min score, search window, odometry rotation weight, Huber scale, optimisation interval.

Kept: the five settings in section 8. Seed 100 geometric mean: local 11.5 -> 7.06 cm; with loop closure
11.2 -> 4.12 cm.

### 5.4 Robustness: does ICP run away? (basin test, `--perturb 50`)

Every 50th scan is re-registered from a perturbed start (5-50 cm, 2-10 deg), without changing the estimate. Two
cases: a wrong initial guess with correct priors, and a wrong prior (a wrong prediction, such as a slip). Counts are
out of 477 trials.

| | wrong guess: ends > 10 cm / 2 deg off | wrong prior: back within 1 cm |
|---|---|---|
| L1, stiff priors -> gated robust | 2 -> 4 | 106 -> **392** |
| L3 | 0 -> 1 | 0 -> **335** |
| C1 | 27 -> 35 (ungated robust: 52) | 43 -> **135** (ungated: 318) |

The optimiser does not run away when the priors are right: it returns from 0.3 m / 10 deg. The risk was the opposite:
a stiff continuity prior held a wrong prediction. Robust priors fix that, but in a corridor releasing the prior lets
matches slide along the axis. Hence the gate: half the corridor scans have a translation information ratio below
0.1, rooms scans are above 0.17. The basin itself is limited by the association range (5x5 voxels, ±0.25 m). Starts
0.5 m or 10 deg off need a coarse correlative search first, as Cartographer does.

### 5.5 Runtime

Ours: 0.9-1.0 ms per scan on one thread. Registration is 0.75 ms: about 6 Gauss-Newton iterations over about
1 300 beams, with each voxel block's line cached for the scan. Insert is 0.06 ms, the median filter 0.07 ms.
Cartographer: 5.5 ms per scan in local SLAM, plus background constraint search on 4 threads, plus a final
optimisation of 16-76 s per 140 s run.

## 5c. Real data: Stata bag 2012-01-27-07-37-01 (`eval_real.py`)

Ground truth covers 0-112 s (segment 1) and 302-390 s (segment 2). Each segment is aligned at its own first pose.
"Carried" keeps the alignment from segment 1, so it measures the drift accumulated over the 190 s without ground
truth. First-pose ATE in cm:

| | segment 1 | segment 2 | carried to segment 2 | 1 s error |
|---|---|---|---|---|
| ours, local (front end as on simulation) | 9.0 | 33.6 (end 64) | 27 | 1.03 cm |
| ours, local + solution remapping (0.05) | 9.0 | 16.4 | 21 | 0.97 cm |
| ours + loop closure | 8.4 | 20.7 | 11 | 0.98 cm |
| Cartographer default, local | 29.5 | 11.2 | 63 | 0.85 cm |
| Cartographer default + loop closure | **6.6** | **6.2** | 8 | 0.79 cm |
| Cartographer tuned + loop closure | 5.9 | 13.1 | **7** | 0.79 cm |

Findings:

- **All six estimates share a 10 cm error and a 1-1.5 deg heading bump about 20 s into segment 1.** They agree with
  each other and disagree with the ground truth, so the error is in the ground truth (stated 2-3 cm, made by
  aligning scans to the plan every 4 s). Differences below about 10 cm are not meaningful on this bag.
- **Our failure is the ICP drifting along a featureless corridor.** At 316-324 s the ground truth, the odometry and
  Cartographer agree on 4.06-4.12 m travelled; we travel 4.31 m. The scan's translation information ratio there is
  0.009. The scan constrains motion along the corridor only weakly, and on real data that weak information is
  biased: likely doors, glass and mixed pixels. It wins over the odometry prior across many scans. The robust priors
  never engage (the residuals stay small), and range does not help (20-30 m made it worse).
- **Solution remapping** (Zhang et al., ICRA 2016): when the scan's translation information ratio is below 0.05, its
  information along the weak direction is removed, so odometry alone decides there. Segment 2 improves from 33.6 to
  16.4 cm. On simulation the weak direction is unbiased, so remapping costs a little in the corridor (C1 0.52 ->
  0.71 cm at 0.05, 2.2 cm at 0.1). This is a sim-to-real gap the Stata profile does not reproduce. The threshold was
  chosen on this bag and must be confirmed on a second one.
- **Loop closure** halves the carried drift (21 -> 11 cm), close to Cartographer's 7-8 cm. It does not fix the
  corridor error inside segment 2: 163 loops accepted, 20 rejected as degenerate, 14 for low score. On simulation,
  where the front end has no drift, loop closure slightly adds noise (L1 0.17 -> 0.27 cm). The loop and odometry
  edge weights are fixed values; they should come from the match information.
- **Sanitizers:** `cmake -DCT_ENABLE_ASAN=ON` (as in fastmq) builds with AddressSanitizer and UBSan. They found one
  issue, a left shift of a negative value in the voxel key (undefined in C++17), which is now fixed. All modes
  (plain, `--loop`, `--perturb`) on all data sets (L1, L3, C1, S1, Stata) are clean, with no leaks.

## 5d. Why ICP drifts in the real corridor, and what fixes it

**Filters are not the cause.** On the Stata bag the beam-median gate drops 0.4 % of beams (over 90 % of them at depth
edges), and the 14 m range cut drops 1 % (3.9 % in the corridor). A 20-30 m range made the corridor worse.

**The local matching lost the along-corridor information.** With a reference map from ground-truth poses
(0.25 m neighbourhoods), the corridor scans at 316-324 s carry along-corridor information at 0.37 of the
across-corridor amount (doors, alcoves). Our front end measured 0.009. The soft line-quality weight pushes patches
that mix a wall with a door jamb towards zero, and patches that are not lines (corners) were skipped. Those are
exactly the features that fix position along a corridor. Turning the soft weight off gave segment 2 8.5 cm (and
segment 1 26 cm).

**GICP / NDT-style residual (`--gicp 1`):** every voxel block contributes its covariance (regularised by the robust
scale) as the metric. A line block acts as point-to-line; a corner or jamb constrains both directions.

| real Stata, first-pose ATE (cm) | segment 1 | segment 2 | carried | 1 s error |
|---|---|---|---|---|
| point-to-line + remap 0.05 (current default) | 9.0 | 16.4 | 21 | 0.97 cm |
| GICP, no remap | 9.9 | **10.4** | 16 | **0.91 / 0.97 cm** |
| GICP + remap 0.05 | 9.9 | 32.0 | 23 | 0.91 cm |
| hybrid (`--gicp 2`: lines point-to-line, covariance only for corners) | 11.4 | 15.4 | 23 | 1.16 cm |
| GICP + loop closure | 11.3 | 10.4 | 14 | 0.92 cm |
| Cartographer default, local / + loop closure | 29.5 / 6.6 | 11.2 / 6.2 | 63 / 8 | 0.85 / 0.79 cm |

With GICP the remap hurts: the information it removes is no longer biased, which confirms the remap was only a
patch. On simulation GICP costs at high noise (seed 100 / 101: L1 0.19 / 0.19, L2 0.68 / 0.67, L3 3.43 / 4.05,
C1 0.74 / 1.20, S1 0.79 / 0.29 cm), because corner covariances are noisy at 10 cm range noise. The hybrid is worse
than both. Not yet decided: GICP for real data versus point-to-line for the noisy simulated levels. A noise-adaptive
choice is the obvious next step.

**Is ICP less stable or accurate than Cartographer's Ceres matcher? (`cpp_frontend/matcher_bench.cc`)** This is a
matcher-only test. Both matchers get the same scans (deskewed with ground truth), the same reference map (60
preceding scans at ground-truth poses, a probability grid for Cartographer and a voxel map for ours) and the same
perturbed starts. Cartographer's matchers are the library's own (`CeresScanMatcher2D`,
`RealTimeCorrelativeScanMatcher2D`, default options). Median error (cm) and failures (> 5 cm or > 1 deg):

| | perfect start | 5 cm / 1 deg | 10 cm / 2 deg | 20 cm / 5 deg | 50 cm / 10 deg |
|---|---|---|---|---|---|
| real: Carto Ceres (default prior) | 0.22 | 3.96 | 9.61, 100 % fail | 19.9, 100 % | 50, 100 % |
| real: Carto Ceres, no prior | 0.65 | 0.65 | 0.67, 2 % | 11.8, 72 % | 100 % |
| real: Carto correlative + Ceres | 0.19 | 1.36 | 1.29 | 8.2, 81 % | 100 % |
| real: ours point-to-line | 0.94 | 0.94 | 0.93, 1 % | 0.94, 1 % | 1.21, 19 % |
| real: ours GICP | 0.71 | 0.71 | 0.71 | **0.71, 0 %** | **0.79, 6 %** |
| sim L3: Carto Ceres, no prior | 3.16 | 5.66, 61 % | 100 % | 100 % | 100 % |
| sim L3: ours point-to-line | 0.49 | 0.48 | 0.49 | 0.48 | 0.49, 0 % |

- **ICP is more stable.** Our matchers converge from 20 cm / 5 deg on every data set, and GICP from 50 cm / 10 deg
  on real data. Cartographer's Ceres matcher converges from about 10 cm / 2 deg (a gradient on a 5 cm probability
  grid). Its correlative pre-search window is 0.1 m.
- **With the default prior, Ceres stays where it starts** (a 5 cm start error leaves 4-5 cm). Its local SLAM accuracy
  rests on the odometry+IMU prediction being good.
- **Pure matching accuracy is close on real data** (Ceres without prior 0.65 cm, GICP 0.71, point-to-line 0.94). On
  simulation ours is 3-10x better, and at high noise Ceres fails (3.2 cm at a perfect start on L3). The real numbers
  are floored by the reference map (2-3 cm ground truth).
- **The matcher is not what loses the real run.** Cartographer's small real-data advantage (1 s error 0.8 vs 1.0 cm)
  comes from the rest of its pipeline: a probability grid that blends many scans and free space, and an IMU-driven
  prediction.
- **Cost:** Ceres 0.3-0.7 ms on about 200 filtered points; ours 2-12 ms here, because this benchmark rebuilds the
  voxel map and its line cache for every test. In the front end it is about 1 ms per scan.

**Data in the bag we do not use yet:**

- Tilting laser (`/tilt_scan`, 380 beams, ±47.5 deg in front, with intensities): a 3-D view of walls above the
  furniture, door frames and ceiling.
- Stereo cameras (`/wide_stereo`, 640x480 Bayer, 29 Hz): visual features on corridor walls, where a 2-D lidar sees
  only parallel lines.
- Wheel slip signals (`/base_odometry/state`: drive constraint and longitudinal slip errors): down-weight odometry
  during slip.
- The base laser has no intensities. The PR2 EKF publishes zero covariances.

**Feature extraction (feasibility, `features.py` in the scratch scripts).** Two detectors in the style of FALKO and
FLIRT: depth-edge endpoints (near side of a jump > 0.3 m) and corners (two straight ±6-beam fits at > 35 deg). In
the failing corridor there are 20 keypoints per scan (p10 13). 46 % of them are found again within 5 cm after 1 s
(ground-truth poses), which gives 10 repeated matches per scan (p10 6). Six point matches fix a 2-D pose
completely, along the corridor included, so feature constraints are feasible there.

- **What they add beyond GICP:** GICP already uses the same corners and jambs through block covariances. Explicit
  keypoints add a wider basin (a feature match can be found far from the start) and descriptor-based place
  recognition for loop closure (FLIRT / FALKO-style descriptors), which is more robust to look-alike aisles than
  raw scan matching.
- **Image-style features on scans** (ORB / SIFT on a bird's-eye or range image of a single 2-D scan) have little to
  work with: about 1 000 points on thin curves. Learned 2-D lidar descriptors would need training data, which the
  simulator could supply once its scenes are realistic.

## 5e. Noise-adaptive matching and information-weighted points (new default)

Two additions, both on by default since 2026-12-17:

- **Noise-adaptive residual (`--gicp 3`).** The range noise is measured from each scan itself: on smooth surfaces
  r_j - (r_{j-1} + r_{j+1}) / 2 has spread sigma·√1.5. The robust (MAD) value is smoothed over scans. It recovers the
  simulator's sigma exactly (2.0 / 5.1 / 10.5 cm at L1 / L2 / L3) and gives 3.6 mm on the Stata bag. Below 4 cm the
  GICP residual is used, above it point-to-line. The first version keyed on the matching residual's scale; that
  never switched, because the GICP residual is measured differently.
- **Information-weighted points (`--info-boost 0.3`).** Each Gauss-Newton iteration finds the scan's weak
  translation direction v (smallest eigenvector of the summed match information). Every match is then weighted by
  1 + beta·a_i, where a_i is the share of its information along v. beta = min(20, tau·lambda_max / lambda_min - 1)
  is zero for well-constrained scans and grows in corridors. Door jambs, corridor ends and corners are no longer
  outvoted by hundreds of wall points. The degeneracy analysis (gates, remap) uses the unweighted information.
  The corridor remap (`--degen-remap`) is now off by default.

First-pose ATE (cm); simulation as seed 100 / seed 101; real as segment 1 / segment 2 / carried:

| | real | L1 | L2 | L3 | C1 | S1 |
|---|---|---|---|---|---|---|
| point-to-line + remap 0.05 (previous default) | 9.0 / 16.4 / 21 | 0.17 / 0.16 | 0.48 / 0.67 | 1.29 / 1.25 | 0.71 / 0.94 | 0.51 / 0.60 |
| point-to-line + info weighting 0.3 | 9.0 / 22.4 / 28 | 0.17 / 0.16 | 0.48 / 0.64 | 1.29 / 1.24 | 0.50 / 0.67 | 0.57 / 0.38 |
| GICP everywhere | 9.9 / 10.4 / 16 | 0.19 / 0.19 | 0.68 / 0.67 | 3.43 / 4.05 | 1.01 / 1.39 | 0.79 / 0.29 |
| auto | 9.9 / 10.4 / 16 | 0.19 / 0.19 | 0.48 / 0.67 | 1.29 / 1.25 | 1.01 / 1.39 | 0.79 / 0.29 |
| **auto + info weighting 0.3 (default)** | **9.7 / 11.2 / 15** | 0.19 / 0.19 | 0.48 / 0.64 | 1.29 / 1.24 | 0.65 / 0.77 | 0.79 / 0.25 |
| default + loop closure | 11.9 / **6.4** / 14 | | | | | |
| Cartographer default + loop closure | 6.6 / 6.2 / 8 | | | | | |

- The noise switch removes GICP's cost at high noise (L3 back to 1.29 / 1.24).
- Information weighting removes GICP's cost in the simulated corridor (C1 1.01 / 1.39 -> 0.65 / 0.77).
- With loop closure, real segment 2 is on par with Cartographer (6.4 vs 6.2 cm).
- **Still behind on real data:** segment 1 with loop closure (11.9 vs 6.6 cm) and the carried drift (14 vs 8 cm).
  Loop closure worsens segment 1 (9.7 -> 11.9). The loop and odometry edge weights are fixed numbers; they should
  come from the match information, and that is the next step.
- Sanitizers: the restructured loop is clean (L3, C1, Stata x default, `--loop`, point-to-line, `--perturb`).

## 5f. Error budget on the real bag: where the error actually comes from

Goal: find the generic cause, not tune for corridors. Each stage is measured against ground truth at its own boundary
on the Stata bag. Ground truth is used only in these diagnostics, never in the estimate. Tools:

- `--oracle-gt / --oracle-out`: a **shadow tracker** with the same registration, priors and odometry, but a map built
  from ground-truth poses;
- `--dump-graph`: every keyframe and graph edge, scored against ground truth;
- scratch scripts `budget_sensor_odom.py`, `features.py`, `dataloss.py`.

| stage | finding | share of the error |
|---|---|---|
| sensor noise | 3.6 mm (scan estimate); 4-14 mm by range | small |
| timing / deskew | stamp = first beam confirmed (4.04 mm fit, last-beam 6.05, +10 ms 6.33); no deskew fits as well (4.02): the 18 ms sweep barely matters | negligible |
| odometry (wheel, PR2 EKF) | per scan about honest for our prior (NEES 4.0, honest 3). Over 1 s: 0.8 cm and 0.16-0.31 deg random, plus a **gyro bias the PR2 EKF never removes** (-0.143 deg/s = the -0.0025 rad/s seen at standstill) | see below |
| IMU | bias -0.0026 rad/s, scale +0.12 %, noise 0.014 rad/s moving | correctable |
| local matching | 1 s relative error 0.9 cm / 0.12 deg, identical with a perfect map, likely ground-truth jitter | not the bottleneck |
| **local mapping** | shadow tracker (perfect map): segment 1 **1.9** cm vs ours **9.7** cm | **dominant in segment 1** |
| degeneracy | segment 2: even the perfect-map shadow drifts to 15.7 cm (end 31.6). The scan does not observe motion along the corridor, and the remaining error is whatever the prior carries there | dominant in segment 2 |
| loop edges | median error 5.1 cm, p95 11 cm against an assigned 2 cm: **NEES 13**, about 4.5x overconfident. The matched clouds are themselves assembled from uncorrected front-end poses | hurts segment 1 |
| odometry edges | median 0.87 cm, NEES 2.2: honest | fine |

Hypotheses tested and **rejected** (kept here so they are not tried again):

- *Gyro bias is the corridor drift.* Online calibration (`--odom-calib`) estimates the bias correctly
  (+0.0031 rad/s against -0.0026 to cancel) but changes the errors by under 0.3 cm, shadow tracker included.
- *Ground truth has a 2 % scale error.* All path lengths came out about 2 % shorter than ground truth's. But
  similarity fits give scales of 0.995-1.003. The apparent shortfall was ground truth's 3.5 mm jitter inflating its
  own path length.
- *Down-weight uncertain scans in the map* (`--map-weight 0.3`). Segment 2 got worse (11.2 -> 17.4 cm): the
  corridor scans also need the corridor map they would write.

Back end (segment 1 / segment 2, first-pose / rigid, cm):

| | segment 1 | segment 2 | carried |
|---|---|---|---|
| front end only | 9.7 / 7.4 | 11.2 / 3.6 | 15 |
| loop closure (2 cm, 0.3 deg loop sigmas) | 11.9 / 5.6 | 6.4 / 4.5 | 14 |
| + honest loop sigmas (4.2 cm, 0.6 deg) | 10.5 / 5.6 | 7.1 / 4.4 | 12 |
| + loop clouds from optimised poses (`--global-clouds`) | 17.1 / **4.8** | **6.0** / 4.1 (end 10.6) | 20 |
| Cartographer + loop closure | 6.6 / 4.3 | 6.2 / 2.8 | 8 |

Loop closure improves the shape (rigid) of segment 1 but worsens its first-pose error. The graph bends the start of
the trajectory, and the first-pose alignment amplifies any heading change there.

**Conclusion: one generic cause.** Uncertainty is not carried with what it affects. Scans are written into the map,
and loop constraints into the graph, as if certain, and nothing is ever undone:

- the map is a one-way fusion of scans at their estimated poses;
- loop matches use clouds assembled from uncorrected front-end poses;
- loop edges claim 2 cm when they are good to about 5 cm.

Cartographer's local SLAM is worse than ours (29.5 cm on segment 1). Its back end is what wins: submaps whose
poses the graph keeps re-optimising, so the global map is re-rendered from corrected submap poses. That is a regret
mechanism at submap level.

**Next (in this order):**

1. **Regret in the map:** replace the one-way voxel map by keyframes that keep their own points. The local map is
   re-rendered from the current pose estimates of the last keyframes, so a later correction undoes a corrupted
   write. This needs a source of corrected poses:
   - *fixed-lag smoothing:* re-optimise the last N keyframes jointly against each other before they freeze;
   - *the pose graph:* after every optimisation.
2. **Honest uncertainty everywhere:**
   - loop and odometry edge information from the match Hessians, calibrated by NEES (2.2 and 13 measured here);
   - insertion and matching that use the map's own uncertainty (points from uncertain poses count less in the
     match, not in the write).
3. **Gauge at the start:** keep the first keyframes fixed or strongly anchored so loop corrections do not rotate
   the start.
4. Confirm on the second Stata bag (17.5 GB, ground truth for almost the whole run) before any default changes.

## 5g. Keyframe / submap map with regret (`--kfmap`, `cpp_frontend/ct_kfmap.hpp`)

Replaces the one-way voxel map (opt-in; the default is unchanged until a second real bag confirms it):

- **keyframes** (every 0.25 m / 5 deg / 0.5 s, or 0.1 m / 0.25 s with `--kf-dist`) keep their deskewed points in
  their own frame, their pose estimate and their registration information;
- **adaptive submaps:** a new submap starts after 6 m or 60 keyframes, or when the scans' degeneracy state changes
  (three keyframes in a row on the other side of a translation information ratio of 0.15), so a degenerate stretch
  becomes its own piece;
- **rendering:** the local map is rendered from the keyframes of the last `--render-submaps` submaps at their
  *current* poses, optionally weighted by each keyframe's pose uncertainty relative to the newest one
  (`--kf-unc`: weight 1 / (1 + U_rel / s²));
- **regret:** after each keyframe, a window of keyframes is re-registered leave-one-out, re-solved jointly with the
  front end's relative motions, and the map is re-rendered (`--kf-win`, 1 = off).

Real Stata bag (first-pose / rigid cm; carried = drift over the 190 s without ground truth):

| | segment 1 | segment 2 | carried | 1 s error |
|---|---|---|---|---|
| voxel map (default) | 9.7 / 7.4 | 11.2 / 3.6 | 15 | 0.91 |
| keyframes, 2 submaps, no window refinement | 10.9 / **4.2** | **4.8 / 3.2** | 16 | **0.85** |
| + window refinement (8 / 16 keyframes) | 10.3 / 7.2, 21.3 / 15.6 | 13.7 / 3.7, 26.7 / 14.4 | 76, 61 | 1.06, 2.69 |
| 0.1 m keyframes, 4 submaps | 10.5 / 4.2 | 8.8 / 3.3 | 46 | |
| + uncertainty-weighted rendering 0.05 | 10.7 / 4.1 | 9.7 / 3.4 | 48 | |
| keyframes + loop closure | 15.0 / 4.0 | 8.3 / 3.4 | 18 | |
| Cartographer local / + loop closure | 29.5 / 9.2, 6.6 / 4.3 | 11.2 / 4.0, 6.2 / 2.8 | 63 / 8 | 0.85 / 0.79 |

Simulation (first-pose cm, seed 100 / seed 101):

| | L1 | L2 | L3 | C1 | S1 |
|---|---|---|---|---|---|
| voxel map (default) | 0.19 / 0.19 | 0.48 / 0.64 | 1.29 / 1.24 | 0.65 / 0.77 | 0.79 / 0.25 |
| keyframes, 2 submaps | 0.25 / 0.22 | 0.46 / 0.43 | 2.34 / 1.82 | 1.09 / 1.85 | 0.17 / 0.41 |
| 0.1 m keyframes, 4 submaps | 0.20 / 0.20 | 0.35 / 0.37 | 1.11 / 1.02 | 0.74 / 0.95 | 0.13 / 0.27 |
| + uncertainty-weighted rendering 0.05 | 0.20 / 0.20 | 0.37 / 0.39 | **1.10 / 0.96** | 0.73 / 0.94 | **0.13 / 0.30** |

What this shows:

1. **The representation is what helps.**
   - The shape error of real segment 1 drops from 7.4 cm to 4.0-4.4 cm with every keyframe variant, on par with
     Cartographer + loop closure (4.3).
   - The 1 s error reaches Cartographer's (0.85 cm).
   - On simulation, dense keyframes with 4 submaps beat the voxel map on L2, L3 and S1, and are slightly behind on
     C1.
2. **Window refinement (leave-one-out) is wrong as built.** It adds no new information: each keyframe is matched
   against neighbours from the same moment, carrying the same errors. Every refinement also moves the "fixed"
   anchor a little, and these moves accumulate as a random walk (carried drift 15 -> 76 cm). Regret needs a source
   of genuinely new information: a later view of the same place (loop closure, Cartographer's submap optimisation),
   not re-solving the same window.
3. **Memory against corruption.** More map memory (more submaps, denser keyframes) helps simulation, where errors
   are random. On real data it seemed to hurt the carried drift (16 -> 46 cm). Uncertainty-weighted rendering keeps
   the simulation gains but does not change the real carried drift. So the memory-corruption explanation is not
   confirmed there.
4. **One bag cannot rank these variants.** Apart from the shape error, single-segment numbers on this bag move by
   5-40 cm between near-identical settings. The ground truth is good to 2-3 cm and shares a 10 cm error with every
   method. The second bag (2012-04-06-11-15-29, ground truth for almost all of its 11 min) is needed to choose. Its
   download was refused by Google Drive (download quota on large shared files). It needs a retry later, or a
   browser download into `/mnt/disk-1/datasets/stata/bags/`.

**Next for regret: the global level, as Cartographer does it.**

- Make the submaps the nodes of the pose graph: keyframe -> submap edges from the front end, submap <-> keyframe
  loop edges with honest information.
- After every optimisation, re-render the local map from the corrected keyframe poses (via their submaps).
- Anchor the first submap so the start is not bent.

That is the regret mechanism with a real information source.

## 5h. Submaps as pose-graph nodes: global regret (`--kf-graph`, preset `--slam`)

Cartographer's design inside our keyframe map (`ct_kfmap.hpp`):

- **nodes:** all keyframes; each submap is represented by its first keyframe (its origin);
- **intra-submap edges:** keyframe -> its submap origin and -> the previous submap origin (it was matched against
  both). From the front end's relative poses, sigma 5 mm + 5 mm/m, 0.06 deg + 0.06 deg/m;
- **loop edges:** the current keyframe and the 4 before it, matched against an old submap rendered rigidly in its
  origin frame. Coarse-to-fine correlative search, then GICP. Verification: score >= 0.55, unique peak (second
  < 0.9 x best), translation information ratio >= 0.1, inliers >= 0.5, search/ICP agreement. Honest sigmas
  (4 cm, 0.6 deg, from the measured NEES) and a Cauchy kernel;
- **solver:** sparse Gauss-Newton, block-Jacobi preconditioned conjugate gradient, first keyframe anchored (gauge);
- **regret:** after an optimisation every keyframe takes its corrected pose, the local map is re-rendered from it,
  and the tracker's state takes the newest keyframe's correction. The front end continues in the corrected frame.

`--slam` = keyframes every 0.1 m / 0.25 s, 4 rendered submaps, uncertainty-weighted rendering (0.05), submap
graph, no window refinement.

| real Stata (cm, first-pose / rigid) | segment 1 | segment 2 (end) | carried |
|---|---|---|---|
| keyframe map, 2 submaps | 10.9 / 4.2 | 4.8 / 3.2 (10.5) | 16 |
| + submap pose graph | **8.4** / 4.6 | 6.4 / 3.1 (**4.0**) | **9** |
| keyframe map, 4 submaps + uncertainty rendering | 10.7 / 4.1 | 9.7 / 3.4 (25.6) | 48 |
| + submap pose graph (`--slam`) | **8.5** / 4.6 | **5.2** / 3.1 (**3.8**) | **9** |
| Cartographer + loop closure | 6.6 / 4.3 | 6.2 / 2.8 (5.7) | 8 |

- The graph makes very different local settings converge to the same answer (carried 16 and 48 -> 9 and 9).
- With the first submap anchored, loop closure no longer bends the start: segment 1 improves (10.7 -> 8.5).
- Loops: 263 accepted of 733 candidates. Rejected: 302 for low score, 30 ambiguous (look-alike places), 138
  degenerate.

Simulation (seed 100 / seed 101): L1 0.22 / 0.26, L2 0.38 / 0.37, L3 1.49 / 1.29, C1 0.75 / 1.16, S1 0.13 / 0.30 cm.
Against the front end alone: better on L2 and S1, slightly worse where the front end has no drift (L1, L3, C1). There
the loop edges only add their own centimetre-level noise.

## 7b. Modular pipeline: swap stages between frameworks (`slam_modules.hpp`, `slam_modular.cc`)

Purpose: attribute differences to stages, not to whole frameworks. One pipeline; each stage is a module behind a
common interface; every module sees the same data and the same keyframe map.

| interface | job | modules now |
|---|---|---|
| `IOdometry` | relative motion prior for a scan interval | `data` (the bag's odometry), `none` (constant velocity) |
| `IScanMatcher` | pose of a scan against the local map from a prediction; reports the translation information ratio of its result, computed the same way for every matcher | `ours` (continuous-time GICP / point-to-line with priors), `carto_ceres` (Cartographer's `CeresScanMatcher2D`), `carto_csm_ceres` (its `RealTimeCorrelativeScanMatcher2D`, then Ceres) |
| map | keyframes, adaptive submaps, submap pose graph (`KeyframeMap`). It renders the representation the matcher needs: our voxel statistics, or Cartographer's probability grid (rebuilt when keyframe poses change or the window moves, else inserted incrementally) | `KeyframeMap` |

Adding a framework means implementing one class and registering it in `slam_modular.cc`. Candidates:

- a KISS-ICP point-to-point matcher;
- slam_toolbox's Karto correlative matcher;
- an NDT matcher;
- another back end (Cartographer's `PoseGraph2D`, g2o / GTSAM).

`carto_api.hpp` declares the exported Cartographer 1.0 classes whose headers the conda package does not install.

**First swap experiment (real Stata bag; same map and pose graph; cm):**

| matcher + odometry | segment 1 | segment 2 (end) | carried | 1 s error |
|---|---|---|---|---|
| ours + data (= `ct_frontend --slam` 8.5 / 5.2) | 8.3 / 4.7 | 6.6 / 3.1 (2.9) | 10 | 0.89 |
| carto_ceres + data | 11.1 / 4.0 | 13.9 / 2.7 (25.7) | 13 | 0.79 |
| carto_csm_ceres + data | 8.4 / 4.3 | 10.4 / 2.9 (19.1) | 9 | **0.77** |
| any matcher + none (no odometry) | metres | metres | metres | |
| Cartographer, its own pipeline | 6.6 / 4.3 | 6.2 / 2.8 (5.7) | 8 | 0.79 |

Attribution:

- **Local precision comes from Cartographer's matcher.** Inside our map and graph it reaches Cartographer's own 1 s
  error (0.77-0.79 cm against 0.89). Cartographer's map and back end are not what give it that edge.
- **Corridor robustness comes from ours.** With Cartographer's matcher, segment 2 ends 19-26 cm off; with ours,
  3-4 cm (GICP corners and information weighting).
- **This robot needs odometry.** Without it every combination fails. Our matcher loses track after 520 scans with
  constant-velocity prediction; this needs a look.
- An obvious next module: a matcher that combines the two strengths, for example Cartographer's grid score as an
  additional residual, or our degeneracy handling around its matcher.

## 5i. Compute cost and another baseline (KISS-ICP)

Measured with `/usr/bin/time -v` (each system alone; i7-8700K, 6 cores / 12 threads). CPU = user + system time,
including reading the data. Real-time budget at 20 Hz: 50 ms per scan.

Real Stata bag (8 142 scans, 408 s):

| system | wall per scan | CPU per scan | cores busy | peak memory | latency p50 / p95 / p99 / max (ms) |
|---|---|---|---|---|---|
| ours, front end (`ct_frontend`) | 1.04 ms | 1.03 ms | 1.0 | 40 MB | 1.03 / 1.36 / 1.52 / 1.8 |
| ours, full SLAM (`--slam`) | 5.8 ms | 5.8 ms | 1.0 | 61 MB | 1.04 / 3.7 / **141** / **295** |
| Cartographer, local SLAM only | 1.9 ms | 2.4 ms | 1.3 | 381 MB | - |
| Cartographer, defaults + loop closure | 20.5 ms | 79 ms | 3.9 | 593 MB | - |
| Cartographer, tuned + loop closure | 6.7 ms | 24.8 ms | 3.7 | 564 MB | - |
| KISS-ICP (pip 1.3.0), voxel 0.3 m | 0.76 ms | 7.8 ms | 10.3 | 89 MB | 0.51 / 0.76 / 1.03 / 3.9 |
| KISS-ICP, voxel 0.1 m | 1.4 ms | 14.5 ms | 10.6 | 96 MB | 1.02 / 2.2 / 3.3 / 9.8 |

Simulated L1 (2 800 scans): ours front end 1.16 ms (22 MB), `--slam` 8.2 ms (42 MB; p99 139 ms); Cartographer local
2.4 ms CPU per scan, full defaults 45 ms CPU per scan (421 MB); KISS-ICP 12 ms CPU per scan (10 cores).

- **Ours uses about 1/4-1/14 of Cartographer's CPU time and 1/10 of its memory.** Our full SLAM costs 5.8 ms of CPU
  per scan, against 24.8 ms (tuned Cartographer) and 79 ms (defaults).
- **But our latency tail exceeds the real-time budget.** The pose-graph optimisation and the loop search run in the
  tracking thread, so the scans that trigger them take up to 140-300 ms (p99 / max). Cartographer runs its pose
  graph in background threads. Fix: move loop search and optimisation to a worker thread and apply the correction
  when it arrives, as Cartographer does.
- KISS-ICP is fast in wall time because it parallelises over all cores (10x CPU over wall).

**KISS-ICP as a baseline** (odometry only; scans as 3-D points with z = 0; per-beam timestamps for its deskew; zero
start pose; `run_kiss.py`). "+ odometry" is our adaptation: the bag's odometry as its motion prediction (initial
guess and deskew), standing in for Kinematic-ICP. Kinematic-ICP itself is not on PyPI; it would need a source build.

| first-pose ATE (cm) | real seg 1 / seg 2 / carried | sim L1 | L2 | L3 | C1 | S1 (seed 100 / 101) |
|---|---|---|---|---|---|---|
| KISS-ICP, voxel 0.3 | 21.7 / 42.8 / 28 | 8.6 / 5.7 | lost | lost | 110 / 222 | 3.3 / 3.6 |
| KISS-ICP, voxel 0.1 | 35.1 / 21.6 / 43 | 13.7 / 21.2 | lost | lost | lost / 263 | 5.9 / 6.5 |
| KISS-ICP + odometry, voxel 0.3 | 18.7 / 23.8 / 331 | 5.1 / 5.0 | 349 / 177 | 105 / 189 | 61 / 89 | 5.1 / 4.0 |
| ours `--slam` | 8.5 / 5.2 / 9 | 0.22 / 0.26 | 0.38 / 0.37 | 1.49 / 1.29 | 0.75 / 1.16 | 0.13 / 0.30 |

"lost" = metres of error. KISS-ICP's point-to-point matching, designed for 3-D lidar, does not cope with noisy 2-D
scans with random-range outliers (L2, L3), with the corridor (C1), or without odometry on this robot. That is a
statement about its fit to this task, not about its 3-D performance.

Not added (blocked here):

- BreezySLAM (tinySLAM) needs a source build; cloning and building third-party code was not permitted in this
  session.
- slam_toolbox, Hector SLAM and GMapping need ROS.
- Kinematic-ICP needs a source build.

## 5j. Map quality, measured by what the map is for: localization

Ground truth (2-3 cm) cannot rank trajectories at the 5-10 cm level on this bag. So map quality is measured without
ground truth.

**Sharpness** (`map_quality.py`, ground-truth windows):

| map from | wall thickness p50 / p90 | mean map entropy | doubled walls |
|---|---|---|---|
| ground-truth poses | 14.0 / 22.9 mm | -3.59 | 1.1 % |
| ours `--slam` | 11.1 / 21.9 mm | -3.85 | 0.4 % |
| Cartographer + loop closure | 11.0 / 21.5 mm | -3.87 | 0.3 % |
| Cartographer local | 12.6 / 22.7 mm | -3.63 | 0.4 % |
| ours, voxel-map front end | 14.9 / 24.0 mm | -3.47 | 0.5 % |
| KISS-ICP + odometry | 15.9 / 23.6 mm | -3.54 | 1.0 % |

- A single scan draws walls 4.9 mm thick (p50): that is the sensor-noise floor. Even within 2 m, multi-scan maps
  are about twice that (ours 9.5, Cartographer 7.9 mm). The extra thickness is inconsistency between scans, not
  range noise.
- The maps from both SLAM systems are sharper than the map from ground-truth poses: the ground truth is the blurrier
  reference here.

**Localization against the map** (`cpp_frontend/loc_eval.cc`). The map is half the scans; the test scans are the
other half. Each test scan is localized by GICP from its trajectory pose and from 8 starts perturbed by up to
5 cm / 2 deg:

- *sigma weak:* uncertainty along the weakest direction, from the match information;
- *spread:* how far the converged restarts disagree, i.e. how ambiguous the minimum is;
- *offset:* map-localized pose against the trajectory's own pose, i.e. self-consistency.

| map from | sigma weak p50 / p90 | restart spread p90 | ambiguous scans | offset p50 / p90 |
|---|---|---|---|---|
| ground-truth poses | 2.23 / 3.28 mm | 0.02 mm | 0 % | 13.8 / 31.9 mm |
| ours `--slam` | 1.89 / 3.01 mm | 0.02 mm | 0 % | 4.9 / 11.9 mm |
| **ours `--slam --map-opt 3`** | 1.88 / 3.01 mm | 0.02 mm | 0 % | **2.3 / 6.4 mm** |
| Cartographer + loop closure | 1.88 / 2.91 mm | 0.02 mm | 0 % | 5.2 / 11.9 mm |
| Cartographer local | 2.62 / 3.85 mm | 0.11 mm | 0.8 % | 9.6 / 73.0 mm |
| ours, voxel-map front end | 2.47 / 3.39 mm | 0.03 mm | 0 % | 22.4 / 41.4 mm |

- **No ambiguity on this data.** Thick walls widen the minimum but do not create false ones: every restart from
  5 cm / 2 deg converges to the same pose.
- **Sharper maps localize more precisely:** 1.9 mm against 2.2-2.6 mm along the weakest direction.
- **The map optimizer (`--map-opt N`) makes map and trajectory agree twice as well** (offset 4.9 -> 2.3 mm,
  p90 11.9 -> 6.4). This is the quantity a map for localization needs: where the map says the robot is should equal
  where it was. Each pass registers every keyframe against a global map of all keyframes (revisits included) and
  re-solves the submap graph with these as unary factors. Trajectory ATE is unchanged (ground-truth-limited) and so
  is thickness (12.1 -> 11.6 mm).
- **Localizability map** (`plot_localizability.py`, `runs/localizability.png`): every scan coloured by its weak-
  direction sigma, with the weak direction drawn. The weak direction runs along the corridors; junctions and corners
  localize best (under 1 mm).

**What a localization-oriented map optimizer needs next**, building on the keyframe / submap structure:

1. **Multi-view alignment** (done, `--map-opt`): consistency between map and trajectory.
2. **Fused map for localization:** after alignment, each voxel keeps the mean and covariance of all observations
   (the voxel statistics already do this). The covariance carries both sensor noise and residual pose uncertainty,
   and the matcher already uses it as its metric (GICP). Next: inflate the covariance by each keyframe's pose
   uncertainty, so uncertain parts of the map count less when localizing.
3. **Consistency cleaning:** a point that later rays pass through is not a static surface (moving objects, ghosts,
   mixed pixels; glass shows up as missing returns). With keyframes keeping their own scans, a hit / miss count per
   voxel over all keyframes (free-space carving) can remove such points before they create false minima. Testable
   on the simulator's `--stress dynamic`; not present in this bag.
4. **Localizability as output:** store each place's weak-direction sigma with the map, so a planner or localizer
   knows where the map cannot pin the robot down (corridors).

## 5k. Multithreading, map cleaning, and the map-in-the-loop workflow

### Multithreading (real Stata bag, `--slam`)

| back end | wall time | CPU | latency p50 / p99 / max | loops | seg 1 / seg 2 / carried (cm) |
|---|---|---|---|---|---|
| synchronous, no OpenMP (`--no-omp`) | 46.9 s | 47 s | 1.0 / 138 / 298 ms | 263 | 8.3 / 4.9 / 9 |
| synchronous + OpenMP (default) | 38.3 s | 185 s | 1.1 / 106 / 249 ms | 263 | 8.3 / 4.9 / 9 (identical) |
| **asynchronous (`--async`)** | **16.2 s** | 34 s | 1.1 / **4.4 / 5.7 ms** | 95 | 10.7 / 5.3 / 10 |

- **Asynchronous back end.** Loop search and optimisation run on a worker thread over a snapshot: copies of the
  poses and edges, plus pointers to the keyframe records (a `std::deque`, so they stay valid while the tracker
  appends). The tracker applies a finished job at a later keyframe: optimised poses for the snapshot's keyframes,
  and the newest one's correction for the rest. Searches that come due while the worker is busy are batched into
  its next job, so they are delayed, never dropped. **Worst-case latency falls from 298 ms to 5.7 ms**, inside the
  50 ms real-time budget.
- **Cost of asynchrony:** fewer loops (95 vs 263). A batch is searched on a snapshot whose poses are not yet
  corrected, so starting guesses are further off and more candidates are rejected (ambiguous 60 vs 30). This costs
  1-2 cm here. Synchronous mode stays the default, because it is reproducible; asynchronous mode is for real time.
- **OpenMP** over the rotations of the correlative loop search gives identical results and a 1.4x faster loop
  search. But it burns 4x the CPU time, because the OpenMP threads spin while waiting. Use `OMP_WAIT_POLICY=passive`
  or `--no-omp` when CPU matters.
- **Checks:** ThreadSanitizer (`-DCT_ENABLE_TSAN=ON`, the fastmq pattern): no data races in the asynchronous back
  end. AddressSanitizer: clean.

### Localizability-oriented map cleaning (`cpp_frontend/map_clean.cc`)

- **Free-space evidence over all scans at the SLAM trajectory:** a cell gets a "hit" when a beam returns in it, and
  a "miss" when a beam passes through it. Both count once per scan. A point is removed when its cell was seen through
  by at least 3 scans with misses > 4 x hits.
- **Margin:** the last 8 cells before each return do not count as misses.
- **Localizability guard:** a beam within 20 deg of a cell's surface direction does not count as a miss. Long walls
  seen at grazing angles are what localization needs most, and grazing beams are where small pose or range errors
  fake a see-through.

| | moving obstacles removed (sim D1) | wall points wrongly removed (sim D1) | removed (real) | localization on the real map: sigma weak / offset p50 |
|---|---|---|---|---|
| no cleaning | 0 % | 0 % | 0 % | 1.89 / 3.1 mm |
| margin 3, ratio 1 | 100 % | 2.95 % | - | - |
| margin 8, ratio 4 | 100 % | 0.31 % | 2.23 % | 1.74 / 2.8 mm |
| **+ grazing guard 20 deg (default)** | **100 %** | **0.12 %** | 1.84 % | 1.76 / 2.8 mm |

Sim D1 = rooms world with two moving obstacles (`--stress dynamic`); its wall list holds only the static walls,
so leftovers and false removals are counted exactly. On the real bag, cleaning tightens localization slightly
(sigma 1.89 -> 1.76 mm, offset 3.1 -> 2.8 mm); no scan becomes ambiguous before or after.

**What free-space carving cannot do, and what semantics would add.** Carving removes only what *moved during the
recording*. A chair or cart that stayed put during the run but will move later stays in the map, and later breaks
localization or adds clutter. The fix is semantic: label movable classes (people, chairs, carts, doors) and keep
them out of the localization map, or down-weight them, whether or not they moved.

- *The base laser has no semantics.* Geometric classifiers (legs, chair legs) exist but are weak.
- *The stereo cameras in the bag* (640x480, 29 Hz, head-mounted, calibrated through /tf) allow image segmentation
  (a pretrained person / furniture model): project the laser returns into the image and label them. This needs a
  pretrained model download and the head-camera extrinsics over time. Feasible; not done here.

### The map-in-the-loop workflow (proposed by the user), evaluated

record -> SLAM map -> simulator built from that map -> localization in the simulator to evaluate and improve the
map -> lifelong online SLAM on recordings.

| step | status | what it needs |
|---|---|---|
| record -> map | done: `--slam`, `--map-opt`, `map_clean` | - |
| map -> simulator world | done: `map_sim.py` + `cpp_frontend/map_sim.cc` (results below) | - |
| localization in the simulator | done: `ct_frontend --loc-map` + `eval_loc.py` (global, rigid-aligned, relative, NEES) | - |
| improve the map | partly: cleaning and map optimisation judged by localization | choose map edits by their effect on global / relative localization error in the simulator, then confirm on real data |
| lifelong online SLAM | not done | start from a stored map (keyframes + submaps + graph), localize, add keyframes only where the map does not cover, detect change by free-space evidence against the stored map, retire or replace changed submaps |

- **Why the simulator helps.** In a simulator built from the map, ground truth is exact by construction. That
  removes the 2-3 cm floor of the real ground truth. Global error, relative error (between two poses, insensitive
  to a global offset) and uncertainty calibration all become measurable at the millimetre level.
- **Its limit (circularity).** A world built from our own map contains our map's errors as truth. The simulator can
  evaluate the localizer, the map representation, the cleaning and the change handling; it cannot reveal where the
  map is wrong about the real building. That stays the job of real recordings.
- **The data fits lifelong SLAM unusually well.** The Stata data set is about 80 recordings of the same building
  from 2011 to 2012, with ground truth for 17. Furniture moves, doors open and close, people walk. Map from one
  recording, localize and update with the next: a direct test of lifelong map maintenance.

### Simulator from the map, and localization mode: first results (2026-12-17)

*Numbers in this subsection are from the earlier grid world model (`map_sim.py --model grid`). The TSDF-world
rerun is in "Simulator world = TSDF: rerun of all experiments" below.*

**Built.**
- `map_sim.py` / `map_sim.cc`: the world is the cleaned real map (`map_clean`, graze 20 deg). A grid DDA ray caster
  (5 cm cells, surface line per cell from its 3x3 neighbourhood) returns true range and incidence. The measured
  Stata lidar model (`sim_stata.py`) and the wheel / gyro error models are applied on top. The true path is our
  real-bag trajectory; stamps and beam timing come from the real bag. Different seeds give different
  "recordings" of the same world.
- Outputs per recording: `data.npz` (sensor data only), `gt.tum` (exact), `world.f32` (source points) and
  `oracle.f32` (the noise-free surface the simulator renders, i.e. the perfect map).
- `ct_frontend --loc-map <f32> --loc-init x y th --cov-out <file>`: localization against a frozen map. Same
  matcher and odometry prior; nothing is written into the map. The start pose is given, as an initial pose is
  given to AMCL.
- `eval_loc.py`:
  - global error (no alignment);
  - **rigid-aligned** error (what remains after the best rotation + translation = map deformation);
  - relative error at 1 / 10 / 60 s;
  - NEES of the scan-match covariance H^-1.

**Three simulator bugs found and fixed on the way.**
1. **Objects on the robot's own path.** The real map holds about 110 k points where the robot later drove: two
   doorways, (37.3, 9.5) and (34.7, 8.5), probably a door seen closed at another time. Rays started inside them:
   about 10-scan runs with median range 2-5 cm, and zero correspondences. Tracking ran on odometry alone and
   locked onto a 64 deg wrong solution when matching resumed. That was the earlier "`--slam` fails with 59 deg"
   result.
   - Fix: the robot body sweeps its path, so `map_sim.py --clear-radius 0.3` removes world points within 0.3 m of
     the true path (2.7 % of the points).
   - This is a real-world case too. A localizer meeting a closed door it is told to drive through sees ranges of a
     few cm. **Open item:** the front end should treat a scan with almost no valid geometry as "no measurement",
     not as an empty-map registration.
2. **The world source points are not a fair oracle.** They are raw real points: thick walls, clutter, single
   stray points the ray caster ignores (cells need >= 2 points). Localizing against them gave 4.5 cm global and
   0.92 cm relative at 1 s, worse than our SLAM maps. The oracle is now the rendered surface (`oracle.f32`).
3. **The world was not watertight.** Found by the lifelong control run below: in an *unchanged* world, removal by
   free-space evidence deleted 4 % of the perfect map.
   - Cause: the ray caster accepted a cell's line intersection up to one cell outside that cell, and corner / blob
     cells returned the cell's entry border. So 22 % of the rendered surface points lay in free cells, where other
     rays legitimately pass.
   - Fix: every return now lies strictly inside its occupied cell (99.99 % of oracle points). Corner / blob cells
     return the ray's closest approach to the cell mean.
   - All results here are from the fixed simulator.

**Results** (map from recording A = seed 1; localize recording B = seed 2; same world and path, independent sensor
noise and odometry; 8140 scans, 408 s):

| run | global p50 / p95 cm | aligned p50 / p95 cm | rel 1 s p50 cm | rel 10 s p50 cm | rel 60 s p50 cm | NEES median |
|---|---|---|---|---|---|---|
| mapping A: front end only | 25.4 / 30.9 | 4.97 / 10.5 | 0.50 | 2.24 | 8.51 | |
| mapping A: `--slam` | 8.96 / 15.8 | 6.42 / 11.4 | 0.45 | 2.09 | 7.68 | |
| mapping A: `--slam --map-opt 3` | 8.99 / 15.9 | 6.19 / 12.0 | 0.43 | 1.92 | 7.24 | |
| localize B, perfect map (rendered surface) | **0.58 / 1.35** | 0.56 / 1.34 | **0.28** | **0.96** | **1.84** | 10.5 |
| localize B, world source points | 4.10 / 9.78 | 3.60 / 9.04 | 0.89 | 4.27 | 10.1 | 105 |
| localize B, map A front end | 25.9 / 30.7 | 4.69 / 7.72 | 0.35 | 1.77 | 6.79 | 15584 |
| localize B, map A `--slam` | 8.88 / 15.1 | 6.22 / 12.0 | 0.35 | 1.58 | 7.54 | 1511 |
| localize B, map A `--slam --map-opt 3` | 9.17 / 15.3 | 6.01 / 12.4 | 0.35 | 1.54 | 7.24 | 1541 |
| localize B, same + cleaned | 9.20 / 15.3 | 6.01 / 12.4 | 0.35 | 1.53 | 7.23 | 1553 |

**What it shows.**
- **The localizer itself is good.** With the perfect map it is at 0.6 cm global and 0.28 cm relative over 1 s.
  This floor cannot be measured on the real data (ground truth 2-3 cm). Where the remaining 0.6 cm comes from is
  answered below; it is the localizer's surface model, not the map or the sensor.
- **Global localization error is the map's error.** With a SLAM map, the localized error equals the mapping run's
  error (8.9 cm both). About 6 cm of it is **deformation** (rigid-aligned); the rest is a rigid frame offset,
  which is harmless for navigation inside the map.
- **Relative localization error barely depends on the map.** At 1 s it is 0.35 with our map against 0.28 with the
  perfect map. Over 60 s it grows to 7.5 against 1.8 cm: that is the map's deformation over about 30 m of travel.
- **Map optimisation and cleaning change nothing here.** They fix mm-level wall thickness and dynamic points.
  This simulated world is static, and the 6 cm error is large-scale warping, which they do not address. The map
  improvement that matters for localization is therefore **global consistency** (the pose graph and loop closure),
  not wall thickness.
- **The scan-match covariance does not know about the map's error.**
  - NEES with the perfect map is 10 (x7 inflation, beams are not independent), consistent with the earlier
    real-data finding.
  - With a SLAM map it is about 1500: H says "sub-mm", the truth is 9 cm.
  - A localizer that reports honest global uncertainty must add a **map-uncertainty term**. It is built and tested
    below.

**Reproduce.**
`map_sim.py <cleaned bench> <path.tum> <real seq> <out> --seed k`, then `ct_frontend ... --loc-map`, then
`eval_loc.py`. Everything in one script: `map_loop_experiment.sh` (section 8).

### Where the localization floor comes from: localizer side or map side?

*Numbers in this subsection are from the earlier grid world model (`map_sim.py --model grid`). The TSDF-world
rerun is in "Simulator world = TSDF: rerun of all experiments" below.*

Question: with a perfect map, does the localization error go to zero, and if not, which side holds the rest?
Recording B is regenerated with sources of error switched off (`map_sim.py --ideal-sensor --ideal-odom`, same
seed and path) and localized against two perfect maps:
- the simulator's rendered surface (`oracle.f32`, from recording A's path);
- the recording's own exact points at the true poses (`self`: the map is exactly what this sensor sees).

| B recording | map | localizer (voxel, block) | global p50 / p95 cm | rel 1 s p50 cm |
|---|---|---|---|---|
| realistic | oracle | default (10 cm, 5x5 = 0.5 m) | 0.61 / 1.36 | 0.27 |
| exact ranges | oracle | default | 0.60 / 1.38 | 0.26 |
| exact odometry | oracle | default | 0.61 / 1.36 | 0.27 |
| exact ranges + odometry | oracle | default | 0.60 / 1.38 | 0.26 |
| exact ranges + odometry | self | default | 0.60 / 1.37 | 0.26 |
| exact ranges + odometry | self | point-to-line (`--gicp 0`) | 0.77 / 1.70 | 0.27 |
| exact ranges + odometry | self | 10 cm, 3x3 (0.3 m) | 0.35 / 0.82 | 0.18 |
| exact ranges + odometry | self | 5 cm, 5x5 (0.25 m) | 0.30 / 0.76 | 0.15 |
| exact ranges + odometry | self | 5 cm, 3x3 (0.15 m) | 0.19 / 0.46 | 0.10 |
| exact ranges + odometry | self | 2.5 cm, 3x3 (7.5 cm) | 0.06 / 0.16 | 0.05 |
| exact ranges + odometry | self | 1.25 cm, 3x3 (3.75 cm) | **0.04 / 0.12** | **0.04** |
| realistic | oracle | 5 cm, 3x3 | 0.19 / 0.44 | 0.12 |
| realistic | oracle | 2.5 cm, 5x5 | 0.17 / 0.40 | 0.11 |
| realistic | map A `--slam` | 5 cm, 3x3 | 8.90 / 13.7 (aligned 5.76) | 0.19 |

(First rows from the simulator before the watertight fix; the 0.6 cm floor is unchanged after it.)

- **Not the sensor, not the odometry:** switching both off changes nothing (0.61 -> 0.60 cm).
- **Not the map:** the rendered surface and the recording's own exact points give the same 0.60 cm.
- **It is the localizer's surface model.** The map is matched as lines / Gaussians fitted over 5x5 blocks of 10 cm
  voxels (0.5 m). Over corners, door frames and clutter those fits are biased. The error scales with the window
  and goes to zero with it: **0.04 cm** with 3.75 cm windows on exact data. No timing bias (error does not depend
  on speed) and the same error at standstill (0.5 cm) confirm a geometric, place-dependent bias.
- **Consequence for localization against a stored map:** the default window was chosen for SLAM (a sparse,
  growing, noisy local map). A dense prior map supports a finer one. 5 cm / 3x3 cuts the realistic error 3x
  (0.61 -> 0.19 cm global, 0.27 -> 0.12 cm relative at 1 s) and also helps with the SLAM map (relative 1 s
  0.33 -> 0.19 cm). 2.5 cm / 5x5 produced one 60 cm outlier on the SLAM map, so 5 cm / 3x3 is the safer choice.
  It is not yet the default (to be tested on real data first).
- **With a SLAM map, map error dominates everything:** 8.9 cm global against a 0.2 cm localizer floor.

### Map-uncertainty term for the localizer (`map_uncertainty.py`, `ct_frontend --loc-map-cov`)

*Numbers in this subsection are from the earlier grid world model (`map_sim.py --model grid`). The TSDF-world
rerun is in "Simulator world = TSDF: rerun of all experiments" below.*

- **Graph side.** `ct_frontend --slam --dump-graph` now writes the keyframe graph: nodes, edges with the weights
  the optimiser used at the solution (Cauchy-scaled loop edges), and each scan's keyframe.
  - `map_uncertainty.py` builds the information matrix at the solution, with the first keyframe anchored as in the
    optimiser, and inverts it (1750 keyframes, 5 s).
  - Each keyframe gets its marginal covariance relative to the anchor, i.e. in the map frame.
  - Every map point gets J S_k J^T: its keyframe's translation plus the rotation over the lever arm.
- **Localizer side.** `--loc-map-cov` loads the per-point covariances into a voxel table. For each scan it averages
  the covariance of the map points the scan lands on. It averages rather than dividing by N, because map errors
  are correlated. That term is written next to H, and `eval_loc.py` scores H^-1, the map term, and their sum.
- **Calibration.** The graph's raw marginals are overconfident (NEES 12.9 on recording A, honest 1.39). The edge
  sigmas, mostly odometry / submap edges, are inflated: odometry x3, loop x2 gives NEES 1.54 and 91 % inside
  the 95 % ellipse on A. That factor is then frozen.
- **Held-out test (recording B localized against map A):**

| covariance reported by the localizer | NEES median (honest 1.39) | inside 95 % ellipse (honest 95 %) |
|---|---|---|
| scan match only, H^-1 | 1511 | ~0 % |
| H^-1 + map term, raw graph marginals | 11.6 | 41 % |
| H^-1 + map term, calibrated (odometry x3, loop x2) | **1.38** | 100 % |

  - The term is also informative per place, not just on average: rank correlation 0.56 with the true error.
  - By quarter of predicted sigma: error p50 2.4 / 9.5 / 12.9 / 12.6 cm for sigma 4-11 / 11-19 / 19-21 / 21-26 cm.
- **Limits.**
  - The calibration factor is fitted on one simulated recording (with truth) and tested on another of the same
    world.
  - On real data it needs a recording with ground truth, or a ground-truth-free proxy (disagreement between
    sessions).
  - The term covers the map's global error relative to the anchor. A rigid offset of the whole map is part of it,
    which is correct for "where am I in the map frame" but too pessimistic for navigating within the map.

### Lifelong map maintenance (`ct_frontend --lifelong`, `cpp_frontend/ct_lifelong.hpp`)

*Numbers in this subsection are from the earlier grid world model (`map_sim.py --model grid`). The TSDF-world
rerun is in "Simulator world = TSDF: rerun of all experiments" below.*

**Method** (localization mode against a stored map; no ground truth):
- The stored map's points are kept per 5 cm cell next to the matcher's voxel map.
- **Removal.** A beam is evidence that a cell is gone ("miss") only if it crosses the cell's surface line inside the
  extent of its points, at least 40 cm before its own return, and not within 20 deg of the surface (the
  localizability guard of `map_clean`). Cells without a line use a 1 cm point test instead. A cell is removed
  with >= 3 scans of misses and misses > 4 x hits, and its points leave the matcher's map at once.
- **Addition.** A return with no map cell within one cell becomes pending. It is added after 5 scans with a good
  registration have hit it.
- **Output.** The updated map is the next session's stored map; a change log lists the removed and added cells.

**Simulated evaluation** (`lifelong_experiment.sh`, `eval_lifelong.py`, plot `plot_lifelong_sim.py`):
- The changed world has 30 removed chunks (0.5 m discs of real structure) and 30 added 0.4 m boxes, all near the
  path. Sessions B' and C' run in it with different noise.
- Every decision is classified against the true worlds.

| stored map | removed: truly gone / WRONG (% of map) | removal recall (observed chunks) | added: new / map gap / WRONG | box recall | unchanged-world control: WRONG removals |
|---|---|---|---|---|---|
| perfect map | 82 % / 1.8 % | 70 % | 36 / 63 / 1 % | 100 % | 1.3 % of map |
| SLAM map A | 53 % (+1 % junk) / 5.6 % | 77 % | 34 / 65 / 0.6 % | 100 % | 3.1 % of map |

| localization, global p50 cm / rel 60 s p50 cm | perfect stored map | SLAM map A |
|---|---|---|
| B' static (old map) | 0.68 / 3.09 (max 41 cm) | 9.18 / 8.41 |
| B' lifelong | 0.69 / 2.84 (max 8 cm) | 8.64 / 8.27 |
| C' with the old map | 0.67 / 3.07 (max 46 cm) | 9.18 / 8.41 |
| C' with the map maintained by B' | 0.69 / 3.04 (max 8 cm) | 8.91 / 7.90 |

- **Maintenance removes the outliers.** With the old map, the changes cause jumps (max 41-46 cm); the maintained
  map keeps the max at 8 cm. Median accuracy hardly changes: the robust matcher already ignores most change.
- **Additions are reliable** (about 1 % wrong). Two thirds of them fill gaps of the stored map (structure first seen
  in this session), one third is the real new structure. Every observed box was found.
- **Removals are good with a consistent map and not yet with a SLAM map.**
  - With the perfect map, 1.3 % of an unchanged map is still removed wrongly.
  - With the SLAM map, wrong removals line the walls (`lifelong_sim.png`). The map's own local inconsistency
    (warped / doubled walls from session A) is read as change.
  - **Open item:** removal must allow for the map's uncertainty. Use the per-point covariance from
    `map_uncertainty.py` as the tolerance of the crossing test, or require consistent misses from several
    viewpoints.
- **Bugs found on the way.** The first control runs removed 4 % of an unchanged perfect map:
  - the non-watertight simulator (fixed above);
  - a cell-level miss test (a ray beside a wall end counted as passing through), replaced by the surface-crossing
    test.

**Map uncertainty as the removal tolerance** (`--ll-cov <per-point covariance> --ll-k k`). Each stored cell
carries the mean covariance of its points, and the evidence for "gone" has to clear k sigma:
- along the beam, the crossing must lie more than max(40 cm, k sigma_along) before the return (otherwise the beam may
  have hit this very object, displaced);
- across the beam, line cells shrink their extent by k sigma_across;
- point cells weight each miss by min(1, 1 cm / (k sigma_across)).

First, scoring was made exact. `map_uncertainty.py` writes `<prefix>.truth.f32`: every map point placed with its
scan's true pose (simulation, evaluation only). Each removal is then classified by where the point really is:
- on a surface that is gone;
- junk (a spike or mixed pixel);
- still on a surface ("on-surface").

Also measured is the **surface coverage lost**: true-surface samples that no surviving stored point represents any
more. This tells a harmful removal (the wall is gone from the map) from a harmless one (a ghost copy, misplaced in
the map frame, next to a surviving copy).

| removal tolerance (SLAM map A, k) | control: on-surface removed, % of map | control: coverage lost | changed world: removed chunks found | changed: coverage lost |
|---|---|---|---|---|
| none | 3.16 % | 0.025 % | **77 %** | 0.12 % |
| relative sigma, raw graph (p50 2.9 cm), k = 1 | 2.26 % | 0.011 % | 60 % | 0.07 % |
| relative sigma, raw graph, k = 2 | 1.53 % | 0.011 % | 33 % | 0.06 % |
| relative sigma, calibrated graph (p50 8.5 cm), k = 2 | 0.72 % | 0.010 % | 7 % | 0.06 % |
| global sigma, calibrated graph (p50 18 cm), k = 2 | 0.53 % | 0.010 % | 7 % | 0.02 % |

- **The "wrong" removals are mostly harmless.** Without a tolerance, 3.2 % of an unchanged SLAM map is removed
  although those points lie on true surfaces. Yet only 0.025 % of the surface coverage is lost: they are ghost
  copies of walls, misplaced in the map frame by session A's pose error.
- **Removal debug data agrees.** 91 % of the wrong removals are cells of about 3 points without a line, crossed about
  1 m before the return.
- **The map-uncertainty tolerance buys little and costs a lot.** It spares the ghosts, whose removal is nearly free,
  and in exchange misses the real changes: recall falls from 77 % to 7-60 %.
- **Relative versus global.** The relative covariance (a point against the dominant keyframe of its 0.5 m block,
  `<prefix>.relcov.f32`) is the right kind of uncertainty for a local test, because the shared global part cancels.
  It is still too large after the global calibration (x3).
- **Localization of the next session** is the same with all variants: global p50 8.9-9.1 cm.
- **Default: no tolerance.** `--ll-cov` stays available; raw relative sigma with k = 1 is the compromise if
  over-removal must be bounded.
- **Better use of the uncertainty:** not to veto removal, but to decide what a removed ghost means. A ghost copy
  next to a surviving one is map inconsistency, which can feed back into the pose graph as a correction.

**Real data: lifelong on the Stata bag** (`real_lifelong.py`, plot `<seq>/lifelong/lifelong_map.png`):
- **Setup.**
  - Session 1 = the first 200 s, run with `--slam`: the stored map (2.0 M points; per-point sigma 28 cm, with no
    loop closure in this part).
  - Session 2 = the remaining 208 s (90 % of it revisits session 1's area), localized against the stored map.
  - It starts from session 1's last pose composed with the odometry increment, so no ground truth is used.
- **Result on ground-truth segment 2 (302-390 s, all in session 2)**, aligned once at segment 1's start, so
  session 2 must stay in the stored map's frame:

| run | segment 2 first-pose ATE cm | carried ATE cm (map frame) | rel 1 s cm |
|---|---|---|---|
| full-bag `--slam` (whole history + own loop closures) | 4.94 | 9.2 | 0.81 |
| session 1 SLAM + session 2 static localization | 4.94 | 12.6 | 1.09 |
| session 1 SLAM + session 2 lifelong | 4.49 | 12.6 | 1.13 |

- **What the real run shows.**
  - Session 2 localizes in the stored map across the whole remaining run.
  - Its map-frame error is close to the full-bag SLAM (12.6 against 9.2 cm), although its map has no loop closure.
  - Lifelong adds 1566 cells and removes 9 % of the stored points.
  - On the plot, the removals cover clutter inside rooms (plausible change) but also some long walls. The
    simulation says the SLAM-map removals include wrong ones along walls, so the real removal rate is an upper
    bound until the open item above is fixed.
  - There is no truth for the real changes.
- **Fixed while doing this:**
  - session 2's start pose (the input file holds odometry *poses*, not increments);
  - `eval_lifelong.py` took 206 s per call, because indexing a lazily loaded compressed `.npz` decompresses the
    whole scan array on every access. It now loads once: 3.4 s. The same pattern was fixed in
    `stata_floorplan.py`, `plot_results.py` and `plot_global_maps.py`.

### Final map against the Stata floor plan (`floorplan_compare.py`): not possible with the published plans

- **Tool.** `floorplan_compare.py` fits each map to a plan on its own:
  - global search over mirror, rotation (1 deg) and scale (0.9-1.1), with translation by FFT correlation;
  - then trimmed point-to-wall ICP;
  - then scoring of all points and of wall-like points.
  - On a synthetic test (plan walls mirrored, rotated, shifted, with noise and 33 % clutter) it recovers the
    transform exactly: 100 % of the wall points within 10 cm.
- **The real fit fails** for the scans at ground-truth poses, on all three base floors (32-1, 32-2, 32-3; the site
  has no other floor 2):
  - at best 18 % of points within 10 cm, median distance 41 cm;
  - the scale runs to the search limit (0.89);
  - a local fit started from the plan's own frame (ground-truth coordinates fall inside the plan's extent) reaches
    only 5-7 %.
- **Likely reason.** The published plan has room boundaries only. Stata's office walls are largely glass, and the
  rooms are full of furniture, so the lidar seldom sees the plan's walls. The earlier attempt (`SIM_REALISM.md`)
  failed the same way.
- **What would settle it:** 4-6 hand-picked correspondences (corridor ends, distinctive corners) between the plan
  and the ground-truth map, then the same scoring. Until then, real map accuracy is measured against the
  scans-at-ground-truth map, as before.

### SDF vs occupancy grid vs our voxel lines (`sdf_vs_grid.py`, plot `<mapsim>/sdf/sdf_vs_grid.png`)

*Numbers in this subsection are from the earlier grid world model (`map_sim.py --model grid`). The TSDF-world
rerun is in "Simulator world = TSDF: rerun of all experiments" below.*

**Setup.**
- Same map data for every representation: recording A's scans (realistic noise) at their true poses.
- Exact truth from the watertight simulator; test scans from recording B.
- Same Gauss-Newton solver (Huber) for every matcher.
- Representations:
  - occupancy grid (hit probability, bilinear, Hector style);
  - TSDF (projective signed distance within mu = max(4 cells, 10 cm) of each return, free-space carving before it,
    weighted average; matched on its zero level);
  - unsigned distance field (EDT to occupied cells);
  - our voxel lines (point-to-line on 5x5-block fits).

| representation @ cell | surface error p50 / p90 cm | ray-cast range error p50 / p90 cm | match from 5 cm / 1 deg: p50 cm, success | from 25 cm / 5 deg: success | stored (sparse) |
|---|---|---|---|---|---|
| occupancy @ 2.5 cm | 0.96 / 2.25 | 5.83 / 13.7 | 0.25, 100 % | 2 % | 212 kB |
| TSDF @ 2.5 cm | 0.41 / 1.78 | **1.32 / 5.56** | 0.34, 97 % | 2 % | 6.2 MB |
| distance field @ 2.5 cm | 0.96 / 2.25 | 5.83 / 13.7 | 0.29, 97 % | **96 %** | 212 kB |
| voxel lines @ 2.5 cm | **0.38 / 1.51** | 1.42 / 13.9 | 0.27, 99 % | 87 % | 1.8 MB |
| occupancy @ 5 cm | 2.22 / 3.60 | 9.18 / 46.6 | 1.06, 90 % | 52 % | 96 kB |
| TSDF @ 5 cm | 1.03 / 2.99 | **2.03 / 10.0** | 0.85, 98 % | 21 % | 1.7 MB |
| distance field @ 5 cm | 2.22 / 3.60 | 9.18 / 46.6 | 1.05, 88 % | 88 % | 96 kB |
| voxel lines @ 5 cm | **0.61 / 1.82** | 1.95 / 27.5 | **0.37, 95 %** | **94 %** | 0.9 MB |
| occupancy @ 10 cm | 3.84 / 8.84 | 14.9 / 131 | 0.94, 89 % | 87 % | 45 kB |
| TSDF @ 10 cm | 1.10 / 6.53 | **3.06 / 27.1** | 1.49, 61 % | 50 % | 0.5 MB |
| distance field @ 10 cm | 3.84 / 8.84 | 14.9 / 131 | 0.96, 88 % | 88 % | 45 kB |
| voxel lines @ 10 cm | **0.74 / 7.78** | 3.68 / 64.5 | **0.70, 85 %** | 85 % | 0.4 MB |

**Is SDF better than a grid map?**
- **For geometry (surface, rendering): yes, clearly.**
  - The TSDF surface is sub-cell: at 5 cm, 1.0 cm against 2.2 cm for the occupancy grid.
  - Rendered ranges are 4-5x more accurate (2.0 against 9.2 cm p50; 10 against 47 cm p90). The grid returns the
    first occupied cell, which at grazing incidence lies far in front of the true wall.
  - So **the simulator built from a map should render from a TSDF.** `map_sim.cc` now uses per-cell lines (3x3
    neighbourhood fits). That is close to the voxel-lines row (good median, long tails), but it was not measured
    here.
- **For matching precision: about equal at fine cells.** At 2.5 cm all four reach 0.25-0.34 cm from a 5 cm start.
  At 5-10 cm our voxel lines are the most precise (0.37 / 0.70 cm).
- **For convergence basin: the TSDF is worst.** Beyond its truncation band (10 cm) there is no gradient: 2-21 %
  success from 25 cm / 5 deg at 2.5-5 cm. The unsigned distance field has the widest basin (88-96 %) and our voxel
  lines are close (85-94 %). The occupancy grid needs coarse cells to converge.
- **Memory:** the occupancy grid and distance field are the smallest. The TSDF stores the carved free space too
  (several MB at 2.5 cm); a band-only store would be smaller but brings the free-space artefacts back.
- **The TSDF needs free-space carving.** Without it, spikes and mixed pixels leave zero crossings in free space:
  surface p90 43 cm and ray-cast p90 328 cm before carving, 3.0 / 10.0 cm after.
- **Recommendation.**
  - Keep voxel lines for matching; they have the best precision and a wide basin.
  - Add a TSDF as the map product, for rendering the simulator world and for the published map.
  - If a grid-based matcher is wanted, use a coarse unsigned distance field for convergence, then the TSDF or lines
    for precision (coarse to fine).

### Simulator world = TSDF: rerun of all experiments (`map_sim.py --model tsdf`, default)

**The world model.** `cpp_frontend/map_sim_tsdf.cc` replaces the per-cell line grid.
- **Integration.** A 2-D TSDF at 2.5 cm (mu = 10 cm) is integrated from every map point *and the position it was
  seen from* (the bench scans carry their poses):
  - a projective signed-distance band around each return;
  - free-space counts along the ray before it.
- **Rendering.** Sphere tracing with half-value steps, to the first entry into an observed negative region with
  support of at least 2; linear zero crossing; incidence from the gradient.

**Fixes needed on the way** (each found by a measurement, not assumed):
1. **Carving eroded walls.** A first version carved every cell a ray crossed. Rays passing a wall at grazing angles
   punched single-beam holes into it: 2.78 isolated range jumps per 1000 beams with an *ideal* sensor, against
   0.24 in the real bag.
   - Now surface and free-space evidence are kept apart. A surface cell is carved only if free-space counts exceed
     4x its surface weight (`map_clean`'s rule).
   - Isolated jumps fall to 0.35 per 1000 (ideal sensor).
2. **Added objects were carved away.** The changed world's boxes lie in space that thousands of old rays crossed,
   and only 10 of 30 rendered. Object rays are now integrated after the carving and override it (27 / 30 render).
3. **Lifelong scoring** now uses the rendered surfaces (`oracle.f32` of the old and the new world) as truth, not the
   raw source points.

**Realism against the real bag** (`stata_realism.py`):

| | valid beams | range p50 | spikes / 1000 | mixed pixels / 1000 | odometry scale / yaw drift |
|---|---|---|---|---|---|
| real | 98.2 % | 2.0 m | 0.23 | 6.8 | -1.53 % / -0.316 deg/m |
| TSDF world (rec A) | 98.0 % | 2.1 m | 0.30 | 7.3 | -1.25 % / -0.317 deg/m |

(The noise-versus-range estimator of `stata_realism.py` returns no bins on simulated data; not resolved.)

**Map loop** (map from recording A, localize recording B):

| run | global p50 / p95 cm | aligned p50 cm | rel 1 s p50 cm | rel 60 s p50 cm | NEES (H only) |
|---|---|---|---|---|---|
| mapping A: front end only | 15.0 / 18.7 | 1.73 | 0.17 | 3.06 | |
| mapping A: `--slam` | 7.43 / 9.26 | 1.69 | 0.14 | 2.26 | |
| mapping A: `--slam --map-opt 3` | 7.48 / 9.40 | 1.74 | 0.15 | 2.14 | |
| localize B, perfect map | **0.21 / 0.82** | 0.21 | **0.13** | **0.56** | 3.3 |
| localize B, world source points | 0.32 / 1.41 | 0.33 | 0.15 | 0.76 | 6.1 |
| localize B, map A `--slam` | 7.46 / 9.32 | 1.73 | 0.14 | 2.19 | 5676 |
| localize B, map A `--slam --map-opt 3` (+ clean) | 7.48 / 9.42 | 1.76 | 0.14 | 2.07 | 5902 |

- **The grid world inflated every error.** Its staircase surfaces cost the localizer 0.58 cm with a perfect map
  (now 0.21 cm) and SLAM 8.9 cm (now 7.4 cm).
- **The conclusions stand.**
  - Global localization error equals the map's error.
  - Relative error barely depends on the map: 0.14 against 0.13 cm over 1 s.
  - The map's deformation is now about 1.7 cm (rigid-aligned); the rest of the 7.4 cm is a rigid frame offset.
  - Map optimisation and cleaning do not change localization in a static world.

**Localization floor with the perfect map** (localizer side, as before):

| B recording | localizer (voxel, block) | global p50 / p95 cm | rel 1 s p50 cm |
|---|---|---|---|
| realistic | default (10 cm, 5x5) | 0.21 / 0.82 | 0.13 |
| realistic | 5 cm, 3x3 | **0.08 / 0.21** | 0.07 |
| ideal sensor + odometry | default | 0.17 / 0.70 | 0.07 |
| ideal sensor + odometry | 5 cm, 3x3 | 0.06 / 0.16 | 0.04 |
| ideal sensor + odometry | 1.25 cm, 3x3 | **0.03 / 0.08** | 0.03 |

The floor is again the localizer's surface window. It goes to 0.03 cm with exact data; the sensor noise adds little.

**Map-uncertainty term.**
- **Calibration** is chosen automatically on recording A (the factor whose keyframe NEES is closest to 1.39).
- In the TSDF world the graph is much closer to honest: raw NEES 4.1 on A. The chosen calibration is odometry x2,
  loop x1, against x3 / x2 in the grid world, which was compensating for that world's artefacts. `real_lifelong.py`
  now uses x2 / x1.
- **Held-out on B:**

| reported covariance | NEES median (honest 1.39) | inside 95 % ellipse |
|---|---|---|
| H^-1 only | 5676 | ~0 % |
| H^-1 + map term, raw graph | 3.53 | 79 % |
| H^-1 + map term, calibrated (x2 / x1, chosen on A) | **0.98** | 100 % |

**Lifelong in the changed TSDF world:**

| stored map | localization B' static / lifelong (global p50 cm) | C' old / maintained map | removed: gone / wrong (% of map) | chunk recall | added: new / gap / wrong | box recall |
|---|---|---|---|---|---|---|
| perfect | 0.28 / 0.42 | 0.28 / 0.50 | 75 % / 2.2 % | 50 % | 98 / 2 / 0.4 % | 100 % (26 observed) |
| SLAM map A | 7.38 / 7.21 | 7.38 / 7.23 | 45 % / 5.6 % (tol 20 cm) | 57 % | 66 / 34 / 0 % | 100 % |

- **Exact scoring, SLAM map** (true point positions):
  - without tolerance: control 1.53 % of the map removed on-surface, coverage lost 0.064 %; changed world: 74 %
    of removals are truly gone, coverage lost 0.10 %, chunk recall 57 %;
  - with the raw relative sigma, k = 1: control 0.98 % and 0.029 %; changed: 78 % gone, chunk recall 47 %.
  - The trade-off is the same as in the grid world.
- **Maintenance does not pay off for localization in a clean world.**
  - With a perfect stored map, the old map already localizes the changed world at 0.28 cm: the changes no longer
    cause jumps, which in the grid world came partly from its artefacts.
  - The maintained map is slightly worse (0.50 cm), because the added cells are single-session raw points.
  - Its value here is **map correctness**: additions are 98 % real new structure and every observed box is found.
  - **Next:** filter added cells over sessions (or re-fit them) before they join the matcher's map.

**Representation study, TSDF world:**

| @ 5 cm | surface p50 / p90 cm | ray-cast p50 / p90 cm | match from 5 cm: p50 cm, ok | from 25 cm / 5 deg: ok |
|---|---|---|---|---|
| occupancy grid | 2.17 / 4.28 | 6.15 / 72.3 | 0.16, 100 % | 36 % |
| TSDF | 0.23 / 3.06 | 0.37 / 6.43 | 0.30, 100 % | 19 % |
| distance field | 2.17 / 4.28 | 6.15 / 72.3 | 0.20, 100 % | **100 %** |
| voxel lines | 0.37 / 2.14 | 0.94 / 28.4 | 0.26, 99 % | 99 % |

- **Caveat: this study is now partly circular.** The world *is* a 2.5 cm TSDF, so a TSDF at 2.5 cm reproduces it
  almost exactly (ray-cast 0.10 / 1.07 cm). The grid world was circular the other way (per-cell lines).
- **Conclusions that hold in both worlds:**
  - a TSDF renders ranges far better than an occupancy grid, especially the tail (p90 6 against 72 cm at 5 cm);
  - the distance field has the widest basin;
  - the TSDF has the narrowest basin (truncation);
  - at fine cells all four match to a few mm.

## 6. Real data and realism (details in `SIM_REALISM.md`)

- **Stata reader.** `stata_reader.py` converts the bag (no ROS needed). `stata_check.py` confirmed:
  - the ground truth is the laser pose;
  - ground truth and odometry share a time base (offset 0.00 s);
  - the IMU is mounted upside down (fixed by the full /tf rotation).
- **Ground truth limits.** It is accurate to 2-3 cm (jitter 3.5 mm), so the real data can rank drift and
  robustness, not sub-centimetre accuracy.
- **The real sensor differs from the old simulator:**
  - 260 deg field of view, and an 18 ms sweep inside the 50 ms period;
  - noise of 4-14 mm, growing with range and incidence;
  - 1.8 % structured invalid returns, mixed pixels at depth edges;
  - median range 2 m;
  - a 0.275 m laser offset.
- **Stata profile.** `sim_generate.py --profile stata` (`sim_stata.py`) reproduces the sensor timing, field of view,
  noise, quantisation, invalid returns, mixed pixels, motion, odometry drift (-0.35 deg/m wheel, -0.32 deg/m
  wheel+gyro, against -0.32 / -0.30 real) and 100 Hz IMU. Not reproduced: the scene is more open than Stata (median
  range 3.9 m vs 2.0 m).
- **Per-beam timing.** Both front ends and all evaluators now read `beam_time` (per-beam timestamps) instead of
  assuming the beams spread over the whole period. The old data gives identical results (L1 0.17 cm).
- **Floor plan.** It is parsed (MITquest XML, feet), but automatic alignment to the ground-truth frame failed
  (15-20 % of points within 10 cm). It needs hand-picked correspondences.

## 7. Limitations and next steps

1. **Run both front ends on the Stata bag.** The 0.275 m laser offset is already folded into the odometry the reader
   writes. Check the beam-timing convention: is the stamp the first beam? Test it against the ground truth.
2. **Loop closure for our front end.**
   - freeze voxel blocks into submaps;
   - pose graph with verified loop closures; the C1 result shows that verification is required, and the earlier
     Cartographer audit found 22.7 % false closures on the warehouse.
3. **Coarse correlative search before ICP,** to extend the 0.25 m basin. A per-direction prior release (stiff only
   along the weak eigenvector) to get both corridor numbers.
4. **Simulator:** narrow-corridor worlds, or the aligned Stata plan as a world; material tags (glass) for structured
   invalid returns.
5. **Speed up `map_metrics` wall matching,** which is the slowest step now: brute force over all segments; with
   clutter worlds it dominates the run time.

## 8. Reproduce

```
# data (rooms world: L1 noise 2 cm; L2 5 cm + 2 % outliers + 5 % dropout; L3 10 cm + 5 % + 10 %; C1 corridor)
python3 sim_generate.py --world rooms --seed 100 --duration 140 --dt 0.05 --skew --out <dir>/nz_L1
SIM_LIDAR_SIGMA=0.05 SIM_OUTLIER=0.02 SIM_DROPOUT=0.05 python3 sim_generate.py ... --out <dir>/nz_L2
SIM_LIDAR_SIGMA=0.10 SIM_OUTLIER=0.05 SIM_DROPOUT=0.10 python3 sim_generate.py ... --out <dir>/nz_L3
python3 sim_generate.py --world warehouse --stress corridor --seed 100 --duration 140 --dt 0.05 --skew --out <dir>/nz_C1
python3 sim_generate.py --profile stata --world rooms --clutter 120 --seed 100 --duration 140 --dt 0.05 --out <dir>/nz_S1

# builds
cmake -S cpp_frontend -B cpp_frontend/build && cmake --build cpp_frontend/build
micromamba create -n carto -c conda-forge cartographer cxx-compiler cmake ninja pkg-config
micromamba run -n carto cmake -S cpp_frontend -B cpp_frontend/build_carto -DWITH_CARTOGRAPHER=ON -G Ninja
micromamba run -n carto cmake --build cpp_frontend/build_carto

# runs (each writes <dir>/reports/<run>/: report.png, grid.png, errors.csv, summary.json; --no-report to skip)
python3 cpp_frontend/run_cpp.py   <dir> L1,L2,L3,C1 [-- ct_frontend options]
python3 cpp_frontend/run_carto.py <dir> L1,L2,L3,C1                       # Cartographer defaults
CARTO_SET="<tuned statements>" python3 cpp_frontend/run_carto.py <dir> ...  # tuned (below)
python3 cpp_frontend/tune_carto.py <dir> local|global [--base "<stmts>"]  # the tuning sweep
bash map_loop_experiment.sh <cleaned_bench.bin> <path.tum> <real_seq> <out>  # 5k: simulator from map + localization
bash lifelong_experiment.sh <cleaned_bench.bin> <path.tum> <real_seq> <out>  # 5k: lifelong in a changed world
python3 plot_lifelong_sim.py <out> <png>; python3 real_lifelong.py <real_seq> <real_seq>/lifelong  # plots, real bag
python3 analyze_run.py <dir>/nz_L3 a.tum:ours b.tum:carto --out <dir>/compare_L3 --name compare_L3

# real data
python3 stata_reader.py <bag> <seq_dir> --gt <*.gt.laser.poses>
python3 stata_check.py <seq_dir>
python3 stata_realism.py <seq_dir> <sim_dir> ... --out <dir>
```

Tuned Cartographer settings (`CARTO_SET`, `;`-separated):

```
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 180
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_length = 0.2
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.min_num_points = 400
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 1.0
POSE_GRAPH.optimization_problem.huber_scale = 1.0
```
