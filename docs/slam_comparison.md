# SLAM / localisation framework comparison harness

Compares **Cartographer, FAST-LIO2, LIO-SAM and Swarm-LIO2** on recorded data and
on simulated warehouse sequences, using one shared scoring code path.

**Status: scoring + simulation harness only.** None of the four frameworks is
installed or run here (no ROS, no Docker in this environment). Nothing below
reports framework results.

## What exists

| file | purpose |
|---|---|
| `evaluate.py` | TUM-file ATE (SE(3)-aligned and first-pose-aligned), RPE per N metres, completeness. Same code scores every framework. |
| `sim_generate.py` | Warehouse sequence (layout from `../26active_localization_poc`): ground truth, noisy wheel odometry, IMU, 360-ray 2-D lidar. Stress: `slip`, `dropout`, `corridor`, `dynamic`. |
| `run_baseline.py` | Scores wheel dead-reckoning under each stress as a pipeline sanity check. |
| `test_evaluate.py` | Unit tests for alignment, ATE/RPE, ray casting (`python -m pytest -c /dev/null`). |

Baseline output (wheel odometry only, 240 s, seed 0): ATE 0.40 m clean, 3.20 m with
slip; lidar-only stresses do not touch odometry, as expected.

## Which framework can run on which data

| framework | needs | recorded data | this simulator |
|---|---|---|---|
| Cartographer | 2-D or 3-D lidar, IMU (optional for 2-D), odom (optional) | yes | **yes**, 2-D lidar + IMU + odom (needs a ROS bag / Cartographer pbstream writer, not written yet) |
| FAST-LIO2 | 3-D lidar + 6-axis IMU with real dynamics | yes (e.g. S3E, SubT-MRS) | **no** — 2-D scans give a degenerate map |
| LIO-SAM | 3-D lidar with ring/time fields + 9-axis IMU (orientation) | yes, if IMU has orientation | **no**, same reason |
| Swarm-LIO2 | FAST-LIO2-style LIO + teammate detection (reflective tape) + multiple robots | only with multi-robot LiDAR data (S3E has 3 UGVs, no tape detection) | **no** |

Consequence: the simulated side can compare Cartographer against wheel/EKF
baselines only. A fair four-way comparison of the LIO systems needs either recorded
3-D data or a 3-D simulator (Isaac Sim / Gazebo / CARLA-style with a LiDAR model);
ir-sim cannot provide that.

## Plan

1. **Recorded (primary):** S3E first (3 UGVs, 16-beam LiDAR + IMU, UWB in 6 outdoor
   sequences), then SubT-MRS for degeneracy. One Docker image per framework, fixed
   commit, ROS bag replay, record `/odom`-style output to TUM, score with `evaluate.py`.
   Licences are not stated in the papers; check before redistributing anything.
2. **Simulated (stress):** add a Gazebo/Isaac warehouse for 3-D data; reuse the
   stress list above (slip, dropout, corridor degeneracy, dynamic obstacles).
   Keep ir-sim for the 2-D Cartographer and multi-robot-logic tests.
3. **Swarm-LIO2 on ground robots** needs a teammate-detection substitute (UWB or
   marker) for non-aerial platforms; this is the research gap, so treat it as a
   separate arm, not a drop-in baseline.

## Fairness rules

- Same bags, same start pose, same evaluation script and alignment reported both ways.
- No per-sequence parameter tuning; one tuned config per sensor class, tuning
  sequences disjoint from test sequences.
- Report failures (completeness < 1, divergence) instead of dropping runs.
- Multiple seeds/sequences with mean ± standard error; no single-run rankings.
- Log CPU/RAM and real-time factor.

## Known limits

Simulated lidar is noise-free in geometry apart from Gaussian range noise (no
multipath, no intensity); IMU is 2-D-derived; wheel slip is a simple model.

## Odometry sources (`irsim_devices.estimation`)

`DiffEncoderOdometry` (wheel only) and `ImuEncoderOdometry` (gyro heading, gyro bias
learned during zero-velocity periods, encoders flag slip and supply distance).
The simulator gives the wheels a 1 % calibration error, noise, and a constant
0.01 rad/s gyro bias; `slip` adds bursts where the left wheel over-travels.
The sequence starts with 3 s at rest for the bias calibration.

Odometry alone, 240 s, seed 0 (ATE m / RPE % per 5 m):

| condition | wheel only | IMU + encoder |
|---|---|---|
| clean | 24.7 / 7.1 | 0.46 / 0.60 |
| slip | 22.5 / 27.2 | 0.92 / 2.7 |

## Cartographer on the simulated warehouse (single seed, 120 s)

Run: `cartographer/run.sh <sim_dir> <out_dir> <odom 0|1> <rate> <odom|odom_imu>`
(ROS 2 Jazzy `ros-jazzy-cartographer-ros`, installed from the unsigned ROS apt
repository). 2-D lidar + IMU, with optional odometry. ATE = SE(3)-aligned RMSE (m),
RPE = % per 5 m. **One seed, one sequence: a smoke test, no error bars.**

| condition | no odometry | wheel odometry | IMU + encoder odometry |
|---|---|---|---|
| clean | 10.66 / 58.3 | 1.27 / 5.15 | 0.46 / 2.77 |
| slip | 12.15 / 60.3 | 5.56 / 40.1 | 0.54 / 3.39 |

Full table on the **same 120 s sequences** (`plot_results.py`; ATE 1st-pose = aligned
on the first pose only, i.e. includes initial-frame error):

| condition | method | ATE se3 (m) | ATE 1st-pose (m) | max err (m) | final err (m) | RPE %/5m | yaw °/5m | completeness |
|---|---|---|---|---|---|---|---|---|
| clean | odometry: wheel | 12.20 | 26.06 | 29.22 | 25.72 | 7.14 | 8.64 | 1.00 |
| clean | odometry: IMU+encoder | 0.26 | 0.46 | 0.62 | 0.59 | 0.58 | 0.23 | 1.00 |
| clean | Cartographer, no odom | 10.66 | 33.77 | 25.65 | 12.01 | 58.28 | 0.81 | 0.98 |
| clean | Cartographer + wheel | 1.27 | 2.58 | 3.11 | 2.49 | 5.15 | 1.69 | 0.99 |
| clean | Cartographer + IMU+enc | 0.46 | 0.81 | 1.03 | 0.37 | 2.77 | 0.69 | 0.99 |
| slip | odometry: wheel | 13.58 | 43.51 | 29.81 | 29.81 | 26.55 | 35.18 | 1.00 |
| slip | odometry: IMU+encoder | 0.48 | 1.03 | 1.03 | 0.69 | 2.71 | 0.23 | 1.00 |
| slip | Cartographer, no odom | 12.15 | 36.23 | 26.08 | 14.28 | 60.32 | 0.83 | 0.99 |
| slip | Cartographer + wheel | 5.56 | 10.12 | 11.55 | 9.03 | 40.11 | 10.10 | 0.99 |
| slip | Cartographer + IMU+enc | 0.54 | 1.04 | 1.13 | 0.46 | 3.39 | 0.71 | 0.99 |

Figures (`figures/`): `trajectories.png` (estimate vs ground truth per method),
`maps.png` (scans re-projected through each estimated trajectory, an accumulated
point map, not Cartographer's own occupancy grid; estimates are SE(3)-aligned to
ground truth for display).

Observations:
- Cartographer given only lidar+IMU drifts badly in both cases; the rebuilt map is
  smeared and rotated. An IMU on/off test in an earlier run made no difference.
  Weak constraint along the long straight aisles is a hypothesis, untested;
  untuned parameters or a bug in the bag export are not ruled out.
- Fused IMU+encoder odometry alone is the most accurate trajectory in every row
  (0.26 m clean, 0.48 m slip). Cartographer seeded with it is *worse* than the
  odometry it is given (0.46 / 0.54 m): in this simulator the lidar does not improve
  on good odometry. (My earlier README text suggesting otherwise compared
  different durations and was wrong.)
- Wheel-only odometry fails here (12 m): 1 % wheel-calibration error plus
  slip. Cartographer rescues it partly when clean (1.27 m) but not under slip (5.56 m).
- Dropout, dynamic and corridor stresses were not rerun with the new odometry.
  One seed: no error bars.


## Cartographer tuning (rerun with tuned parameters)

**Why:** the first runs used near-default parameters and gave poor results. Tuning
used `tune_cartographer.py` on seeds 100–101 (clean + slip, 120 s), and the choice
was checked on seeds 200–202 that were not used for tuning. Caveat: all seeds
share the same warehouse and route and differ only in sensor noise, so this
checks noise-robustness, not generalisation to other maps.

One-at-a-time screening on the tuning seeds (mean ATE m, no odometry / IMU+encoder
odometry; baseline 10.2 / 0.43):

| change | no odom | IMU+enc odom |
|---|---|---|
| `POSE_GRAPH.optimize_every_n_nodes=0` (no loop closure) | 10.8 | **0.13** |
| online correlative matching off | 17.6 | 0.64 |
| ceres translation/rotation weight x5 / x10 | 10.8 | 0.85 |
| ceres weights /10 | 7.0 | 6.1 |
| occupied_space_weight=10 | 6.9 | 6.0 |
| `max_range=12` | 4.9 | 0.83 |
| wider correlative window | 10.3 | 0.32 |
| fewer range data per submap (40) | 10.4 | 1.71 |
| finer motion filter | 8.7 | 1.68 |

Combinations: no loop closure + `max_range=12` gives 4.2 m without odometry
(8 m: 7.7, 10 m: 7.5, +wide window: 8.8; one seed varies 3.0 to 9.4, so this is
unstable). With odometry, no loop closure alone (0.13) beat adding the window (0.21)
or the window and 15 m range (0.17).

Chosen settings: odometry-aided modes use `POSE_GRAPH.optimize_every_n_nodes=0`;
the odometry-free mode adds `TRAJECTORY_BUILDER_2D.max_range=12`
(`CARTO_OVERRIDES` env var, see `backpack_2d.lua`).

Held-out seeds 200–202, clean+slip, mean ATE (m) over 6 runs per cell:

| odometry given | baseline | tuned |
|---|---|---|
| none | 11.4 | 5.3 |
| wheel | 4.6 | 0.12 |
| IMU+encoder | 0.40 | 0.12 |

**Cause found:** with identical racks, loop closure inserted false constraints.
Without odometry Cartographer still fails to track in the open start hall
(the estimate stays near the origin for the first seconds); a shorter range
helps but does not fix it, and I have not identified why. Treat the
odometry-free numbers as unresolved, not as a verdict on Cartographer.

Seed 0 with tuned parameters (first-pose alignment, same 120 s sequences):

| condition | method | ATE se3 (m) | ATE 1st-pose (m) | max err (m) | final err (m) | RPE %/5m | yaw °/5m | completeness |
|---|---|---|---|---|---|---|---|---|
| clean | odometry: wheel | 12.20 | 26.06 | 29.22 | 25.72 | 7.14 | 8.64 | 1.00 |
| clean | odometry: IMU+encoder | 0.26 | 0.46 | 0.62 | 0.59 | 0.58 | 0.23 | 1.00 |
| clean | Cartographer, no odom | 3.36 | 3.59 | 11.16 | 11.16 | 16.47 | 0.32 | 0.99 |
| clean | Cartographer + wheel | 0.02 | 0.41 | 0.09 | 0.03 | 0.47 | 0.30 | 0.99 |
| clean | Cartographer + IMU+enc | 0.02 | 0.44 | 0.08 | 0.04 | 0.43 | 0.28 | 1.00 |
| slip | odometry: wheel | 13.58 | 43.51 | 29.81 | 29.81 | 26.55 | 35.18 | 1.00 |
| slip | odometry: IMU+encoder | 0.48 | 1.03 | 1.03 | 0.69 | 2.71 | 0.23 | 1.00 |
| slip | Cartographer, no odom | 3.18 | 3.39 | 10.37 | 10.37 | 16.38 | 0.31 | 0.99 |
| slip | Cartographer + wheel | 0.23 | 0.80 | 0.73 | 0.13 | 1.38 | 0.29 | 0.99 |
| slip | Cartographer + IMU+enc | 0.24 | 0.89 | 0.77 | 0.11 | 1.41 | 0.28 | 0.99 |

Figures: `figures/trajectories.png`, `figures/maps.png` (first-pose aligned,
start marked in green).

## Official Cartographer reproduction (Deutsches Museum 2-D backpack)

Data: `cartographer_paper_deutsches_museum.bag` from Google's public Cartographer bucket
(493 MB, ROS 1; 1913 s, horizontal and vertical laser, IMU). Converted to ROS 2 with
`rosbags-convert`. Ran the unmodified `backpack_2d.lua` + `backpack_2d.urdf` through
`cartographer_offline_node` (the node `offline_backpack_2d.launch.py` starts; `ros2
launch` is not installed here), then Cartographer's own tools:

| step | result |
|---|---|
| offline run | completed, 98 MB `.pbstream`, coherent map with closed loops (`figures/official_deutsches_museum_map.png`) |
| `cartographer_autogenerate_ground_truth` | 7571 relations, 42 outliers ignored |
| `cartographer_compute_relations_metrics` | abs. translational error 0.0199 ± 0.0157 m; abs. rotational error 0.121 ± 0.126 deg |

Caveats: the relations are generated from the pose graph itself (Cartographer's
self-consistency check), not from an independent ground truth; the official
relations file is not publicly downloadable, so I could not compare with
published numbers. This validates the install and the pipeline, not the
accuracy claims.

**Differences between the official setup and my simulated benchmark**

| | official demo | my simulator |
|---|---|---|
| laser | ~36 Hz scan matching (10 subdivisions of 40 Hz scans) | 10 Hz |
| IMU | 250 Hz | 10 Hz |
| config | Cartographer defaults + `num_accumulated_range_data=10`; correlative matching off | I turned correlative matching on and optimised every 30 nodes |
| environment | real museum, rich geometry | repeated identical racks, long straight aisles |

**Test of the rate hypothesis:** I regenerated the simulation at 40 Hz (`--dt 0.025`,
seed 100, 120 s) and ran an official-defaults config (`official_like.lua`) and my
tuned configs (ATE m, SE(3)-aligned / first-pose aligned):

| config | odometry | ATE | first-pose ATE |
|---|---|---|---|
| official defaults | none | 8.15 | 27.0 |
| my tuned (no loop closure, 12 m) | none | 8.54 | 22.0 |
| my first baseline | none | 8.09 | 28.0 |
| official defaults | IMU+encoder | 0.84 | 7.0 |
| tuned (no loop closure) | IMU+encoder | **0.03** | 0.42 |

Higher rate did **not** fix the odometry-free failure; the official defaults still
leave the estimate at the start for >20 s while the robot drives about 18 m. What
that suggests, untested: the long aisle (wall on one side, rack faces on the other
with only 2 m gaps) leaves translation along the aisle unobservable to lidar, i.e.
degeneracy in the simulated route, not a bug in the setup. A test with a route
through feature-rich space (or a museum-like map) would confirm. With odometry,
the tuned no-loop-closure config again beats the official defaults (0.03 vs 0.84 m),
consistent with false loop closures between identical racks.

## Feature-rich "rooms" world, official defaults

`sim_generate.py --world rooms`: three rooms joined by doorways (`rooms_world.py`),
boxes, columns, slanted obstacles and a triangle; one closed lap of 118 m through
both doors (route clearance >= 0.58 m). 40 Hz, 140 s. Cartographer ran with its
unmodified defaults (`official_like.lua`; no tuning, correlative matching off).
Same noise model as the warehouse; seeds differ only in sensor noise.
ATE m (SE(3)-aligned / first-pose aligned) and completeness:

| world | odometry | seed | ATE | first-pose ATE | completeness |
|---|---|---|---|---|---|
| warehouse (aisles) | none | 100 | 8.15 | 27.0 | 0.99 |
| rooms | none | 100 | 1.88 | 9.54 (max 13.1) | 0.99 |
| rooms | none | 101 | 0.22 | 1.01 (max 1.8) | 0.92 |
| warehouse | IMU+encoder | 100 | 0.84 | 7.0 | 0.99 |
| rooms | IMU+encoder | 100 | 0.35 | 0.48 | 0.99 |
| rooms | IMU+encoder | 101 | 0.35 | 0.47 | 0.99 |

(`figures/rooms_trajectories.png`.)

What this does and does not show:
- Without odometry, defaults work far better in the feature-rich world than in
  the warehouse (first-pose ATE 1.0-9.5 m against 22-28 m), which supports the
  explanation that the warehouse aisles, not the simulator or Cartographer
  setup, cause most of the failure.
- It is not reliable: seed 100 still loses track and jumps (max error 13 m),
  seed 101 tracks but only starts publishing after about 7 m of motion
  (completeness 0.92, so its first-pose alignment is at a later pose). Two
  seeds that differ only in noise give very different outcomes, so lidar-only
  tracking is fragile even here.
- With IMU+encoder odometry the defaults give 0.35 m in the rooms world and
  0.84 m in the warehouse, consistent with the warehouse's identical racks causing
  false loop closures (disabling loop closure there gave 0.03 m).
- Two seeds and one route: no error bars; the claim is a consistent direction,
  not a measured effect size.

## Motion skew and wall-thickness metrics

**Skew:** `sim_generate.py --skew` casts beam j of each scan from the true pose at
`t + (j/N) * scan_period` (sweep = one scan period), so a moving robot produces
the skewed, thickened walls of a real spinning/sweeping lidar. The bag exporter
then sets `time_increment` so Cartographer can unwarp points itself.
Default (no flag) keeps the old instantaneous scans.

**Metrics** (`map_metrics.py`): scan hits are projected through a trajectory
(ground truth or an estimate), rigidly aligned to the known walls by trimmed
2-D ICP so a global offset does not count, then scored against the true wall
segments: `thickness_med/p90` (p95-p5 of perpendicular offsets per wall),
`rmse`, `ghost_frac` (>0.15 m from every wall) and `double_frac` (hits 0.08-0.40 m
off their wall). `--deskew` re-projects each beam with the trajectory pose at its
own sweep time (classical pose-based motion compensation).
Noise floor at 2 cm range noise: thickness about 0.05 m, ghost 0.

Validation with ground-truth poses (60 s, tests in `test_map_metrics.py`):

| world | scans | thickness med / p90 | ghost | double |
|---|---|---|---|---|
| warehouse | no skew | 0.050 / 0.057 | 0.000 | 0.000 |
| warehouse | skew, raw | 0.156 / 0.290 | 0.028 | 0.105 |
| warehouse | skew, deskewed with true poses | 0.050 / 0.058 | 0.000 | 0.000 |
| rooms | no skew | 0.056 / 0.060 | 0.000 | 0.000 |
| rooms | skew, raw | 0.211 / 0.287 | 0.070 | 0.149 |
| rooms | skew, deskewed with true poses | 0.056 / 0.060 | 0.000 | 0.000 |

Skew triples wall thickness and makes ghost walls; deskewing with the true
trajectory restores the noise floor. In straight motion skew shifts hits
*along* walls (not visible to thickness); the effect comes mostly from turns.

First estimates (rooms world, seed 100, 10 Hz scans, 140 s, Cartographer official
defaults with IMU+encoder odometry, one run each, raw projection):

| data | trajectory | ATE (m) | thickness med | rmse | ghost | double |
|---|---|---|---|---|---|---|
| no skew | odometry IMU+enc | 0.36 | 0.296 | 0.147 | 0.416 | 0.616 |
| no skew | Cartographer | 0.25 | 0.372 | 0.155 | 0.398 | 0.743 |
| skew | odometry IMU+enc | 0.20 | 0.236 | 0.146 | 0.32 | - |
| skew | Cartographer | - | 0.493 | 0.178 | 0.53 | - |
| skew | Cartographer, pose-deskewed | - | 0.461 | 0.166 | 0.48 | - |

Reading: (1) the thickness metric is very sensitive to small drift: even 0.2-0.4 m
ATE gives 30-40 % ghost hits, so it measures local consistency much more strictly than
ATE; (2) on skewed data Cartographer's map is much worse than the odometry it
was given (ghost 0.53 vs 0.32) although its ATE is similar, i.e. skew hurts its
scan matching, even though Cartographer unwarps with its own extrapolator;
(3) deskewing Cartographer's output with its own trajectory barely helps
(0.493 to 0.461): its pose error, not the skew in the projection, dominates.
The skew Cartographer rows were corrected after fixing a first-pose alignment bug (late-starting estimates were pinned to the wrong reference pose); figures in `figures/report/`. One seed and one run each, the flat and skew odometry rows come from different
noise draws: no error bars. The noise-free reference for these conditions is
the ground-truth rows above.

## Why the Cartographer map was messy (diagnosis)

The Cartographer maps and tables above (TF-recorded trajectories, 10 Hz IMU) were
degraded by the benchmark setup, not by Cartographer. Controlled runs on the rooms
world, seed 100, flat scans, 140 s, official-default parameters
(`cartographer/diag.lua`, node poses read from the pbstream, `run_offline.sh`):

| variant | ATE (m) | thickness med (m) | ghost |
|---|---|---|---|
| ground-truth poses (noise floor) | 0 | 0.054 | 0 % |
| old: TF `map->base_link`, IMU off, GT as odometry | 0.23 | 0.399 | 36 % |
| node poses, 10 Hz IMU, GT as odometry | 0.017 | 0.145 | 6 % |
| node poses, 100 Hz IMU, GT as odometry | 0.003 | 0.056 | 0.4 % |
| node poses, 100 Hz IMU, IMU+encoder odometry | 0.009 | 0.060 | 0.4 % |
| node poses, 100 Hz IMU, wheel odometry | 0.009 | 0.060 | 0.4 % |
| skewed scans, IMU+encoder odometry: raw / deskewed with its poses | 0.012 | 0.188 / 0.061 | 7 % / 0.4 % |

Causes, in order of effect:

1. **IMU rate (simulator setting).** The sim emitted one IMU sample per 10 Hz scan.
   Cartographer's `ImuTracker` holds each angular velocity until the next sample, so
   yaw lags by half a sample (0.05 s): 4 deg at 75 deg/s turns. Fix: `IMU_UP=10`
   in `export_bag.py` (100 Hz; the gyro is constant within a sim step, so this adds no
   information).
2. **Evaluation (harness).** `record_tum.py` polled the extrapolated TF at arbitrary
   times; at turns that adds lag and jitter of the same size. The trajectory should be
   the optimised node poses stamped at scan time (`pbstream_nodes.py`). The official
   offline demos do the same.
3. Not causes: TF tree (everything is `base_link`, identity), topic names and frames,
   lidar beam count (1440 beams, no noise: no change), scan stamps, and the Cartographer
   parameters (defaults suffice, no loop-closure tuning needed).

Still failing: with **no odometry** Cartographer diverges from the first metres in this
world (flat 100 Hz IMU: yaw error 24 deg rms; 1440 noise-free beams: ATE 2.8 m; IMU off:
11.7 m). That is a separate problem (local scan matching without a motion prior), not
yet diagnosed. Odometry-aided results from the older tables should be re-run with the
setup above before being compared with other methods.

## Simulator vs the official bag: why our odometry-free map was messy

The official Deutsches Museum bag gives a clean map with Cartographer's stock
`backpack_2d.lua`. Our simulator did not, without odometry. Measured properties
(bag read from the ROS 2 conversion):

| property | official bag | our sim (old) | our sim (now) |
|---|---|---|---|
| lidar beams / angular step | 1079 / 0.25 deg (270 deg FoV) | 360 / 1 deg | 1440 / 0.25 deg |
| scan rate | ~38 Hz messages (10 subdivisions) | 10 Hz | 20 Hz (`--dt 0.05`) |
| IMU rate | ~169 Hz | 10 Hz (one per scan) | ~100 Hz (repeated per step) |
| motion per scan at 1 m/s | ~3 cm | 10 cm | 5 cm |

Ablation, rooms world, seed 100, Cartographer official defaults, no odometry,
node poses (`run_offline.sh`). "x at 8 s" is the estimated x travel while the true
robot moved 5.0 m along the first straight:

| change | result |
|---|---|
| old sim (360 beams, 10 Hz) | stuck at the start (x 0.0 at 8 s), ATE 9-14 m |
| lower speed (0.3 m/s) or 40 Hz scans, 360 beams | still stuck at start; ATE 1.4 / 0.4 m |
| noise-free or range 60 m, 360 beams, 100 Hz | stuck at start |
| 1440 beams, 100 Hz | start works (x 5.14 at 8 s) |
| 1440 beams, 10 Hz | start works in a 12 s test but later diverges (ATE 3.6 m); online correlative matching 1.1 m |
| **1440 beams, 20 Hz** | **ATE 0.018 m, thickness 0.063 m, ghost 0.7 %** |
| 1440 beams, 40 Hz | ATE 0.007 m, thickness 0.059 m, ghost 0.7 % |

So two simulator settings broke Cartographer's local scan matcher: an angular
resolution four times coarser than a real lidar (hits on distant walls are spaced
0.17 m apart, which the 0.05 m probability grid cannot interpolate, so sliding along
a wall is invisible), and 10 cm of motion per scan, beyond the Ceres matcher's
capture range when there is no odometry prior (the official demo moves ~3 cm per
scan). Neither is a Cartographer parameter. `sim_generate.py` now defaults to 1440
beams and 20 Hz and `export_bag.py` to a ~100 Hz IMU.

Defaults with the new sim (140 s rooms lap, seed 100, no tuning):

| data | odometry | ATE (m) | thickness raw / deskewed (m) | ghost raw / deskewed |
|---|---|---|---|---|
| flat | none | 0.018 | 0.063 | 0.7 % |
| flat | IMU+encoder | 0.008 | 0.059 | 0.6 % |
| skew | none | 0.027 | 0.136 / 0.068 | 4.6 % / 1.5 % |
| skew | IMU+encoder | 0.009 | 0.118 / 0.060 | 3.7 % / 0.7 % |

Skew now shows as a clean, removable effect: deskewing with Cartographer's own poses
brings the map back to the noise floor (0.054 m). One seed, one run each.

### Ghost points near walls were a motion-filter artifact, not scan matching

Cartographer's motion filter (default: new node every 0.2 m, 1 deg or 5 s) gives no pose to
the scans it drops, so a map built by interpolating between nodes smears: 14.8 % of hits
more than 10 cm from a wall, median 5.5 cm. Disabling the filter (`CARTO_NOFILTER=1`, now
the default in `run_offline.sh`) gives every scan its own matched pose:

| run (flat, rooms, seed 100) | ATE rms | hits >10 cm from wall | median | thickness |
|---|---|---|---|---|
| no odometry, filter on, interpolated | 9.2 cm | 14.8 % | 5.5 cm | 0.063 |
| no odometry, pose per scan | 1.0 cm | 0.5 % | 1.2 cm | 0.059 |
| IMU+encoder, pose per scan | 0.5 cm | 0.4 % | 1.1 cm | 0.056 |
| skewed, no odometry, raw / deskewed | 1.4 cm | 6.0 % / 0.5 % | 2.2 / 1.4 cm | 0.124 / 0.063 |

Ground-truth poses give 0 % and 1 cm. Figure: `figures/cartographer_corrected.png`.

## Full warehouse coverage (`--world warehouse_full`)

The robot serpentines through all five aisles (242 m, 250 s) and every rack and wall is
seen. 1440 beams, 20 Hz, official-default Cartographer, pose per scan, seed 100:

| run | ATE rms | thickness med | ghost |
|---|---|---|---|
| no odometry, loop closure on | 1.17 m | 0.336 | 36 % |
| IMU+encoder, loop closure on | 1.00 m | 0.283 | 33 % |
| no odometry, loop closure off | 0.27 m | 0.212 | 17 % |
| IMU+encoder, loop closure off | 0.17 m | 0.165 | 15 % |

Loop closure is the main cause of the large error: the racks and aisles are nearly
identical, and false constraints pulled the path up to 4 m sideways into the wrong aisle.
Without it the shape is right but 15-17 % of hits are still ghosts, because the long
parallel aisles do not constrain motion along the aisle (visible as smeared rack faces).
Figures: `figures/warehouse_full_maps.png` (loop closure on) and
`figures/warehouse_full_maps_noloop.png`.

### Improving Cartographer on the full warehouse

Screening on `warehouse_full` (seed 100, loop closure off, pose per scan, `CARTO_SET`
overrides in `cartographer/diag.lua`):

| change | ATE | thickness med | ghost |
|---|---|---|---|
| baseline (IMU+encoder odometry, defaults) | 0.170 m | 0.165 | 15.1 % |
| loop closure on, stricter thresholds | 2.01 m | 0.394 | 42 % (false matches) |
| max_range 12 m | 1.04 m | 0.373 | 60 % |
| ceres translation 50 / rotation 100; occupied_space_weight 5 | 0.19 / 0.18 m | 0.18 / 0.16 | 20 % / 16 % |
| gyro bias removed from the bag (`IMU_BIAS=0.01`) | 0.135 m | 0.125 | 12 % |
| + submaps of 45 / 200 range data (default 90) | 0.53 / 0.069 m | 0.19 / 0.077 | 25 % / 1.4 % |
| + submaps of 400 / 800 range data | 0.034 / **0.022 m** | 0.060 / **0.053** | 0.1 % / **0 %** |
| no odometry, bias removed, submaps 200 / 400 | 0.074 / **0.046 m** | 0.085 / 0.067 | 1.4 % / 0.2 % |

Two findings. (1) Cartographer does not estimate gyro bias, so a 0.01 rad/s bias is a
rotation prior error on every scan; correcting it in the data helps modestly. (2) The
default 90-scan (4.5 s) submaps let yaw error from each end-of-aisle U-turn lock into a
submap; long submaps (up to a whole aisle pair) match each scan against a much larger,
consistent map and remove nearly all of it. The cost is that, with loop closure off, the
run is effectively one large scan-to-map match; memory and compute grow with submap size.
In the rooms world the same settings give ATE 1.4-1.5 cm, thickness 0.058-0.061, ghost
0.3-0.4 %, i.e. no regression. Figure: `figures/warehouse_full_maps_tuned.png`.
Command: `IMU_BIAS=0.01 CARTO_NOLOOP=1 CARTO_SET="TRAJECTORY_BUILDER_2D.submaps.num_range_data=800" CARTO_CONFIG=diag.lua cartographer/run_offline.sh ...`
(one seed, one run each).

## Cartographer without IMU or odometry, under skew and heavy lidar noise

Rooms world, seed 100, 140 s, 1440 beams, 20 Hz. Noise levels (`sim_generate.py`:
`SIM_LIDAR_SIGMA`, `SIM_OUTLIER` = random-range returns, `SIM_DROPOUT` = lost beams,
`--skew`). Cartographer: IMU off (`CARTO_IMU=0`), no odometry, loop closure off,
**online correlative scan matching on** (`CARTO_CSM=1`). Thickness is after deskewing with
Cartographer's own poses (L1-L3); "floor" is the same metric with ground-truth poses.

| level | noise, skew | ATE | thickness (floor) | ghost (floor) |
|---|---|---|---|---|
| L0 | 0.02 m, no skew | 0.9 cm | 0.058 (0.055) | 0.3 % (0) |
| L1 | 0.02 m, skew | 1.8 cm | 0.066 (0.055) | 0.6 % (0) |
| L2 | 0.05 m, skew, 2 % outliers, 5 % dropout | 4.6 cm | 0.172 (0.139) | 3.8 % (2 %) |
| L3 | 0.10 m, skew, 5 % outliers, 10 % dropout | 1.34 m (fails) | 0.661 (0.283) | 87 % (12 %) |
| L3, map grid 0.1 m | same | **0.117 m** | 0.374 (0.283) | 22 % (12 %) |

- Without the IMU the default Ceres-only matcher diverges on every level, even clean
  (L0: ATE 37 m): it cannot follow the fast turns without a gyro prior. The correlative
  matcher fixes that (L0 37 m -> 0.9 cm).
- Submaps of 400 scans are no better here (L0-L2 similar, L3 24 m).
- At L3 range noise (10 cm) exceeds the 5 cm grid cell; a 0.1 m grid
  (`TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution=0.1`) restores tracking.
  Voxel filter 0.1 m and the adaptive voxel filter did not (18-26 m).
One seed, one run each.

## Learned scan matcher: realism, real-time transfer and physics (evaluation)

Three questions: can the simulator generate training data of realistic diversity, can a
model trained offline on it run in real time on real data, and can the physics sit inside
the model instead of being regressed. Scripts: `realism_report.py`, `learned_matcher.py`
(`run --real`), `cov_calibration.py`, `extract_real_scans.py`. Real data is the first 180 s
of the official Deutsches Museum bag (1079 beams, 270° FoV, ~38 Hz).

**1. Data realism and diversity.** Range noise by distance (σ, cm, from the second
difference of adjacent beams) is not what our simulator produces:

| range [m]  | 0.3–2 | 2–5 | 5–10 | 10–20 | 20–60 |
|------------|-------|-----|------|-------|-------|
| real lidar | 0.5   | 0.6 | 0.8  | 1.0   | 1.5   |
| sim L0     | 2.0   | 2.0 | 2.0  | 2.0   | –     |
| sim L2/L3  | 5 / 10 | 5 / 10 | 5 / 10 | 5 / 10 | – |

The real sensor is 4× quieter up close, and its noise grows with range; we use a constant,
larger σ. Real scans have 0 % invalid beams and ~1 isolated spike per 1000 beams; our L2/L3
levels have 6–11 % invalid and 20–60 spikes per 1000. So L2–L4 are stress tests, not a
description of this lidar; a realistic generator needs range-dependent σ, incidence-angle
and mixed-pixel effects, calibrated per sensor. Scene geometry is a better match: using
Fisher-information features (translation-information condition number, normal-direction
entropy, number of line points), 96.7 % of real museum frames fall inside the
training-world distribution (rooms 100 %, warehouse 97 %). The training worlds are slightly
more degenerate than the real museum (median log10 condition 0.40 vs 0.18), which is the
safe direction. Limits: this is one real environment, and the check is on summary features,
not on appearance.

**2. Offline training, real-time on real data.** Inference on one CPU thread: 1.6 ms raster
+ 4.9 ms network per iteration, 13 ms per scan with two iterations (2 M parameters), so
roughly 75 scans/s, above the 38 Hz scan rate of the real lidar. The model never saw this
sensor: beams are converted to points (range, angle), so any beam layout works. Run as a
front end only (constant-velocity prior, last 15 scans as submap, no loop closure, 19 Hz) on
the real bag against the official Cartographer node poses as pseudo ground truth:

| front end (180 s, real data) | 10 s-window relative translation error median / p90 | ATE |
|---|---|---|
| constant-velocity prior only | 7.63 / 11.49 m | 24.9 m |
| learned matcher | **0.66 / 1.50 m** | 5.5 m |

It is a large improvement over the prior, but nowhere near Cartographer itself: the front end
drifts (there is no global constraint, and a scan-to-recent-scans matcher accumulates
error), the reference is itself an estimate, and this is one sequence. In simulation
the same front end reaches 0.83 m ATE on 140 s of the rooms world at L0 and 0.82–0.86 m at L2/L3: it is
insensitive to noise level, but drifts at a similar rate. The 1 cm ATE of Cartographer with
correlative matching on the same data is out of reach for this model as a replacement; the
intended role is a robust odometry/prior and a covariance for the pose graph (not yet
integrated into Cartographer).

**3. Physics inside the model.** Calibration of the learned uncertainty against the analytic
point-to-line Gauss–Newton covariance σ²(ΣJJᵀ)⁻¹ (J = [nₓ, n_y, p×n], same scan), 400 held-out
synthetic samples:

| axis | z-std learned | z-std analytic | rank corr. of log σ |
|---|---|---|---|
| x | 1.95 | 4.40 | 0.29 |
| y | 1.98 | 4.19 | 0.30 |
| yaw | 1.22 | 4.75 | 0.08 |

(z-std of 1 is calibrated.) Both are over-confident. The analytic covariance is much more so
because it ignores skew, outliers and prior error, while the learned σ absorbs them. But the
learned σ barely follows the geometry (rank correlation 0.08–0.30 with the analytic value),
so the network has not learned degeneracy from physics, which is why it should not be left to
regression. Design that follows: compute the information matrix analytically and give it
to the network as an input and as the covariance's structure (learned scale
factor times analytic shape); keep a differentiable Gauss–Newton layer for the solve and let
the network supply only per-beam weights and noise scale; add SE(2) rotation augmentation or
an equivariant backbone; put the velocity in the optimisation for deskew. None of these is
implemented here.

## Where the bottleneck is: global map refinement (loop-closure constraints)

Learned odometry is not needed here (Cartographer already has IMU and wheel odometry). Tools:
`cartographer/constraint_audit.py` (every constraint in a `.pbstream` scored against ground truth),
`cartographer/pose_graph_replay.py` (re-solve the same graph with different constraint sets),
`plot_global_refinement.py` (`figures/global_refinement.png`). Setup: full warehouse, default
Cartographer loop closure, IMU + odometry, gyro bias removed.

**The local part is accurate; the global part is not.** The 9 868 intra-submap constraints
have a median error of 1.4 cm (p99 4.2 cm). Of the 19 321 inter-submap (loop-closure) constraints,
**4 377 (22.7 %) are false** (>0.3 m or >5° off the true relative pose). The correct ones
are very good (median error 2.6 cm); the optimiser keeps them (residual 1.7 cm). The false ones
have almost no rotation error and sit at translation errors of **4 m and 8 m**, the rack pitch:
the scan matches the submap perfectly, one aisle over (perceptual aliasing in a repetitive
scene). Final node error is then up to 3.7 m on the stretches of the route that lead into
aliased aisles, while loop closure off gives 0.13 m.

**Why the optimiser cannot reject them.** Loop-closure constraints carry a fixed weight
(translation 1.1e4, rotation 1e5) and a Huber loss with scale 10. Beyond about 10 cm of
residual Huber is linear, so every false constraint keeps a constant pull however wrong it is, and
there are thousands of them, all mutually consistent (they are the same shift repeated).
23 false constraints are kept by the final graph (residual <0.5 m) and 2 282 have a final
residual <3 m, i.e. they are partly absorbed. The score threshold at constraint creation does not
separate them from true ones.

**What fixes it.** Re-solving the same graph (my own solver, so the Cartographer-like case is 1.65 m
rather than the 1.02 m Cartographer itself got):

| constraint set | loop closures kept (false) | ATE |
|---|---|---|
| loop closure off | 0 | 0.149 m |
| all constraints, Huber 10 (Cartographer-like) | 19 321 (4 377) | 1.646 m |
| all constraints, Cauchy loss | 19 321 (4 377) | 2.887 m |
| oracle: false removed | 14 944 (0) | **0.042 m** |
| gate: measured vs loop-closure-free prediction < 1 m | 14 970 (26) | **0.042 m** |
| gate < 2 m / < 3 m | 15 042 (98) / 15 051 (107) | 0.114 / 0.076 m |

A robust loss alone does not help, since the false constraints agree with each other; verifying
loop closures against the loop-free graph does: true loop closures deviate from its prediction by
0.01 m (median, p99 0.32 m), false ones by 3.9 m (median). With correct loop closures the
result (0.042 m) is 3.5 times better than loop closure off, so loop closure is worth having
when it is verified. Limits: one world and one drift level; the gate works because the
loop-free drift here (0.15 m) is much smaller than the 4 m aliasing period. With drift near the
period, a fixed gate fails, and verification needs the geometry itself (e.g. rejecting matches
that are also good at other offsets, consistency between multiple loop closures, or
a verification step that sees more than one local submap). That is the direction a learned or
geometric verifier should take.
