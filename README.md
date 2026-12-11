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

## Cartographer on the simulated warehouse (single seed, 120 s)

Run: `cartographer/run.sh <sim_dir> <out_dir> <odom 0|1> <rate>` (ROS 2 Jazzy
`ros-jazzy-cartographer-ros`, installed from the unsigned ROS apt repository;
2-D lidar + IMU, optional wheel odometry). ATE is SE(3)-aligned RMSE (m); RPE is
% error per 5 m. One seed, one sequence each — **no error bars, treat as a smoke test.**

| condition | wheel odom only | Cartographer, no odom | Cartographer + odom |
|---|---|---|---|
| clean | 0.13 m / 0.40 % | 10.9 m (lidar only), 8.2 m (+IMU) / 44 % | 0.34 m / 2.4 % |
| slip | 1.31 m / 7.63 % | 10.8 m / 60 % | 0.65 m / 6.7 % |
| corridor (outer walls removed) | 0.13 m / 0.40 % (not affected) | 8.1 m / 70 % | 1.41 m / 6.5 % |

Observations (not diagnosed to root cause):
- Without odometry Cartographer drifts badly in every case. IMU on/off makes no
  difference, so it is not an IMU issue. A likely cause is lack of observability
  along the long straight aisles, but I have not tested that, and untuned
  Cartographer parameters or a bug in my bag export cannot be ruled out.
- With odometry on a clean sequence it is *worse* than the odometry it is given
  (0.34 vs 0.13 m), so on this easy sequence the lidar adds noise, not accuracy.
- Under wheel slip, odometry+lidar halves the error (1.31 → 0.65 m).
- The `corridor` condition is not yet a fair test of wheel-odometry degeneracy:
  odometry is unaffected by it, and only Cartographer degrades.
- Dropout and dynamic stresses were not run. Parameters are Cartographer
  defaults plus the settings in `backpack_2d.lua`, untuned.
