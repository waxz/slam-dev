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

Observations:
- Cartographer given only lidar+IMU drifts badly in both cases. Toggling the IMU made
  no difference in an earlier run. Likely cause is weak constraint along the long
  straight aisles, but this is untested; untuned parameters or a bug in the bag
  export are not ruled out.
- With IMU+encoder odometry it is the best (0.46 / 0.54 m). Under slip the
  wheel-only odometry degrades Cartographer to 5.56 m; the fused source keeps it
  at 0.54 m.
- In the clean case Cartographer + IMU/encoder (0.46 m) is no better than that
  odometry alone (0.46 m, 240 s run; a 120 s odometry-only score was not taken),
  so these runs do not show the lidar improving on good odometry.
- Under slip, lidar-corrected output (0.54 m) beats the odometry alone (0.92 m,
  240 s) but the durations differ, so treat it as indicative only.
- Dropout, dynamic and corridor stresses were not rerun with the new odometry.
