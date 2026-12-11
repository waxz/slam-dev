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
