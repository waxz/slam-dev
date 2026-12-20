# From 2-D to 3-D lidar SLAM: FAST-LIO compared with our system, and how to extend (evaluation, December 2026)

No 3-D lidar recording is on this machine yet, so this is a design comparison, not a measured one. Sources: the
FAST_LIO repository README (github.com/hku-mars/FAST_LIO), its papers (FAST-LIO, arXiv 2010.08196; FAST-LIO2, IEEE
T-RO 2022), and our code.

## 1. FAST-LIO2 in one paragraph

A **lidar-inertial odometry**. A tightly coupled iterated (error-state) Kalman filter fuses every raw lidar point with
a 6- or 9-axis IMU. The IMU propagates the state between scans and, propagated backwards, undistorts each point by
its own timestamp. Each point is registered point-to-plane against a map kept in an incremental k-d tree (ikd-Tree),
with no feature extraction needed (FAST-LIO2). It runs at over 100 Hz on a laptop CPU and on ARM boards. It is
**odometry only**: no loop closure and no pose graph (companion projects add relocalization and LIVO variants). It
needs ROS 1, PCL and Eigen, and a time-synchronised IMU. It supports spinning (Velodyne, Ouster) and solid-state
(Livox) lidars. Licence: **GPL-2.0**.

## 2. Side by side

| | ours (2-D) | FAST-LIO2 (3-D) |
|---|---|---|
| sensors | 2-D lidar; wheel odometry; gyro through the odometry module (new) | 3-D lidar + IMU (required); no wheel odometry |
| state | SE(2) per scan; the sweep's start and end pose (continuous time); 3 DOF | SO(3) × R³ pose, velocity, gyro and accelerometer biases, gravity, lidar–IMU extrinsics (about 24 DOF), on the manifold |
| motion model | wheel / gyro increments with a full 3×3 covariance, stream timing, τ online (`odometry.hpp`) | IMU kinematics: propagation of mean and covariance at IMU rate |
| undistortion | per beam, from the estimated sweep motion (6 parameters, odometry prior) | per point, by IMU backward propagation |
| registration | scan to voxel map: GICP / point-to-line with voxel covariances; heading search; rescue seeds | point-to-plane on k nearest map points; iterated EKF update (several Gauss–Newton steps inside the filter) |
| map | voxel map + keyframes and submaps; free-space carving (people, ghosts) | ikd-Tree of downsampled points; the far part of the box deleted as the robot moves |
| degeneracy | detected (information ratio); along a corridor the odometry decides (`--degen-remap`) | none explicit: the IMU carries the filter through short degeneracy, long ones drift |
| back end | keyframe / submap pose graph (Ceres), loop closure (correlative branch and bound, corridor-aware pairing, free-side check), map optimisation | none |
| products | point and grid maps for localization, localization mode, lifelong maps, live viewer, benchmark | odometry and a PCD of all scans |
| real time | aces 5 Hz input; ms per scan | > 100 Hz |
| licence | ours | GPL-2.0: using its code in ours would make ours GPL |

**Where each is stronger.**
- FAST-LIO2: aggressive 6-DOF motion (handheld, UAV, legged robots), fast and simple, an IMU-tight state with biases.
- Ours: long-term consistency (loop closure, map optimisation, verification against corridors and aliasing), map
  quality for localization (free space, dynamic objects, export), the localization and lifelong modes, evaluation
  tooling. That is the part FAST-LIO does not attempt.

The two are complementary: FAST-LIO is a front end; most of our project is what sits around and after a front end.

## 3. What carries over to 3-D, and what is new

| part | carries over | new for 3-D |
|---|---|---|
| process split, fastmq topics, data loader | as is (arena topics already carry large frames) | a 3-D scan message: points with per-point time and ring |
| web viewer (viser) | as is: it is 3-D already | point colouring by height, a ground slice |
| odometry module (`odometry.hpp`) | the checks, stream timing, τ, covariance propagation | IMU preintegration in SO(3) (gravity, accelerometer bias); wheel and leg odometry as factors |
| front end (`ct_frontend`) | the structure: continuous-time sweep, voxel map with covariances, priors, rescue, degeneracy remap | SE(3) state; GICP in 3-D (small_gicp already does it; MIT); IMU undistortion; ground and plane handling |
| keyframes, submaps, pose graph (`ct_kfmap`, `ct_backend`) | the bookkeeping and the robust graph | SE(3) poses on Ceres manifolds; gravity (roll / pitch) priors from the IMU |
| loop closure | the verification logic (consistency, corridor awareness, free-side check, held candidates) | 3-D candidates: Scan Context or a bird's-eye-view descriptor (our detector list already has an `sc` slot), 3-D registration (GICP, TEASER++ for global) |
| free-space carving, lifelong | the hit / miss rules (`map_clean`, `ct_lifelong`) | 3-D ray casting in a voxel grid (OctoMap-like; ERASOR, Removert and DUFOMap are the published 3-D variants) |
| map export | PCD is already 3-D-ready | the 2-D grid as a projection of a height band (for 2-D navigation) |
| localization (`localize.py`, Loc tab) | small_gicp GICP / ICP work in 3-D unchanged; the analysis tables | a 3-D map; AMCL stays 2-D (on the projected grid) |
| evaluation (ATE / RPE, `eval_loc`, map metrics) | as is | plane thickness instead of wall thickness; 3-D datasets |
| simulator (`sim2d.py`, `map_sim`) | not for 3-D | Isaac Sim (installed for robot_world) or MARSIM for 3-D lidar + IMU |

About 6,000 lines of the core C++ are written for SE(2) (`Pose{x, y, t}`): the front end, the keyframe map and the
back end would be rewritten for SE(3), not edited. The rest of the project (topics, viewer, odometry checks,
localization, evaluation, map tools) carries over mostly as is.

## 3b. FAST-LIO-SAM: FAST-LIO2 with a pose-graph back end

[engcang/FAST-LIO-SAM](https://github.com/engcang/FAST-LIO-SAM) (read from its source, last commit 2024-10-28) adds
loop closure to FAST-LIO2 in about 840 lines of C++. It is option B below, built by someone else, so it shows what
that option costs and what it leaves out.

| | FAST-LIO-SAM | ours |
|---|---|---|
| front end | FAST-LIO2 (git submodule), unchanged | our continuous-time scan matcher |
| keyframes | every 1.5 m of travel (rotation alone never makes one) | keyframes grouped into submaps |
| odometry edges | relative pose between keyframes, fixed variances 1e-2 m², 1e-4 rad² | chain edges with a turn-aware uncertainty (`g_sig_turn`) |
| loop candidates | the nearest keyframe within 35 m (by the current estimate) and more than 30 s older | several detectors (uncertainty-scaled radius, overlap, place, `sc`) |
| verification | PCL point-to-point ICP between ±5-keyframe submaps (0.3 m voxels), correspondences up to 52.5 m; accepted if converged and fitness (mean squared distance) < 1.5 m² | correlative search with branch and bound, ambiguity and corridor tests, free-side check, held candidates confirmed by consistency |
| loop edges | variance = the ICP fitness on all six axes; no robust kernel | the match's information; Cauchy kernel on untrusted loops |
| solver | GTSAM iSAM2 (incremental) | Ceres sparse Cholesky / Gauss–Newton |
| feedback | a corrected pose is published; FAST-LIO's own map and state are not corrected | the tracker applies the back end's corrections (the live pose and scan are in the optimised frame) |
| products | PCD map, a bag for its localization package (FAST-LIO-Localization-QN), KITTI-format poses | point and grid maps, localization, lifelong, viewer, benchmark |
| licence | CC BY-NC-SA 4.0 (non-commercial); FAST-LIO2 GPL-2.0 | ours |

What it shows:

- **The architecture works as a thin layer.** A loosely coupled back end on top of an unchanged lidar-inertial
  odometry is enough to close loops. The variant FAST-LIO-SAM-QN adds global registration (Quatro) for a better ICP
  start and Nano-GICP instead of point-to-point ICP.
- **Its verification is loose:** a 52.5 m correspondence gate and a 1.5 m² fitness threshold, with no robust kernel
  and fixed odometry variances. In aliased places (corridors, repeated rooms) a wrong loop is accepted with full
  weight. Our audit of Cartographer on an aliased warehouse found 22.7 % of its loop closures false. Our corridor,
  ambiguity and consistency checks are what a 3-D back end most needs to keep.
- **The front end's map drifts.** FAST-LIO keeps registering against its own uncorrected map. After a loop the
  published pose jumps, but the next scans are still matched to the drifted map.
- **Not usable in a product** as is (non-commercial licence), but a useful reference and baseline to run beside ours.

## 4. Options

**A. 2.5-D: a 3-D lidar driving our 2-D SLAM.** Points in a height band (say 0.2–1.8 m) are collapsed into a virtual
2-D scan, keeping each point's time as the beam time. The existing pipeline then runs unchanged, and a 3-D map is
built from its trajectory. This is what Cartographer 2-D does with 3-D lidars, and it is enough for indoor AMRs on
flat floors. Effort: days. Limits: flat floors only, no 6-DOF motion; ramps and tilt are errors.

**B. An existing 3-D front end, our back end and tools.** Run a 3-D odometry as a separate process on fastmq, and
take its odometry (with covariance) into our SE(3) pose graph, loop closure, maps and localization. Candidates:
- FAST-LIO2 (GPL-2.0) or Point-LIO: as an external process only; needs ROS 1, or a ROS-free port.
- KISS-ICP (MIT, no IMU): the simplest robust baseline.
- small_gicp (MIT, already installed) as the registration core of our own.
Effort: 2–4 weeks for the SE(3) back end and loop closure; the front end is borrowed. This is the fastest way to a
complete 3-D system and to measuring where we stand.

**C. Our own 3-D front end.** Our continuous-time sweep, generalised to SE(3) (as CT-ICP does), with IMU propagation
from the odometry module and small_gicp's 3-D GICP. Effort: 1–2 months. Worth it only if B shows a gap ours can
close: for example wheel or leg odometry plus IMU on ground robots, or the degeneracy handling.

## 5. Recommendation

1. **Data first** (needed for any option): two recordings with an IMU and ground truth.
   - Newer College (Ouster OS1-64, handheld) or Hilti SLAM (several lidars, survey-grade ground truth).
   - GrandTour (ANYmal: Hesai, Livox, IMUs, legged), which ties in with robot_world's ANYmal work.
   - Cartographer's 3-D backpack (two VLP-16, IMU), already listed in `datasets.md`.

   Plus a 3-D scan message for the data loader and the viewer.
2. **A first, as a baseline** on the ground-robot datasets: it reuses everything and measures the 2.5-D limit.
3. **B next:** an SE(3) pose graph with gravity priors and Scan Context loop candidates, verified by GICP. Front end:
   KISS-ICP and FAST-LIO2 (external) for comparison. Run FAST-LIO-SAM(-QN) on the same data as the reference for
   "FAST-LIO plus a simple back end": our 3-D back end has to beat it on false loops and on map consistency.
4. **C only where B shows a gap.** The odometry module (wheels + IMU with covariance) is the piece most likely to
   matter for ground robots, where pure lidar-inertial systems ignore the wheels.

Licence rule: GPL code (FAST-LIO is GPL-2.0; check Point-LIO's and ikd-Tree's licences before use) runs as a
separate process and is never linked into ours.
