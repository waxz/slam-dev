# 3-D lidar-inertial SLAM on fastmq: a FAST-LIO-class front end without ROS, diagnostics, a baseline back end (design, December 2026)

**The request:** reproduce FAST-LIO without ROS, on our fastmq architecture, with our event diagnostics log, and add
a simple back end as a baseline. This note reviews that plan, changes it where needed, and defines the pieces and
milestones before any code is written. Background: [lidar_3d_extension.md](lidar_3d_extension.md) (FAST-LIO2 and
FAST-LIO-SAM compared with our 2-D system), [process_split.md](process_split.md) (fastmq topics, M0–M2 done),
[odometry_module.md](odometry_module.md).

## 1. What changes in the plan, and why

| the plan as asked | problem | changed to |
|---|---|---|
| "reproduce FAST-LIO" | FAST-LIO, ikd-Tree, IKFoM and Faster-LIO are **GPL-2.0**. Copying or linking them makes our code GPL. Our repositories have no licence yet, so that choice would be made by accident | **two tracks.** `lio_ref`: the original FAST-LIO2, built without ROS in its own GPL directory and process, behind a thin fastmq adapter, as the **reference** only. `lio`: our own implementation **from the papers**, on MIT / BSD libraries (Eigen; small_gicp's incremental voxel map instead of ikd-Tree; our own on-manifold filter instead of IKFoM) |
| start with the code | no 3-D recording with an IMU is on this machine; without data nothing can be checked | **data first**: a ROS-free bag converter and a 3-D loader on fastmq (milestone L0) |
| "add our event log" | the 2-D events are JSON lines written by the SLAM process. At lidar rates with 3-D content that is the slow path the process split removed, and it says too little about why a filter failed | **binary diagnostics on broadcast topics** (one record per scan, versioned), turned into `events.jsonl` by a recorder process. Health rules raise warning events. The same records live and in replay |
| "a simple back end" | FAST-LIO-SAM's simple back end (nearest keyframe, point-to-point ICP, fitness < 1.5 m², 52.5 m gate, no robust kernel, fixed variances) accepts wrong loops in aliased places, and its front end keeps a drifted map | **simple, but with the checks that matter**: covariance-weighted odometry edges, candidates from position uncertainty and a place descriptor, GICP verification with overlap / degeneracy / consistency tests, a robust kernel. Its loops are scored against ground truth from the start |
| (implicit) one process | a filter bug and a back-end bug look alike in one process; replay must reproduce a run exactly | **separate processes on queue topics, stamp-merged replay**, so a run is reproducible byte for byte, as M2 is for the 2-D front end. The reference and our front end can run side by side on the same stream |

## 2. Architecture

```
                         queue topics (replay: deterministic, back-pressure)          broadcast topics (never block)
 ┌───────────┐  sensor.meta ┌────────────┐  lio.odom ────────────────────────────────┐
 │ loader3d  │  sensor.imu  │    lio     │  lio.diag  (per-scan diagnostics) ────────┤
 │ (replay)  │─ sensor.lidar┤ (ours) or  │  lio.scan  (decimated, map frame) ────────┤──► recorder ─► events.jsonl,
 │ or driver │  sensor.odom │  lio_ref   │                                            │                run bag
 └───────────┘  (wheel, opt)└─────┬──────┘                                            ├──► web UI (3-D view, panels)
                                  │ lio.keyframe (arena, queue: cloud + pose + cov)   │
                                  ▼                                                   │
                            ┌────────────┐  slam.poses, slam.loop, slam.diag ──────────┤
                            │  backend   │  slam.correction (map ← odom) ─────────────┘
                            └────────────┘          (optional back to lio: re-anchor its local map)
```

- **One stream, any front end.** `lio` and `lio_ref` read the same `sensor.*` topics and publish the same `lio.*`
  topics. The back end, the recorder and the web UI do not know which one runs. Two front ends can run at once on
  two prefixes for an A/B comparison.
- **Large data over arenas, small over inline topics.** A 64-beam frame is about 130 k points × 20 bytes, roughly
  2.6 MB: arena (single subscriber). Keyframe clouds for the back end: arena, queue. The web UI gets a decimated
  scan (≤ 64 KB inline, about 3,000 points) and submap clouds when they change, as the 2-D viewer does.
- **Back-pressure only on the sensor side**, as in process_split: `sensor.*` and `lio.keyframe` are queue topics;
  everything to the web UI and the recorder is broadcast.

### Topics and messages

| topic | kind | payload |
|---|---|---|
| `sensor.meta` | queue, inline | lidar model, rings, scan period; IMU rate and units; extrinsic lidar→IMU (R, t); time offset; dataset name |
| `sensor.imu` | queue, inline 256 B | stamp, gyro xyz (rad/s), accel xyz (m/s²), flags |
| `sensor.lidar` | queue, arena | stamp of the sweep start, point count; per point x, y, z (f32), time offset (f32, s), intensity (u16), ring (u16) |
| `sensor.odom` | queue, inline | the wheel odometry stream (as the 2-D `sensor.odom`; odometry.hpp checks it) |
| `lio.odom` | broadcast, inline | scan end stamp; pose (p, q); velocity; gyro / accel bias; 6×6 pose covariance (from the filter's P) |
| `lio.diag` | broadcast, inline | the diagnostics record (section 4) |
| `lio.scan` | broadcast, inline | decimated undistorted scan in the map frame (int16 cm) |
| `lio.keyframe` | queue, arena | keyframe id, stamp, pose, 6×6 covariance of the motion since the previous keyframe, cloud (body frame, voxel 0.2–0.5 m) |
| `slam.poses` | broadcast | optimised keyframe poses (after each solve) |
| `slam.loop` | broadcast | each candidate and its outcome (accepted, rejected by which test), the match's information |
| `slam.diag` | broadcast | solve time, iterations, residuals, robust weights, graph size |
| `slam.correction` | broadcast | T(map ← odom) after each solve |

Message structs live in one header (`lio_msgs.hpp`, standard layout, little-endian) with matching numpy dtypes, as
`sensor_topics.hpp` does for 2-D. Every struct carries a version number.

## 3. The front end (`lio`): FAST-LIO2's method, our implementation

From the papers (FAST-LIO, arXiv 2010.08196; FAST-LIO2, T-RO 2022), nothing copied:

| step | method | library |
|---|---|---|
| state | p, R ∈ SO(3), v, b_g, b_a, g (S² or fixed norm), optionally the lidar–IMU extrinsic; error state on the manifold (boxplus / boxminus) | Eigen; our own small manifold helpers (SO(3) exp / log, Jacobians) |
| propagation | IMU kinematics at IMU rate, mean and covariance (F P Fᵀ + G Q Gᵀ) | |
| undistortion | backward propagation: each point moved to the sweep end by the IMU poses at its time | |
| map | an incremental voxel map with nearest-neighbour search (the role of ikd-Tree): small_gicp's `IncrementalVoxelMap` (MIT, an iVox-style hash map) or our own; points outside a box around the robot dropped | small_gicp |
| update | point-to-plane residuals on k = 5 neighbours (plane fit, rejected if not planar); iterated EKF update (Gauss–Newton steps inside the filter until the state change is small, then the covariance update) | |
| initialisation | static start: gravity and gyro bias from the first second of IMU | |

Ours from the start, because the 2-D work showed they matter:
- **Diagnostics in the loop** (section 4): the iteration count, the effective point count, the degeneracy of the
  update's information (6 eigenvalues) and the filter's innovation, per scan.
- **Odometry module inputs:** the IMU stream goes through the same checks as the wheel stream (gaps, out of order,
  saturation, stamp jumps). Wheel odometry, when present, is a later extra measurement (L6), with the covariance from
  `odometry.hpp`.
- **Determinism:** one thread per process for the filter; a scan is processed once the IMU has passed its end (the
  causal query of odometry.hpp). Replay is then byte-reproducible.

**Acceptance against the reference:** on the same recordings, `lio` within 10 % of `lio_ref`'s ATE and RPE, no
failure where `lio_ref` succeeds, and real time on this machine (scan period at 10 Hz with margin).

## 4. Diagnostics (`lio.diag`, `slam.diag`)

One record per scan, binary, versioned. The recorder writes it as JSON lines (`events.jsonl`, the format the web UI
already replays), so live and recorded diagnostics are the same.

| group | fields |
|---|---|
| timing | sweep start / end stamps, latency (sensor stamp to publish), ms per phase: preprocess, propagate, undistort, map search, update iterations, map insert |
| input | points in, after crop and voxel filter, IMU samples in the sweep, the largest IMU gap, gyro / accel saturation flags |
| registration | effective (planar) matches, residual RMS before / after, iterations, converged |
| observability | the 6 eigenvalues of the update's information (translation and rotation blocks), the weakest direction |
| state | p, v, R (rpy), b_g, b_a, |g|; σ of each from P |
| filter health | innovation NEES, the state change in the update; flags: **degenerate** (weak eigenvalue), **few matches**, **IMU gap**, **diverging** (speed > v_max, bias jump, |g| off), **slow** (over the period) |
| map | voxels, points, memory, points dropped by the box |

**Health rules** turn flags into warning events (`lio.warn`), for example "degenerate for 3 s", "IMU gap 0.2 s",
"update did not converge in 5 iterations". The web UI shows them on the timeline and the trajectory, as the Loc tab
shows off segments.

**Replay of a failure.** The recorder can also write the `sensor.*` topics (a run bag in our own format), so a
failure seen live is replayed exactly, with any front end.

**Version 1, as built (L2, 2026-12-21).** `LioDiag` in `lio/include/lio_msgs.hpp`, 248 bytes with no implicit
padding (the Python twin is `lid.LIO_DIAG` / `lid.parse_diag`), one per synchronised package on `OUT.diag`
(`OUT` = the front end's prefix, `lioui_ref` in the web UI), never blocking. `lio_ref` fills it as follows:

| field | lio_ref's source |
|---|---|
| `ms[5]` | wall time of IMU propagation + undistortion, the voxel filter (with the map's box move), the iterated update, map insertion, the whole package |
| `points_in / points_down / effective / map_points` | `feats_undistort`, `feats_down_size`, `effct_feat_num` (planar matches of the last iteration), `ikdtree.validnum()` |
| `imu_samples / imu_gap_max` | `Measures.imu` of the sweep (it starts with the previous sweep's last sample) |
| `res_mean` | `res_mean_last`: the mean \|point-to-plane distance\| of the effective matches |
| `info_t / info_r` | eigenvalues (ascending) of Σ nnᵀ and Σ aaᵀ, a = p_imu × Rᵀn, over the last iteration's matches: the rows of `h_share_model`'s Jacobian, so the information the update actually had |
| `p v rpy bg ba grav_norm` | the state after the update |
| `sigma_p / sigma_r` | √diag of P (IKFoM order: pos 0–2, rot 3–5) |
| `flags` | degenerate (info_t min < 2 % of max), few matches (< 50), IMU gap (> 50 ms), diverging (\|v\| > 30 m/s, \|b_a\| > 2, \|b_g\| > 1, \|g\| off 9.81 by > 1), slow (ms > period), no points (scan skipped) |

Not yet: latency, residual before / after, iterations and convergence, NEES, saturation, map memory (they need
changes inside the unchanged FAST-LIO core files; `lio` fills them, L3). The scan that builds the first map has no
record. The health rules (flags held over time → `lio.warn`) are L4.

**Recorder (web UI, L2).** The LIO tab with the front end `lio_ref` launches `fast_lio_fastmq`, then the loader, and
is the one reader of `OUT.{odom,scan,diag}` and of the wheel odometry. Each run gets `runs/<id>/` under the data
folder: `run.json` (source, config, speed, both programs' JSON summaries, `T_base_imu`, counts recorded),
`diag.jsonl`, `scans.bin` (the `OUT.scan` payloads, u32 size each), `wheel.tum`, and `lio_ref`'s own `traj.tum`,
`state.csv`, `scans.pcd`, `lio_ref.log` and a copy of the config. JSON lines here rather than `events.jsonl`: the
record is per scan, not per event. A finished run is shown again from its folder: map (0.2 m voxels of the recorded
scans), trajectory, wheel odometry anchored at the first pose (T_w_base = T_w_imu(t₀) T_imu_base T_o_base(t₀)⁻¹
T_o_base), the timeline, and any scan with the cursor.

## 5. The baseline back end

Simple, but each simplification measured:

| part | baseline | why not simpler |
|---|---|---|
| keyframes | every 1 m or 15° (FAST-LIO-SAM: 1.5 m only, so turning in place never makes one) | turns are where loops are found |
| odometry edges | relative pose between keyframes, information from the filter's covariance over the interval (marginal, propagated), with a floor | fixed variances hide where the front end was unsure |
| gravity | roll / pitch priors from the filter's gravity estimate on each keyframe | keeps a long graph from tilting |
| loop candidates | (a) position within k σ of the marginal covariance, (b) Scan Context descriptor distance (orientation-invariant), both with a minimum time / path gap | radius alone misses loops after drift and proposes wrong ones in aliased places |
| verification | GICP (small_gicp) between submaps of ±N keyframes from the candidate's pose: fitness, **overlap** (inlier share of both clouds), **degeneracy** (eigenvalues of the match's Hessian), and **consistency** (two candidates within a short window agree, or the correction is within the drift bound) | FAST-LIO-SAM's fitness-only test is the case the 2-D audit found failing (22.7 % false loops on an aliased warehouse with Cartographer) |
| loop edges | information from the GICP Hessian (scaled), Cauchy kernel | a wrong loop must lose, not win |
| solver | Ceres (already a dependency): SE(3) with the quaternion manifold, sparse Cholesky, on its own thread after each new loop | GTSAM iSAM2 is the alternative (BSD); not needed at keyframe rate |
| feedback | `slam.correction` (map ← odom) published; the front end is not touched (as FAST-LIO-SAM) | the first version stays decoupled. A later option re-anchors the front end's local map from the optimised keyframes after a large loop, to avoid matching against a drifted map |

Its loop decisions are recorded on `slam.loop` with the test that decided, and scored against ground truth when there
is one (correct loops, wrong loops, missed revisits), as `tools/analysis/loop_truth.py` does in 2-D.

## 6. Data

On the machine (`/mnt/disk-1/datasets/lio`): MOLA's Husky fragment (16.7 MB, L0 / L2) and Newer College 2021
quad-easy (L1). All public:

| dataset | sensors | ground truth | why |
|---|---|---|---|
| FAST-LIO's sample bags | Livox Avia + IMU; Velodyne | none | the reference's own data: `lio` against `lio_ref` |
| Newer College 2020 / 2021 | 2020: Ouster OS1-64; 2021: OS0-128 (+ its IMU, Alphasense IMU and cameras), handheld | survey-grade, per scan, base frame | the standard LIO benchmark, loops |
| Hilti SLAM 2022 / 2023 | Hesai, Ouster, IMU | survey control points | hard (stairs, narrow), scored |
| GrandTour (ANYmal) | Hesai XT32, Livox, IMUs, legged | yes | ties in with robot_world's ANYmal; legged motion |

- A ROS-free converter (`rosbags`, pure Python, reads ROS 1 and ROS 2 bags) writes our own recording format (`LID1`:
  lidar frames with per-point times, the IMU stream, metadata, extrinsics).
- `loader3d` replays it on fastmq at its stamps × speed, merged by stamp, as `data_loader` does in 2-D.
- Evaluation: ATE / RPE in 3-D (SE(3) alignment), the off segments and the comparison tables of the Loc tab,
  generalised; map crispness as plane thickness / mean map entropy.
- **Newer College 2021, as used (2026-12-21).** Hugging Face `ori-drs/newer_college_dataset`,
  `2021-ouster-os0-128-alphasense/collection 1 - newer college/`: `2021-07-01-10-37-38-quad-easy.bag` (10.8 GB, one
  file with every topic, ROS 1, public, resumable) and `ground_truth/gt-nc-quad-*.csv` (sec, nsec, x y z, qx qy qz qw;
  base frame, 10 Hz). The bags have no `/tf_static`: the extrinsics come from a file (`lid.py convert --extrinsics`,
  recorded in the metadata with their source): IMU → `os_sensor` is Ouster's standard `imu_to_sensor` (it agrees with
  the dataset's 2020 Kalibr file), base → `os_sensor` is the halo URDF's (−0.059, 0, 0.051) m. Converted: 1,991
  frames at 10 Hz (~100k valid points each; zero-range returns dropped), 19,902 IMU samples at 100 Hz, largest gap
  10 ms; 4.0 GB, 3 min.
- `lio/tools/ate.py` (ATE after Umeyama SE(3), RPE over 1 s and 10 s, a body transform for the lever arm, nearest or
  interpolated association) and `lio/tools/eval_ref.py` (runs the front end on a recording at full speed with
  back-pressure, scores it, repeats for byte-identity). FAST-LIO stamps each pose at the latest *kept* point, which
  moves by ±50 ms from scan to scan, so the estimate is interpolated at the ground-truth stamps (nearest within 20 ms
  covered only 70 %).

## 7. Milestones (each with its check)

| | work | check |
|---|---|---|
| L0 | recording format (`LID1`), bag converter and live bag player (one decoder), `loader3d` (C++, fastmq queue topics), Python dtypes | on the 16.7 MB fragment: every frame and IMU sample equal to the bag on both paths (per-stream hash), the consumer's stamp-merged order identical run to run; then a Newer College sequence |
| L0 ✓ | done (2026-12-21) | on the fragment: 60 / 3,000 / 553 lidar / IMU / odometry records equal to the bag on all three paths (`loader3d` at full speed and 1×, the live bag player); the stamp-merged order equal; `loader3d` 40× real time against a Python checker, 1.00× paced; `lio/tests` (5). The web UI's LIO tab converts, replays and plays bags live, and draws the scans at the wheel-odometry pose |
| L1 | `lio_ref`: FAST-LIO2 built without ROS (its own directory, GPL), adapter from `sensor.*` to its inputs and from its output to `lio.odom` | runs on its sample bag and Newer College; ATE against ground truth near the published figures |
| L1 (part) | `lio_ref` built (2026-12-21) in `~/dev/lio_ref` (GPL-2.0, separate): FAST-LIO2 at `7cc4175` without ROS on the lio topics; every dependency built from source (Eigen, Boost headers, lz4, FLANN, yaml-cpp, PCL without io) with the cmake-template super build | on the 16.7 MB fragment: 57 of 60 scans, 3.3 ms per scan; net motion (1.28, −1.17) m and −33.1° against the wheel odometry's (1.25, −1.20) m and −32.9°; three runs byte-identical. Still open: a recording with ground truth (Newer College) for the accuracy check |
| L1 ✓ | accuracy (2026-12-21), Newer College 2021 quad-easy (198 s, 247 m, two loops), FAST-LIO's ouster64 values with `scan_line: 128` and nothing else (`lio_ref/config/os0_128.yaml`) | **ATE RMSE 0.0705 m** (max 0.156 m, rotation 0.89°; the estimate moved to the base frame, SE(3) alignment, 1,987 of 1,988 GT poses), against **0.0707 m** (Multi-LVI-SAM, arXiv 2509.05740) and **0.071 m** (Instant-LIVO, arXiv 2611.27633) published for FAST-LIO2; RPE 0.029 m over 1 s, 0.189 m over 10 s; 0.0689 m comparing the IMU directly. 16.5 ms per scan (real time ×6); three runs and the web UI's run byte-identical; flags: 2 initialisation scans, 3 over 100 ms, no degeneracy. `blind` 1 m instead of 4 m: 0.0708 m (no gain) |
| L2 | recorder and the diagnostics schema; web UI: 3-D trajectory and scan, the diagnostics timeline | `lio_ref`'s run recorded and replayed in the web UI |
| L2 ✓ | done (2026-12-21): `LioDiag` v1 (section 4) published by `lio_ref`; the LIO tab's front-end mode records `runs/<id>/` and shows the registered scan, map, trajectory, wheel odometry, diagnostics timeline, warnings, state and a scan cursor; finished runs listed and shown again | on the fragment, live at 1×, 2× and max (144× real time): 58 records (57 scans + 1 skipped, flagged), every scan recorded, nothing dropped; the run loaded from its folder gives the same counts, means and map; ~500 matches, residual 40 mm, translation information min / max ≈ 0.55 (no degeneracy), σ_p ≈ 3 mm; lio_ref and wheel odometry both travel 1.74 m, end 7 cm apart. Stop mid-run closes the run (marked stopped). Tests: `lio/tests` (6), `viser_webui/tests/test_lio_front.py` (3); Playwright on the tab, no page errors |
| L3 | `lio` v0: propagation, undistortion, point-to-plane IEKF, incremental voxel map, diagnostics filled | within 10 % of `lio_ref` ATE / RPE on two datasets; real time; byte-identical replay |
| L4 | health rules and warnings; failure injection (IMU gaps, a stamp offset, a degenerate corridor) | each injected fault raises its warning; no false warnings on clean runs |
| L5 | baseline back end (section 5); `slam.*` topics; loops in the web UI | loops on Newer College with no wrong loop accepted (ground truth); ATE better than the front end alone; compared with FAST-LIO-SAM on the same data |
| L6 | extensions, each measured: wheel odometry as a measurement, re-anchoring the front end after loops, localization on a stored 3-D map (the Loc tab), 3-D map cleaning | |

## 8. Decisions (2026-12-21)

1. **Licence: MIT** (slam-dev `LICENSE`). The clean-room `lio` stays MIT; `lio_ref` is a separate GPL program.
2. **Where it lives:** `lio/` in slam-dev, sharing the recording tools, evaluation and odometry module; the web UI's
   viewer gets a 3-D mode.
3. **Solver: Ceres** (already a dependency).
4. **Verification data: the smallest recording that has everything**, then the large datasets. Found: MOLA's test
   fragment `husky_benches_fragment.mcap` (BSD-3 repository, [MOLAorg/mola_test_datasets](https://github.com/MOLAorg/mola_test_datasets);
   the data keeps its authors' licence), **16.7 MB, 30 s**, ROS 2 / MCAP: Ouster (60 frames, 2 Hz in the fragment,
   17,788 points per frame with a per-point time `t` in ns and `ring`), the Ouster IMU (100 Hz), a second IMU
   (148 Hz), wheel odometry (18 Hz), GNSS (1 Hz), `tf_static` (lidar, IMU and base frames). No ground truth: it checks
   the pipeline (formats, timing, extrinsics, determinism), not accuracy. Stored in
   `/mnt/disk-1/datasets/lio/mola_husky/`.

## 9. Live bag on fastmq, or offline conversion? (measured on the 16.7 MB fragment)

Both paths decode with the same code (`rosbags`, pure Python: a `PointCloud2` to our 20-byte points, an `Imu` to
7 doubles) and publish on the same topics (lidar on an arena, IMU inline); a subscriber hashes each stream.

| path | work per run | 30 s of data published in | per lidar frame (17.8 k points) |
|---|---|---|---|
| live: read bag, decode, publish | every run | 0.30 s (100× real time) | about 4.6 ms decode |
| offline: convert once | once | conversion 0.29 s, file 21.0 MB | |
| offline: replay the file | every run | 0.05 s (600× real time) | about 0.8 ms |

- **The bytes are identical** on both paths (sha256 per stream equal, and equal across repeated live runs).
- **The interleaving of the two topics is not**: it depends on timing. Determinism must come from the consumer:
  `lio` merges by stamp and processes a sweep once the IMU has passed its end, never in arrival order.
- **At full sensor size** (an Ouster OS1-64 at 2048 × 10 Hz: 131 k points per frame), decoding costs about 34 ms
  per frame (scaled per point from the measurement): 1× live is fine (a third of a core), but replay tops out near
  3× real time and costs a core. Replaying the converted file costs about 6 ms per frame (some 16× real time).
  Compressed bags (bz2 / lz4 in ROS 1) add decompression on every live run.

**Decision: both, one decoder.**
- **Offline conversion is the default** for development, tests and benchmarks: decoded and checked once
  (extrinsics, units, per-point time, IMU gaps: the odometry module's checks), a fixed versioned format (`LID1`),
  random access by index, fast repeated replay (fast-forward to a failure), and a C++ `loader3d` with no Python in
  the real-time chain. It is also no larger than the bag (20 bytes per point against 24 in this fragment and up to 48 in Ouster's full `PointCloud2`).
- **A live bag player** (the same decoder publishing directly) is for a first look at a new bag before converting
  it, and for bags too large to duplicate. It publishes the same topics, so nothing downstream changes, and a real
  driver later does the same.

## References

- Xu, Zhang: *FAST-LIO*, RA-L 2021, [2010.08196](https://arxiv.org/abs/2010.08196); Xu et al.: *FAST-LIO2: Fast
  Direct LiDAR-Inertial Odometry*, IEEE T-RO 2022. Code: [hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO)
  (GPL-2.0).
- [engcang/FAST-LIO-SAM](https://github.com/engcang/FAST-LIO-SAM) (a GTSAM back end on FAST-LIO2; CC BY-NC-SA 4.0).
- Bai et al.: *Faster-LIO* (iVox incremental voxel map), RA-L 2022 (GPL-2.0);
  [koide3/small_gicp](https://github.com/koide3/small_gicp) (MIT): GICP and incremental voxel maps.
- Kim, Kim: *Scan Context*, IROS 2018.
- [rosbags](https://gitlab.com/ternaris/rosbags) (Apache-2.0): ROS 1 / 2 bags without ROS.
