# State of the art in 2-D and 3-D lidar SLAM, and our design layer by layer

Status 2026-12-18. Papers: `/mnt/disk-1/dev/robot_world/papers/slam/sota_2026/` (35 PDFs; plain text in `txt/`
with layout and `txt2/` in reading order). Our design: `FRONTEND_REVIEW.md`. Everything marked **read** below was
read in the paper itself this session; everything else is from earlier notes and is marked as such.

## Summary

- **On the classic 2-D benchmark our system matches the published state of the art on three of the five logs, and
  fails on the two large ones.** Relation error (Kümmerle et al. 2009; the metric Cartographer's paper uses):
  Intel 1.6 cm / 0.25 deg (Cartographer paper: 2.3 cm / 0.45 deg), FR079 4.2 cm (4.5), ACES 3.6 cm (3.8). On
  MIT-Killian and MIT-CSAIL we are metres off (Cartographer paper: 4.0 and 3.2 cm). The large loops are not closed.
- **The biggest gap is loop detection.** We search near the current estimate. On the large Killian loop the drift is
  larger than the search window. The current 2-D-native answer is MapClosures (density image + ORB + self-similarity
  pruning), which KISS-SLAM uses as its whole loop-closure module.
- **One concrete flaw found by reading LF-GICP (2026):** our default degeneracy test uses the regularised GICP
  information, which has a floor along a wall. At high range noise the corridor ratio can rise above our 0.15
  threshold, so the corridor protection would switch off. Point-to-line mode does not have this problem. This is a
  hypothesis with a cheap test (section 3, layer 6).
- **What the evidence says about our other choices:** a GICP-style residual is the best residual in structured scenes
  (2025 study over about 45 trajectories); point-to-point is sensitive to initialisation (matches our KISS-ICP result);
  continuous-time motion inside the scan is what the best lidar-only method (Traj-LO) does. Those choices stand.
- **In 3-D there is no single best system.** On GrandTour (63 methods) the best method averages rank 4 and the leaders
  differ by millimetres to a centimetre. Hilti 2023's lidar winners used plane bundle adjustment back ends, and two
  of the top six had no loop closure at all.

## 1. Our numbers against the published 2-D baselines

Relation-based error on the Freiburg / MIT logs (`eval_relations.py`, mean ± std of the absolute translational
and rotational error; lower is better). Published columns are copied from Hess et al. 2016, Tables II and III.

| log | ours `--slam` | Cartographer (paper) | Graph Mapping (paper) | Graph-FLIRT (paper) | our Cartographer run |
|---|---|---|---|---|---|
| Intel | **0.016 ± 0.013 m, 0.25 ± 0.25°** | 0.023 ± 0.024 m, 0.45 ± 1.34° | 0.031 ± 0.026 m, 1.3 ± 4.7° | 0.02 ± 0.02 m, 0.3 ± 0.3° | not run |
| FR079 | **0.042 ± 0.033 m, 0.46 ± 0.51°** | 0.045 ± 0.035 m, 0.54 ± 0.72° | 0.056 ± 0.042 m, 0.6 ± 0.6° | 0.06 ± 0.09 m, 0.8 ± 1.1° | 0.27 m (CSM) / 4.0 m |
| ACES | **0.036 ± 0.034 m, 0.37 ± 0.72°** | 0.038 ± 0.043 m, 0.37 ± 0.47° | 0.044 ± 0.044 m, 0.4 ± 0.4° | - | 1.25 m (CSM) / 1.53 m |
| MIT-Killian | 4.64 ± 12.1 m, 3.2 ± 8.2° (**fail**) | 0.040 ± 0.049 m, 0.35 ± 0.35° | 0.050 ± 0.056 m, 0.5 ± 0.5° | - | 10.3 m (CSM) / 32.6 m |
| MIT-CSAIL | 1.74 ± 6.79 m, 7.0 ± 24.2° (**fail**) | 0.032 ± 0.036 m, 0.37 ± 0.37° | **0.004 ± 0.009 m, 0.05 ± 0.08°** | - | 1.06 m (CSM) / 1.49 m |

Read the table with these caveats:

- "Ours" are the runs saved on 2026-12-17 in `/mnt/disk-1/datasets/freiburg/<log>/slam.tum` (`--slam` preset,
  loops: e.g. ACES 243 accepted of 1 428 candidates), scored today. I did not re-run them, and it is not recorded
  whether any parameter was chosen on these logs.
- Hess et al. state that they "cannot be sure that [they] did not also fit [their] parameters to the specific
  locations"; their numbers are per-log tuned. Ours use one configuration.
- "Our Cartographer run" is our ROS-free driver with the configuration tuned on the Stata robot; it is not
  representative of Cartographer on these logs (it should not be quoted as Cartographer's result). The paper column
  is the fair Cartographer number.
- The front end alone (`front.tum`) on Killian is already 5.9 m off, and `slam` improves it only to 4.6 m. So the
  failure is the back end not closing the big loops, not a single bad loop edge. This is the first thing to check.

## 2. What the state of the art looks like now (from the papers)

### 2-D lidar

There is little new 2-D-specific work; the field moved to 3-D, and the strongest recent ideas come from 3-D work
that applies directly to 2-D.

| system | what it is | relevance to us |
|---|---|---|
| Cartographer (Hess 2016, **read**) | scan-to-submap Ceres matching, submaps as nodes, branch-and-bound loop search, SPA | the reference baseline; see section 1 |
| slam_toolbox (Macenski 2021) | Karto correlative matcher, pose graph, lifelong mode, ROS 2 | standard ROS 2 baseline (needs ROS 2) |
| Kinematic-ICP (Guadagnino 2025, **read**) | point-to-point ICP with a unicycle constraint, wheel-odometry regulariser with an adaptive weight β = ICP cost at the odometry guess | the same problem as ours (wheeled robot, planar motion) |
| 2DLIW-SLAM (2024, abstract **read**) | points + lines, tightly coupled lidar + IMU + wheel, global feature loop detection; reports lower error than Cartographer | a 2-D lidar-IMU-wheel system to compare with |
| CLOi-Mapper (LG, 2024, abstract **read**) | commercial 2-D SLAM under 200 MB; node pruning and merging by grid information | product constraints; memory |
| arboreal 2-D SLAM (2025, **read**) | modified-Hausdorff scan matching + EKF, no IMU | niche; not a stronger baseline |

### 3-D lidar

| layer | current best ideas | papers (**read**) |
|---|---|---|
| odometry, lidar only | continuous-time trajectory over the scan's point stream (Traj-LO, best average rank of the lidar-only methods on GrandTour); simple voxel ICP with frozen parameters (KISS-ICP); adaptive point/plane mix in corridors (GenZ-ICP) | GrandTour Table 8, Traj-LO, KISS-ICP, GenZ-ICP, MAD-ICP |
| odometry, lidar + IMU | iterated EKF on raw points (FAST-LIO2), per-point updates (Point-LIO), B-spline recursive estimation (RESPLE), continuous-time with IMU (DLIO, Coco-LIC). On GrandTour, Coco-LIC and FAST-LIVO2 rank best overall but no method dominates | FAST-LIO2, DLIO, RESPLE, GrandTour |
| map | voxel maps with plane statistics; R-VoxelMap's recursive plane fitting fixes two planes merged into one voxel | R-VoxelMap |
| degeneracy | LF-GICP (2026): regularisation-free normal field, separates information absence (tunnel) from dilution; X-ICP: fine-grained localizability | LF-GICP, X-ICP |
| loop detection | BEV density image + ORB + self-similarity pruning (MapClosures); triangle descriptors (STD) | MapClosures, KISS-SLAM, STD |
| loop verification | overlap coefficient after registration (KISS-SLAM); graph-theoretic outlier pruning + GNC (KISS-Matcher) | KISS-SLAM, KISS-Matcher, GNC |
| graph edges | information matrix from a sampled ICP Hessian; retroactive loop search on the optimised graph; large local maps for recognition, small submaps for registration | Gupta et al. 2026 (RA-L) |
| back end | pose graph over local maps (KISS-SLAM); Hilti 2023 lidar leaders: plane bundle adjustment (HBA, BALM); multi-session chaining (Chain-SLAM) | Hilti 2023, Chain-SLAM, KISS-SLAM |
| evaluation lessons | plane-to-plane (GICP) beats point-to-plane everywhere; point-to-point is sensitive to initialisation; IMU deskew beats constant-velocity deskew, which gains little; trajectory error does not imply map consistency | 2507.16000, Gupta et al. 2026 |

## 3. Our design, layer by layer, and the best alternative

Priority: **H** = evidence of a real gap on our data, cheap to test; **M** = plausible gain; **L** = keep as is.

| # | layer | ours now | best alternative | evidence | priority, test |
|---|---|---|---|---|---|
| 1 | input filter | 5-beam median spike gate, 0.15-14 m crop | adaptive voxel downsampling (KISS-ICP) | gate drops 0.4 % of beams on Stata; filter is not an error source (`FRONTEND_REVIEW.md` 5d) | **L** |
| 2 | motion within a scan | begin + end pose per scan from beam times (CT-ICP style) | Traj-LO piecewise-linear trajectory over the point stream; RESPLE B-spline | Traj-LO is the best lidar-only method on GrandTour; lo-eval 2025: constant-velocity deskew gains little, IMU deskew most | **L**: at 40 Hz on a wheeled robot begin/end is enough. Use IMU in the deskew prior only if a 3-D/legged version is built |
| 3 | local map | voxel hash (0.1 m) with running sums; keyframe map re-rendered after loop closure | R-VoxelMap-style recursive fit: split a block into two lines when one line fits badly | corners and door jambs put two walls into one 5x5 block, the case R-VoxelMap fixes in 3-D | **M**: count blocks with two lines; run L1/C1/Stata with a split |
| 4 | residual | point-to-line, or GICP with block covariance (default `--gicp 3`) | keep GICP; add Cartographer's grid score as a second residual | lo-eval 2025: plane-to-plane (GICP) best in structured scenes; our swap test: Cartographer's matcher has the better 1 s error (0.77 vs 0.89 cm), ours the better corridor result | **M** (already in `FRONTEND_REVIEW.md` 7b) |
| 5 | robust kernel | Geman-McClure, scale 1.48 x median residual | KISS-ICP adaptive threshold (equivalent idea) | - | **L** |
| 6 | degeneracy detection | translation information ratio from the regularised GICP metric `(C + k2 I)^-1`; stiff priors below 0.15 | LF-GICP: ratio from the unregularised normal field (planarity-weighted `n n^T`), plus an absolute mass statistic for "absence vs dilution" | LF-GICP: in GICP the regulariser gives every point information along the wall; tunnel ratio 0.87 vs open road 0.81. Our 2-D floor ≈ (σ⊥² + k2) / (σ∥² + k2) with σ∥² ≈ 0.021 m² for a 0.5 m block: about 0.04 at 2 cm noise, 0.14 at 5 cm, about 0.5 at 10 cm. Above 0.15 the stiff prior switches off | **H**: log both ratios on C1 at L1/L2/L3 noise and on Stata; if the GICP ratio misses the corridor at L3, compute the gate from normals only |
| 7 | odometry fusion | robust odometry prior, stiff in degeneracy, solution remapping | Kinematic-ICP: unicycle constraint and adaptive β = ICP cost at the odometry guess; tightly coupled IMU (2DLIW-SLAM) | Kinematic-ICP: without regularisation, error rises about 10x in a rack warehouse; adaptive β is as good as the best hand-tuned β | **M**: replace the fixed odometry sigmas by Kinematic-ICP's β; cheap |
| 8 | keyframes and submaps | keyframes every 0.1 m / 0.25 s, 4 rendered submaps | hierarchy: large local maps for place recognition, small submaps for registration (Gupta 2026); KISS-SLAM: split by distance | small submaps drift less, large ones are more recognisable | **M**: needed together with layer 9 |
| 9 | loop detection | correlative search near the current estimate, coarse to fine | **MapClosures**: density image of a local map, ORB features, binary search tree, self-similarity pruning, RANSAC 2-D alignment; works on 2-D scans as they are | Killian and CSAIL fail in section 1; local search cannot reach a loop whose drift exceeds the window | **H**: first confirm on Killian that the true loop pairs are outside the search window (ground truth only in the diagnosis); then add MapClosures as a second candidate source |
| 10 | loop verification | score ≥ 0.55, unique peak, ratio ≥ 0.1, inliers ≥ 0.5, search/ICP agreement | overlap coefficient after registration (KISS-SLAM); pairwise consistency or GNC over the set of loops (KISS-Matcher, GNC) | our warehouse audit: 22.7 % of Cartographer's loops false in aliased aisles; checks per loop cannot see set-level inconsistency | **M**: GNC or a consistency check over all accepted loops |
| 11 | edge information | odometry edges: fixed sigmas (5 mm + 5 mm/m); loop edges: sigmas from measured NEES | information matrix from the ICP cost sampled around the solution (about 20 perturbations, quadratic fit) | our NEES: odometry edges honest, loop edges were 4.5x overconfident before the fix; fixed sigmas cannot follow corridors | **M**: compute it for loop edges first; compare NEES |
| 12 | back end | sparse Gauss-Newton + PCG, Cauchy on loops, run in the tracking thread | worker thread (Cartographer) or incremental solver (iSAM2); line bundle adjustment of keyframes as the 2-D analogue of HBA/BALM | our p99 latency 141 ms, max 295 ms (budget 50 ms at 20 Hz); Hilti 2023 lidar winners used plane BA | **H** for the thread (known fix); **M** for line BA |
| 13 | missed loops | none | retroactive search: after each optimisation, register pairs that are now close in the optimised graph | Gupta 2026: recovers loops the detector missed; improves map consistency at equal ATE | **M**: cheap once 9 exists |
| 14 | map output, lifelong | TSDF / grid render, lifelong mode, map cleaning | view-based map (MOLA: keep keyframes, render any map later; we already do this); multi-session chaining (Chain-SLAM); node pruning (CLOi-Mapper) | - | **L** now |

## 4. Order of work

1. **Diagnose Killian and CSAIL** (layer 9): where the front end drifts, and whether the true loop pairs fall outside
   the search window. Ground truth only in the diagnosis.
2. **Degeneracy gate from normals** (layer 6): two ratios logged side by side on C1 L1-L3 and Stata; switch the gate
   only if the GICP ratio misses the corridor.
3. **Back end in a worker thread** (layer 12): already identified; needed for any real-time claim.
4. **MapClosures-style loop candidates** (layers 8, 9) with a set-level check (layer 10). Rerun all five logs and
   fill the table in section 1. With all five logs at Cartographer-paper level, this is the 2-D result to report.
5. Then the M items one at a time, each scored on the same held-out data (L1-L3, C1, S1, Stata, five logs).

## 5. If we go to 3-D (KITTI, Boreas)

- Most of our front end carries over: continuous-time begin/end pose, voxel GICP, noise-adaptive kernel, degeneracy
  handling. Use the LF-GICP gate from the start (it reports 0.865 % KITTI relative translation error with one frozen
  configuration).
- Back end: KISS-SLAM's design (local maps split by distance, MapClosures, overlap check, pose graph) is the simplest
  complete reference; it is lidar only, like KITTI's.
- Baselines to run: KISS-ICP / KISS-SLAM (pip), and one lidar-inertial system (FAST-LIO2) where an IMU exists.
  Expect small margins; GrandTour's authors warn that leaders differ by millimetres and that rank changes can come
  from one sequence. Report per-sequence results and failures, not only averages.

## Papers in the folder

kiss_icp, kinematic_icp, ct_icp, genz_icp, x_icp, kiss_slam, mapclosures, lio_sam, fast_lio2, dlio, mad_icp,
pin_slam, traj_lo, resple, lo_survey, kiss_matcher, gnc, std, hilti_trimble_2026, hilti_2023, boreas_rt,
lo_eval_2025, 2dliw_slam, cloi_mapper, mola, lf_gicp, r_voxelmap, xform, info_aware_retro_lc, chain_slam,
icp_variants_visual, grandtour, arboreal_2d, cartographer_hess2016, slam_toolbox_joss2021 (text extraction empty).
arXiv IDs are in `list.txt` in the same folder. Not downloaded (no arXiv version found): Point-LIO, iG-LIO,
Faster-LIO, LOAM, Scan Context, Kümmerle 2009.
