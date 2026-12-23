# Lessons from GLIM, tested in 2-D (evaluation, December 2026)

GLIM ([koide3/glim](https://github.com/koide3/glim), reproduced in [waxz/glim-dev](https://github.com/waxz/glim-dev):
Newer College quad-easy 0.0691 m, math-hard 0.0478 m ATE, as published) keeps its map consistent without explicit loop
verification: every pair of submaps that overlap at the current estimate gets a **matching-cost factor** (the
registration cost itself, re-evaluated as the poses move), next to IMU factors. On quad-easy that is all 6,105 pairs of
111 submaps. This note tests that idea in our 2-D back end.

## What was built

`--sub-align N` (`cpp_frontend/ct_kfmap.hpp`, `submap_align()`), after the run:
- **Pairs:** every pair of submaps with at least 20 % of the source's points on the target's footprint (0.5 m cells),
  at the current poses.
- **Registration:** the source's points against the target's lines, never its own (`reg_pts`, the GICP point-to-line
  matcher of `--map-opt`).
- **Edge:** the result enters the graph as an untrusted loop edge between the two origins, with the registration's
  full information and the Cauchy kernel, next to the chain and the verified loops. Sub-maps stay rigid.
- **Gate:** a registration that moves the pair by more than 0.3 m or 3° is another basin, and no edge is made.
- **Passes:** N passes, each re-registering every pair from the last pass's poses (GLIM's re-evaluation, done as
  outer iterations).

Options:
- `--sa-overlap`: the overlap threshold;
- `--sa-info`: the information scale;
- `--sa-max`: the basin gate;
- `--sa-adjacent 0`: skip consecutive sub-maps;
- `--sa-corridor 1`: no information along a corridor, as corridor loops;
- `--sa-dump FILE`: every pair edge, for analysis.

## Results

ATE RMSE (cm) after a rigid fit, `benchmark_figures.gt_metrics`, the README's configuration for datasets with ground
truth. The baseline reproduces the README.

| | baseline | `--sub-align 3` | + `--sa-info 0.1 --sa-adjacent 0` | + `--sa-corridor 1` |
|---|---|---|---|---|
| sim rooms | 0.31 | 0.28 | | 0.28 |
| sim hub | 3.39 | **3.05** | 3.01 | 3.45 |
| sim office_ring | 3.69 | 7.04 | 5.65 | 3.99 |
| sim corridor | 15.13 | 19.17 | 18.83 | **14.01** |
| OpenLORIS cafe1-1 | 4.75 | 4.85 | | 4.85 |
| OpenLORIS cafe1-2 | 5.52 | 5.59 | | 5.59 |

- **No setting is better everywhere.** The naive version helps where the geometry is rich (hub −10 %, rooms −10 %) and
  hurts where corridors dominate (office_ring +91 %, corridor +27 %).
- **Weight and adjacency are not the cause.** A tenth of the information still leaves office_ring 53 % worse.
- **The corridor-aware version is neutral:** it removes the damage, and the gains go with it.
- **Cost:** 1–4 s for 3 passes; 400–1,500 pairs on the simulated worlds.

## Why: each pair against the truth

`--sa-dump`, one pass. Each pair's relative pose, before and after its registration, against the simulator's exact
relative pose of the two origins. Median errors in cm.

| pairs, by the matched normals' ratio | office_ring: before → after | hub: before → after | registration closer to the truth |
|---|---|---|---|
| < 0.03 (corridors; about half of all pairs) | 2.40 → **5.31** | 2.07 → **4.95** | 20–22 % |
| 0.03–0.3 | 2.0–2.5 → 1.9–2.6 | 1.9–2.1 → 2.3–2.6 | 47–57 % |
| ≥ 0.3 (well constrained) | 1.34 → 1.39 | 1.41 → 1.49 | 51–52 % |

- **Corridor pairs are biased, not noisy.** The registration slides along the corridor: along-corridor error
  1.8 → 5.1 cm on office_ring and 1.4 → 4.7 cm on hub. Its information matrix does not admit this: the GICP
  regularisation hides the corridor, as already found for loops ([findings-2026-12.md](findings-2026-12.md)).
- **Well-constrained pairs add nothing.** Our loop closure and correction window already place overlapping sub-maps to
  within about 1.4 cm, which is the registration's own noise level. A new registration is a coin flip against the
  current estimate.
- **The same lesson as the batch refinement** ([gpu_batch_refine.md](gpu_batch_refine.md)): consistency is not
  correctness. In GLIM it works because IMU factors anchor gravity and velocity in every graph, a 3-D scene is
  rarely degenerate, and the factors correct front-end drift that is larger than our remaining error.

## Verdict and what carries over

- **2-D:** not adopted. `--sub-align` stays as an experimental option, off by default. `--sa-dump` is the useful
  part: it checks any pairwise constraint against the truth.
- **3-D (L5):** the conditions that make GLIM's factors work hold there: an IMU, few degenerate scenes, and larger
  front-end drift. The test to keep is this note's per-pair check against the truth.
- **Rule for pairwise constraints:** count the information along the weak direction from the matched normals, never
  from the regularised GICP Hessian.

## Front ends compared: GLIM's odometry against lio_ref (FAST-LIO2)

Newer College 2021, 3 runs each, sequential (no other load), the estimated IMU pose against the ground truth with no
lever arm (the protocol under which both match their papers). GLIM's odometry alone: `glim_fastmq --odometry-only`,
the poses as they leave its 5 s fixed-lag smoother (`odom_marg.txt`), with sub-mapping and global mapping off.
`eval_ref.py --kind glim_odom`, CPU time from the front end's own resource use. Analysis scripts: scratch
(`odom_analyse.py`, `odom_where.py`), results under `<data>/eval/odomcmp/`.

| | FAST-LIO2 | GLIM odometry, GPU (stock) | GLIM odometry, CPU |
|---|---|---|---|
| quad-easy ATE (cm) | 6.89 (identical runs) | 7.03 (7.03 ×3) | 7.37 (7.35–7.37) |
| math-hard ATE (cm) | 6.09 (6.00–6.14) | 5.83 (**4.80**–6.42) | 5.39 (5.01–5.87) |
| rotation ATE, quad-easy / math-hard | 0.88° / 0.93° | **0.83° / 0.79°** | 1.26° / 1.39° |
| drift per 10 m, quad-easy / math-hard | 1.38 % / 1.08 % | **1.30 % / 0.88 %** | 1.56 % / 1.41 % |
| heading drift per 10 m (°/m), math-hard | 0.090 | 0.070 | 0.058 |
| 1 s windows where it drifts less than FAST-LIO2 | | 62 % / 67 % | 53 % / 46 % |
| 1 s drift at turn rates > 90°/s, math-hard (4 % of the time) | 6.34 cm | 6.47 cm | 8.17 cm |
| CPU time for 198 s / 244 s of data | 113 s / 108 s | 96 s / 133 s, plus the GPU | 116 s / 141 s |
| time per scan | 17 / 13 ms | (pipelined) 15 / 21 ms of wall time per frame | |
| GT poses covered (initialisation) | 99.9 % | 99.6–99.7 % | 98.6–98.9 % |

- **Accuracy is a tie.** The ATE differences are smaller than GLIM's own spread between runs (1.6 cm on math-hard).
- **GLIM's GPU odometry drifts less over short spans.** It is lower on 62–67 % of 1 s windows, lower per 10 m, and its
  heading is better. This is the smoother at work: it re-matches the latest frame against up to 15 keyframes over a
  5 s window. FAST-LIO2 matches one scan to the map, once, through the filter.
- **Fast motion hurts all three alike.** The shaking at 145–160 s of math-hard (up to 175°/s) is where every system's
  drift peaks. GLIM's CPU odometry is the worst there.
- **Neither is deterministic on math-hard.** FAST-LIO2 is byte-identical on quad-easy, but its math-hard runs diverge
  at different scans (44 s, 190 s; 1.4 mm spread in ATE). The stamps and the scan count are equal, so the cause is in
  the computation; likely ikd-Tree's background rebuild thread. GLIM's runs differ by up to 1.6 cm.
- **Cost is similar:** 4–6× real time on one machine. FAST-LIO2's 2.9–3.5 GB of memory is mostly the full map kept
  for the PCD export (`pcd_save_en`), so it is not comparable with GLIM's 0.6 GB.
- **For L3 (our front end):** on these two sequences the filter and the smoother reach the same accuracy. Two places
  can tell them apart: degenerate scenes, where GLIM's paper reports stairs at 0.106 m against FAST-LIO2's 1.320 m,
  and the short-term heading.

## Stairs: the scene that should separate them (Newer College 2021 stairs, 119 s, 57 m, 3 storeys)

The paper's numbers for stairs are FAST-LIO2 1.320 m, GLIM odometry 0.106 m, and GLIM with global mapping 0.046 m.
It notes that FAST-LIO2's parameters were tuned and still failed. The recording checks out against the paper: 1,190
frames, 119 s; ground truth 118.9 s, 57.0 m.

ATE RMSE (m), IMU against the ground truth (the paper's protocol), 3 runs unless noted:

| | ours | paper |
|---|---|---|
| FAST-LIO2, stock (`blind` 4 m) | **diverged**: 3,472 m (3 identical runs) | 1.320 (tuned) |
| FAST-LIO2, `blind` 1 m (1 run) | **0.42** | |
| GLIM odometry, GPU, stock | 1.73 / 2.33 / 2.51 | 0.106 |
| GLIM odometry, GPU, paper-era settings (`LOOSE` init, no adaptive voxels) | 2.11 / 2.12 / 2.18 | |
| GLIM odometry, GPU, near cut-off 1 m (from 0.5 m) | 0.73 / 0.82 / 1.74 | |
| GLIM odometry, CPU | 2.32 / 2.50 / 2.90 | |
| GLIM with global mapping, GPU | 1.81 / 2.21 / 2.30 | 0.046 |

- **FAST-LIO2's failure is its 4 m blind zone, and its diagnostics show it at once.** The stairwell's median range is
  1.1 m: 44 % of the points are within 1 m, and 76 % within 2 m (quad-easy: 7 m). With `blind` 4 m almost nothing is
  left:
  - 842 of the 1,190 scans have too few matches;
  - 104 have no points at all;
  - 836 are flagged diverging (LioDiag flags).

  With 1 m it holds: 0.42 m, better than the paper's tuned 1.320 m, though 266 scans still have few matches.
- **GLIM's published stairs result is not reproduced.** All its variants fail at 0.7–2.9 m. Its error grows on the
  way up, on the third and fourth flights (0.23 m at 40 s, then 1.45 m and 2.06 m). It does not come back on the way
  down, and global mapping does not repair it.
- **Ruled out:**
  - the configuration: the paper-era settings fail the same way;
  - the extrinsic: GLIM's own OS0 default is ours;
  - dropped input: every frame and IMU sample is used;
  - the sequence itself.
- **Not the cause:** the operator or the rig, as a fixed near blob. Points near the sensor in the same directions in
  over 80 % of frames sit behind it, within 0.5 m, and GLIM's 0.5 m cut-off removes them already.
- **What does matter:** the 0.5–1 m points. Removing them halves GLIM's error, but in a stairwell they are also the
  walls.
- **Open, and the next check:** whether this is a code change in GLIM since the paper (July 2024; since then:
  adaptive voxels, robust initialisation, IMU validation). Building GLIM at the paper-era commit would answer it.

### The sensor pack per dataset (checked after the stairs failure)

Is the rig, or its description, different between the sequences? Measured on the data itself; scripts in scratch
(`imu_check.py`, `lidar_clock.py`).
- **Frames:** all three bags are the same. Points are in `os_sensor`, the IMU in `os_imu`, and none of them has
  `/tf` or `/tf_static`.
- **The dataset's own calibration** (`2021-ouster-os0-128-alphasense/os_imu_lidar_transforms.yaml`, "same values for
  all three collections"; not used until now):
  - `T_sensor_imu` translation (−0.014, +0.012, +0.015), identity rotation. GLIM's own list of extrinsics gives the
    same for "Newer college multi-cam". Ouster's spec, which we used, gives (+0.006, −0.012, +0.008).
  - `T_base_sensor` translation (+0.001, 0, +0.091): base is the bottom of the NUC. The halo URDF we used gives
    (−0.059, 0, +0.051).
- **IMU rotation:** the gyro against the ground truth's angular velocity gives the IMU-to-base rotation within 0.2–0.8°
  on all three sequences, as the file says. Scale and gravity are normal (|acc| 9.68–9.85 m/s²).
- **Clocks:** the lidar's own rotation rate (scan-to-scan GICP, about 780 scan pairs per sequence), correlated with the
  gyro and with the ground truth.

  | | IMU vs lidar | ground truth vs lidar |
  |---|---|---|
  | quad-easy | +14 ms | +22 ms |
  | math-hard | −12 ms | −2 ms |
  | stairs | +8 ms | **−50 ms** (corr 0.996) |

  The IMU is on the lidar's clock everywhere, to within this method's precision (about ±15 ms at 10 Hz). The stairs
  ground truth is stamped about 50 ms early. That only affects scoring, and by less than 5 mm here.
  - **A wrong turn on the way:** reading the 50 ms as an IMU offset (gyro against ground truth alone) and correcting the
    IMU by it made FAST-LIO2 diverge (285 m) and left GLIM unchanged (1.64–2.25 m). The lidar-based check above is the
    one to trust.
- **Lever arm for scoring:** the file's base frame is much better than the URDF's on math-hard (FAST-LIO2 6.77 cm
  against 8.01 cm). No lever arm (6.14 cm) is still lower. The paper's protocol (no lever arm) stays.

Stairs again, with the file's extrinsic (`--extrinsic config`):

| | Ouster's extrinsic (ours) | the dataset file's |
|---|---|---|
| FAST-LIO2, `blind` 1 m, 3 runs | 0.422 m ×3 (deterministic) | **diverged**, 4,372 m ×3 |
| GLIM odometry, GPU, 3 runs | 1.73 / 2.33 / 2.51 m | 1.78 / 1.80 / 1.85 m |

- **FAST-LIO2 on stairs is on a knife edge.** A 2–3 cm change in the lever arm decides between 0.42 m and divergence.
  The data favours Ouster's IMU position: the earlier lever-arm fit also had Ouster's sign in y.
- **GLIM's stairs failure is not the rig's description:**
  - the extrinsic: both values fail alike;
  - the clocks: the IMU is in sync;
  - units, frames and rotation: all check out.

  Still open: a change in GLIM's code since the paper. The decisive test is GLIM built at the paper-era commit
  (July 2024).

### The data path, audited (fastmq, loader3d, sync, preprocessing)

- **Conversion (`lid.py convert`):**
  - A frame's stamp is its message's header stamp: the sweep start.
  - Per-point `t` is Ouster's `t` (u32 ns), stored as seconds after the stamp.
  - NaN and zero points are dropped.
  - Records are sorted by stamp, so a frame comes before the IMU that covers its sweep. Both consumers wait for it:
    FAST-LIO2's `sync_packages` until the IMU passes the sweep's end; GLIM's odometry until the IMU passes
    `scan_end_time`.
- **Recordings** (`lid_timing.py`, scratch):
  - per-point `t` runs from 0 to 95–106 ms;
  - sweeps are contiguous (each ends within 0.5 ms of the next start), with no duplicate or decreasing stamps;
  - the IMU runs at 100 Hz ± 20 µs and covers every sweep's end within 15 ms (only the first sweep has no IMU before
    it);
  - math-hard's two bags join without a seam.
- **Transport:** `lid.py check` against a `loader3d` replay at full speed with back-pressure, on stairs and math-hard:
  - every lidar frame (1,190 and 2,440) and IMU sample (11,899 and 24,398) is received byte-identical;
  - the merged order equals the file's, and all topics end.
- **Builds:** lio_ref, glim_ref, `lio/` and `cpp_frontend/` all build fastmq at the pinned `8a7b10f`.
- **Consumers:**
  - `glim_fastmq` passes the stamp and the per-point times (relative, seconds) as GLIM's ROS converter does; GLIM's
    `TimeKeeper` confirms them as relative.
  - lio_ref passes them as FAST-LIO2's Ouster handler does.
  - The clouds are almost time-ordered (0.1 % of consecutive points step back), so FAST-LIO2's end time from the cloud's
    last point is right.
- **One difference from the ROS path:** zero points are dropped before FAST-LIO2's `point_filter_num` (every 4th point
  by index). The kept subset is therefore not the one ROS FAST-LIO2 keeps. Its density is the same. Untested whether it
  matters on stairs' knife edge.

**Verdict:** the data path and the sensor timing are consistent across all three sequences. GLIM's stairs failure does
not come from our data path. A code change in GLIM since its paper (July 2024) is the remaining suspect.

### Root cause found with the diagnosis tool (`lio/tools/diagnose.py`)

None of the checks above found it: configuration, extrinsic, clocks, data path. A tool that explains the failure from
the outside did. It needs no access to the estimator's internals:
- `audit` checks the recording;
- `scene` describes each frame's geometry from the scan alone;
- `explain` locates the failure in time and component, and ranks the conditions that differ where it fails.

**1. Where and what.** GLIM's stairs error is almost all vertical: 2 s windows over 5 cm in 52 % of the run, from 32 s.

| GLIM odometry, per 2 s | horizontal | vertical | heading |
|---|---|---|---|
| level floor (0–20 s) | 3 cm | ≈ 0 | 1–1.5° |
| climbing (40–70 s) | 3–4 cm | **−14 to −43 cm** | ≈ 2° |
| descending (80–100 s) | 2–4 cm | **+19 to +24 cm** | ≈ 1.2° |

It underestimates the height change both ways. FAST-LIO2 has the same tendency, smaller.

**2. Why.** From the scans alone: the normals of the planar points, and how much of the translation information
(Σ n nᵀ) is vertical.

| | vertical share (isotropic 0.33) | weakest / strongest | median range | planar points |
|---|---|---|---|---|
| quad-easy | 0.33–0.40 | 0.57–0.78 | 5–8 m | 33–49k |
| stairs, ground floor | 0.26–0.32 | 0.28–0.30 | 1.6–1.8 m | 6–8k |
| **stairs, in the stairwell (20–100 s)** | **0.055–0.10** | **0.08–0.16** | 0.8–1.1 m | 2.1k |

`explain` ranks it first for GLIM's vertical failure: a vertical share of 0.073 where it fails, against 0.206
elsewhere (effect −1.4, correlation −0.46).
- **The mechanism:** in the stairwell the lidar sees walls. The steps (≈ 17 cm risers, 28 cm treads) are smaller than
  GLIM's voxels (0.25 m at this range, its minimum), so its VGICP matching barely constrains height. The IMU alone
  carries it, and drifts.

**3. Acting on it.** If that is the cause, voxels that resolve the steps must fix it, without hurting open scenes.

| GLIM odometry, GPU, 3 runs | stairs | quad-easy | math-hard |
|---|---|---|---|
| stock (0.25 m, rising to 0.5 m from 5 to 20 m median range) | 1.73 / 2.33 / 2.51 | 0.070 ×3 (30 s) | 0.048 / 0.064 / 0.063 |
| fixed 0.1 m + 0.25 m preprocessing grid | **0.043 / 0.063 / 0.045** | 0.071 (76–127 s) | 0.068–0.072 (worse) |
| **adaptive 0.1 m at 1 m → 0.5 m at 13 m** (voxels only) | **0.11 / 0.17 / 0.17** | **0.070** ×3 (30 s) | **0.052 / 0.053 / 0.052** |
| paper (GLIM odometry) | 0.106 | 0.070 | 0.064 |

- The diagnosis holds: resolving the steps removes the failure. With the fixed fine setting `explain` finds vertical
  failures in 10.5 % of windows instead of 52.5 %, and at most 0.15 m instead of 0.79 m.
- **The fix generalises when it follows the diagnosis** (resolution from scene scale), not when it is a fixed value:
  - the adaptive rule matches the paper on stairs and keeps quad-easy unchanged at the same cost;
  - it improves math-hard (0.058 → 0.052 mean) and makes it steadier between runs.
- **A finding for GLIM's authors:** the stock adaptive range (floor 0.25 m from 5 m down) leaves narrow indoor spaces
  unresolved; `voxel_resolution` 0.1, `voxel_resolution_dmin` 1, `voxel_resolution_dmax` 13. The preprocessing grid
  (1.0 m) is the remaining gap (0.11–0.17 against 0.04–0.06 m) and has no adaptive rule.

**The tool, validated on known answers:**
- **FAST-LIO2 stock on stairs:** the cause found is its own front end starved: 15 matched points where it fails against
  400 elsewhere (effect −3.5). That is its 4 m blind zone.
- **FAST-LIO2 with `blind` 1 m:** vertical, with too few matched points and the vertical share (the same weakness,
  survived).
- **Injected faults (`audit --inject-*`):**
  - an IMU clock shift of 40 ms is measured as +40 ms (8 → 48) and flagged;
  - a 5° or 2° gyro rotation moves the measured rotation by exactly 5.0° and 2.0°.

  The tool also states its own precision: 2.2° (p95) on stairs. Handheld motion turns mostly about the vertical axis,
  which leaves the extrinsic's yaw weakly observable. So it does not flag 5° there, and says why.
- **Unit tests** (`lio/tests/test_diagnose.py`), synthetic data with known answers:
  - a height-only drift is reported as vertical;
  - a four-wall shaft has no vertical information and a closed room is isotropic;
  - the interval-averaged gyro and the rotation fit are exact.

**What the diagnosis approach is:**
1. locate (time, component);
2. describe the data independently of the estimator;
3. rank the conditions by how they differ where it fails;
4. confirm by acting on the condition, and check that the fix does not break the other data.

Steps 1–3 took seconds once the tool existed. Before it, a day of configuration, extrinsic and clock checks had found
everything except the cause.

**What this changes:**
- On quad-easy and math-hard, GLIM's odometry and FAST-LIO2 were a tie. On stairs, the configuration's assumptions
  about range decide the outcome, not the estimator.
- FAST-LIO2 with a 1 m blind zone is the best front end we have measured here.
- **For L3:** range limits must come from the data (median range per scan), not from a fixed blind zone. The diagnostics
  (few matches, no points) must turn into a warning at once (L4).


### The paper and the released code, read (December 2026)

The GLIM paper (arXiv 2407.10344, Tables V, VI, VIII), the code history of `koide3/glim`, and our runs:

- **Table V reads as loop closure off / on, not as two unlabelled rows.** Stairs ATE: GLIM odometry **0.106**, GLIM with
  global mapping **0.046**, FAST-LIO2 **1.320** (one row: no loop closure), DLO 0.129. RTE (10 m): GLIM odometry 0.169
  and 0.096 with global mapping, FAST-LIO2 1.137.
- **Our adaptive-voxel GLIM matches both metrics on stairs:** ATE 0.147 against 0.106, RTE (10 m) 0.189 (median 0.103)
  against 0.169. Stock GLIM does not: ATE 2.19, RTE 2.66. The metric is therefore not the explanation.
- **The paper's own ablation says stairs is sensitive to the voxel scale:** without the multi-resolution voxelmap the
  stairs ATE falls from 0.106 to 0.073 m (all other sequences get worse). The paper says the multi-resolution map
  "enables a robust association ... at the cost of a slight accuracy decrease in small indoor environments".
- **Not stated in the paper:** the base voxel size r0 (only "e.g., three levels"), range cut-offs, downsampling, GLIM
  version or commit, the tool that computed ATE for Table V. The supplement's Newer College page is two images.
- **The released code is not the experiment code.** The public history starts in June 2024 ("remove submodules",
  "switch to gtsam_points", "rename to odometry / mapping"); releases v1.0.1 and v1.0.4 (July and August 2024) ship the
  same odometry defaults as our `gpu_2024` variant (0.25 m base voxel, 2 levels, LOOSE initialisation, downsample 1.0 m,
  near cut-off 0.5 m), and that variant fails on stairs (2.1 m). Adaptive voxel resolution arrived on 2024-10-29 (#97),
  after the paper.
- **Our build has the surface-orientation validation** (it is in the pinned gtsam_points); the paper's ablation puts it
  at +0.008 m on stairs, so it does not explain the gap.
- **Reading:** the paper's stairs number came from a finer or differently scaled voxel setting than the released
  defaults, or from the pre-release code, and neither is recoverable from the paper. What we can say is that the
  released defaults fail on stairs, a finer base voxel or the adaptive range recovers the published ATE and RTE, and the
  paper's own ablation points the same way.
