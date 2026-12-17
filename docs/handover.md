# Handover: Swarm-LIO for ground robots, SLAM comparison thread

> **Superseded (2026-12-17):** see `FRONTEND_REVIEW.md`. The beam scripts named below were removed (git history,
> commit `a25cb97`); the C++ front end and the ROS-free Cartographer driver in `cpp_frontend/` replace them.


Branch: `claude/swarm-lio-ground-robots-osegc3` (push only here; do not open a PR unless asked). Work folder:
`usage/27_slam_comparison/`. Repo rules (CLAUDE.md): run `ruff check` before commit, do not mention Claude in commit
messages, commit trailers per the session reminder, update docs when code changes (en and zh_CN if docs change).
User email is private; never send it to an outside service.

## What the user wants now

Build a **beam-model local front end** (each lidar beam is an observation with its own time) with **submaps and a
pose graph**, and make its map and trajectory metrics **catch up with Cartographer**, starting from the L1 noise level,
using compiled code (Cython) and a stronger matcher (GICP / point-to-line ICP). The user proposed a loop:
(1) ICP of the scan against the local map -> pose, (2) per-beam model corrects the scan, (3) ICP of the corrected
scan -> pose. This is implemented (`mode="3pass"` in `beam_pg2.py`).

## State of the results (rooms world, 140 s, same scoring for all)

Scoring: `ate_compare.py` (first-pose-aligned ATE and best-rigid ATE), `map_metrics.evaluate_map(sim, tum, deskew=True)`
(wall thickness, ghost fraction). Floors with true poses: thickness 0.055 / 0.137 / 0.283, ghost 0 / 2.0 / 12.3 % at L1/L2/L3.

| level | Cartographer (IMU+odom, defaults) ATE first-pose / rigid, thickness, ghost | best beam pipeline so far |
|---|---|---|
| L1 | 0.89 / 0.51 cm, 0.056, 0.3 % | `beam_pg2.py` 3pass + pose graph: 7.2 / **0.80 cm**, 0.058, 0.1 % |
| L2 | 3.50 / 1.30 cm, 0.141, 2.4 % | `beam_pg_slam.py` (grid field, old): 16.8 / 3.7 cm, 0.149, 2.4 % (ICP version not run yet) |
| L3 | 2.28 / 1.71 cm, 0.286, 12.8 % | old grid version: 30.8 / 6.6 cm, 0.302, 16.9 % (ICP version not run yet) |

Key finding of the last turns: **much of our ATE is a rigid rotation of the whole frame** (0.2 deg at L1, 0.4-0.6 deg at
L2/L3) and the shape error after rigid alignment is already close to Cartographer's. The likely cause is the start: the
first 15 scans are odometry-only (gyro bias 0.01 rad/s gives ~0.4 deg), and no loop closure re-anchors the frame. I tested this
(`MINCOUNT = 3`: start matching after 3 scans instead of 15, tree rebuilt every scan for the first 30 scans), local-only, 3pass:
first-pose ATE 9.85 -> 8.45 cm, best-rigid 1.89 -> 1.71 cm, frame rotation 0.215 -> 0.196 deg. So the late start is **not**
the main cause; the rotation builds up elsewhere (suspects: gyro bias in `odom_imu` used in the prediction and in the sweep
motion prior, a small yaw bias in ICP, no loop closure to re-anchor). Next: subtract the 0.01 rad/s bias, plot yaw error against
time to see where the 0.2 deg appears.

## What was built (all committed and pushed)

- `beam_ekf/` Cython: `beam_ekf.pyx` (per-beam EKF vs distance field, odometry motion input, static skip), `beam_slam.pyx`
  (online EKF + map; `insert()` writes endpoints/rays at per-beam poses into a grid), `scanmatch.pyx` (compiled correlative
  search `csm`). Build: `cd beam_ekf && python3 setup.py build_ext --inplace` (needs `pip install cython setuptools`;
  generated `.c` files are git-ignored).
- `beam_pg2.py` (current best): per scan, odometry predicts the pose; point-to-line ICP (local line fit on k=6 nearest
  submap points, `cKDTree`) against the older of two active submaps; `mode="3pass"`: rigid ICP, then ICP that also estimates the
  sweep motion (6 parameters, prior = odometry delta), then ICP on the corrected scan; beams written to both active submaps at
  interpolated per-beam poses; pose graph (intra constraints 1e5/1e5, inter constraints from compiled CSM + ICP, accept if
  CSM score >= 0.3 and inlier fraction >= 0.5, weights 1e4/1e5), solved with `cartographer/pose_graph_replay.solve`
  (Huber, sparse; `nfev` arg added). `python3 beam_pg2.py L1` or the scratch driver below.
- `beam_pg_slam.py` (older, grid distance-field matcher; slow and drifts: local-only 106 cm at L1; kept for reference).
- Earlier variants and their results are in `BEAM_EVENT_FRONTEND.md` (per-beam EKF 3.5/16.8/41 cm, interpolation variant
  15.6/20.4/32 cm, feasibility experiments, free-space check) and `README.md` (Cartographer analysis).
- `cartographer/constraint_audit.py`, `pose_graph_replay.py`: audit of Cartographer's pose graph vs ground truth;
  main result: on the aliased warehouse 22.7 % of loop closures are false (4 m / 8 m shifts), re-solving without them gives
  0.042 m vs 1.65 m (see README section "Where the bottleneck is: global map refinement").
- Figures in `figures/` (`beam_filter_vs_cartographer.png`, `interp_vs_cartographer.png`, `global_refinement*.png`,
  `learned_matcher_maps.png`, etc.). No figure yet for `beam_pg2` (make one like `plot_interp_maps.py`).

## Results of the ICP pipeline so far (L1)

| variant | ATE first-pose | rigid | thickness | ghost | time/scan |
|---|---|---|---|---|---|
| grid-field matcher, local only | 106 cm | - | 0.180 | 46 % | 21 ms |
| ICP, odometry deskew, local only | 15.3 cm | - | 0.079 | 4.8 % | 34 ms |
| ICP, 3pass, local only | 9.7 cm | 1.9 cm | 0.061 | 0.0 % | 68 ms |
| ICP, odometry deskew, + pose graph (search every 4) | 9.3 cm | - | 0.057 | 0.1 % | 169 ms |
| ICP, 3pass, + pose graph (every 10 / every 4) | 8.2 / 7.4 cm | 0.80 cm (every 4) | 0.057 / 0.058 | 0.0 / 0.1 % | 143 / 210 ms |

Time per scan is dominated by the pose-graph solve (about 125 s per run) and the Python ICP (30-70 ms); the compiled
correlative search costs 33-77 s per run (was 640-730 s in Python).

## Next steps (in order)

1. Find the source of the 0.2 deg frame rotation (see above; `MINCOUNT = 3` is already the default and helped little), then rerun L1 with
   the pose graph and run **L2 and L3** with `mode="3pass"` (not done yet for the ICP pipeline).
2. Compare with Cartographer with the same function (`ate_compare.py`); report both first-pose and best-rigid ATE, and note that
   Cartographer defaults were not tuned.
3. Pose graph: intra constraints are very confident (sigma 3 mm). Try weighting them by the ICP residual/inlier fraction, and
   check why 5 600 inter constraints do not remove more error than 2 300 (7.4 vs 8.2 cm).
4. Gyro: the odometry input `odom_imu` carries a 0.01 rad/s bias (Cartographer runs subtract it with `IMU_BIAS=0.01`).
   Subtract it for the beam pipeline too, or estimate it.
5. Speed: ICP and the field rebuild are still Python/scipy. Move the ICP into Cython (or use a grid-based line fit) and
   reduce the pose-graph cost (fewer solves, `nfev`).
6. Update `BEAM_EVENT_FRONTEND.md` with the ICP / 3pass / rigid-ATE findings, make a map+trajectory figure for `beam_pg2`
   (L1-L3), and mention that the earlier table values for the beam variants were raw ATE (start = ground-truth pose, no alignment).
7. Real data: the pipeline has only been run on the simulator. The real museum bag scans (`dn/real_scans.npz`,
   1079 beams, 270 deg FoV, 38 Hz) need beam geometry from the npz (not 1440 beams) and odometry or IMU input.

## Things that went wrong (do not repeat)

- ROS domain ids above 232 fail silently (use <= 232); Cartographer runs: `cartographer/run_offline.sh <sim> <out> 1 odom_imu`
  with `IMU_BIAS=0.01`; ROS Python needs `/usr/bin/python3.12` (default python3 is 3.13).
- A half-cell offset between the occupancy grid and the field lookup made the online beam filter worse than odometry (94 cm).
- Matching a scan against a thresholded occupancy grid's distance field leaves per-scan errors of a few mm that accumulate
  over submap hand-offs; point-to-line ICP on the submap points fixed most of it (106 -> 15 cm local-only).
- Ablations in the notes that did not help: blurred probability grid instead of distance field (worse), tighter distance gate,
  stronger odometry prior, writing the map delayed by one chunk (no change).
- Output of two concurrent runs with the same output file name overwrites (`pg2_L1_3pass.tum` is the last finished run).
- Long runs: put them in the background and watch the log; foreground commands are cut at 10 minutes.

## Where files and data live

- Simulated data and run outputs: `/tmp/claude-0/s/840028564401/scratchpad/dx/` (`nz_L1..L4` data, `bs_carto_L*` Cartographer
  runs on them, `pg_L*.tum` old grid pipeline, `pg2_*` ICP pipeline). Scratchpad is session-local and can vanish; regenerate
  with `sim_generate.py` (rooms world, noise levels L0-L4 described in README) and `run_offline.sh`.
- Scratch driver: `/tmp/claude-0/s/840028564401/scratchpad/pg2_try.py <L> <mode> <search_every>`.
- Other data (scratchpad, may vanish): `dn/real_scans.npz`, `dn/lm.pt` (learned matcher model), `official/` (the official
  Deutsches Museum bag and pbstream).

## Earlier threads (done, for context)

Learned scan matcher (`learned_matcher.py`, held-out step error 9.5 -> 1.4 cm but drifts as a front end; no longer pursued as
odometry per user), realism check of the simulator against the real bag (`realism_report.py`), covariance calibration,
literature search, Cartographer global-refinement audit, published report artifact (marked superseded).

## Uncommitted

Nothing: everything is committed and pushed (`git status` was clean).
