# Modular 3-D lidar SLAM (SE(3) counterpart of the 2-D framework)

A front end and a back end built from swappable modules, mirroring the 2-D framework in
[`waxz/slam-dev`](https://github.com/waxz/slam-dev) (`slam_modules.hpp`: `IOdometry`, `IScanMatcher`, keyframe map,
pose-graph back end) and following its 3-D plan (`docs/lio_design.md`, `docs/lidar_3d_extension.md`, section 5:
keyframes, odometry edges, Scan Context + position candidates, ICP verification with overlap / degeneracy /
consistency tests, robust pose graph, decoupled correction). Pure Python (numpy, scipy), no ROS, no PCL.

```
frame (points + per-point time, wheel odometry, gravity)
  -> IPreprocessor   crop + voxel filter                                 frontend/preprocess.py
  -> IOdometry       motion prior of the sweep (wheel | constvel | none) frontend/odometry.py
  -> IDeskewer       undistort each point by its fire time               frontend/deskew.py
  -> IScanMatcher    point-to-plane ICP on SE(3), degeneracy remap       frontend/matcher.py
  -> ILocalMap       sliding window of sweeps, k-d tree                  frontend/local_map.py
  -> IKeyframePolicy 1 m / 15 deg                                        frontend/policy.py
        |
        v  keyframes (front-end pose never changes)
  PoseGraphBackend                                                       backend/backend.py
     IDetector   radius | scancontext | combined                         backend/detectors.py
     IVerifier   submap ICP: overlap, median residual, degeneracy,
                 shift bound; a loop is held until a neighbouring
                 candidate agrees                                        backend/verifier.py
     IOptimizer  sparse LM on SE(3), robust kernel, gravity priors       backend/optimizer.py
```

Modules register with `@register(kind, name)` (`registry.py`); a pipeline is a dict of names and options:

```python
from lidar3d_slam import SlamPipeline

pipe = SlamPipeline(
    {
        "odometry": "constvel",
        "matcher": ("p2plane", {"k": 10}),
        "local_map": ("window", {"n_scans": 20}),
    },
    backend={"detector": "combined"},
)
for frame in frames:
    pipe.process(frame)  # front-end pose of the sweep
pipe.finalize()  # final solve; pipe.res.poses_opt, pipe.map_points()
```

Adding a stage = one class implementing the interface in `interfaces.py` plus `@register`.

## Simulator

`sim.py` casts every beam from the robot pose at the beam's own time (so sweeps are motion-distorted like a real
spinning lidar's): 16-ring, 30 deg, 360 azimuth steps, 10 Hz, 6-DOF platform wobble, a ring corridor
(40 x 30 m, 6 m wide, rotationally symmetric on purpose) with pillars and crates, wheel odometry with a scale error
and a yaw-rate bias, and a gravity (roll / pitch) measurement. `run.py --level L0|L1|L2` sets the noise.

## Use

```
python run.py --level L1                 # one run, front end vs front end + back end
python bench.py --level L2               # module-swap table
python plot.py --level L2 --config weak  # map + trajectories figure
python -m pytest -c /dev/null --rootdir=. tests
```

## C++ implementation (`cpp/`)

The same framework in C++17, built like `slam-dev`'s `cpp_frontend`: header-only, no ROS, CMake, `-ffp-contract=off`,
optional ASAN, optional OpenMP. Eigen is the only dependency (a small k-d tree and a sparse LM solver on Eigen's
`SimplicialLDLT` are in the headers; Ceres is not needed). The Python package stays as the reference and the simulator.

| header (`cpp/include/l3d/`) | content |
|---|---|
| `se3.hpp`, `types.hpp`, `kdtree.hpp` | SE(3) on 4x4 matrices, `Frame` / `Keyframe` / `Edge`, k-d tree with kNN |
| `interfaces.hpp`, `registry.hpp` | the nine module interfaces; `L3D_REGISTER(Iface, "name", Class)` and `Registry<Iface>::build(name, Params)` |
| `frontend.hpp` | voxel preprocessor, wheel / constvel / none odometry, motion deskew, window map, point-to-plane ICP, keyframe policy |
| `backend.hpp` | Scan Context, radius / scancontext / combined detectors, ICP verifier, sparse LM (per-edge robust weights), `PoseGraphBackend` |
| `pipeline.hpp`, `evaluate.hpp`, `io.hpp` | wiring from a `Params` table, ATE, sequence and pose files |

```
cmake -S cpp -B build && cmake --build build -j       # slam3d and test_l3d
ctest --test-dir build                               # unit tests
python cpp/tools/export_seq.py --level L2 --out /tmp/seq_L2     # simulated sequence -> /tmp/seq_L2.l3s, _gt.txt
build/slam3d --list                                  # registered modules
build/slam3d /tmp/seq_L2.l3s --gt /tmp/seq_L2_gt.txt --out poses.txt --out-opt poses_opt.txt --map map.xyz
build/slam3d /tmp/seq_L2.l3s --gt /tmp/seq_L2_gt.txt --set deskewer=none --set match.k=10 --set be.det.radius.radius=8
python cpp/tools/plot_cpp.py /tmp/seq_L2_gt.txt poses.txt poses_opt.txt map.xyz figures/lidar3d_cpp.png
```

Options are `--set key=value`: module names (`odometry`, `deskewer`, `matcher`, `local_map`, `preprocessor`,
`keyframe_policy`) and per-module options with a prefix (`pre.` `odo.` `desk.` `match.` `map.` `kf.`, back end `be.`
with `be.det.` `be.ver.` `be.opt.`, and `backend=0` or `--no-backend`).

## Results (simulated ring corridor, 759 sweeps, 112 m, one lap)

Both implementations run the same sequence (L2: 4 cm range noise, 5 % dropout, 4 % wheel scale error, 0.01 rad/s
yaw bias). ATE is first-pose aligned / best-rigid; "end" is the loop-closure drift at the last sweep.

| run | front end only | + pose graph | loop edges |
|---|---|---|---|
| Python, wheel + deskew | 7.9 / 1.7 cm, end 8.2 | 2.5 / 0.9 cm, end 2.5 | 14 |
| C++, wheel + deskew | 8.3 / 2.0 cm, end 9.8 | 2.3 / 0.9 cm, end 2.4 | 14 |
| Python, wheel, no deskew | 31.2 / 13.8 cm, end 60.3 | 7.8 / 5.4 cm, end 6.0 | 17 |
| C++, wheel, no deskew | 30.2 / 13.4 cm, end 60.3 | 7.7 / 5.3 cm, end 6.6 | 17 |
| Python or C++, constant velocity (no odometry) | diverges (corridor is degenerate along its axis) | no loops found | 0 |

Speed per sweep (5600 points, 1500 after the voxel filter), front end only, best of three runs on a quiet machine:
Python about 105-180 ms; C++ with the window map and k-d tree 7.8 ms (32 ms at first, before the matcher kept each
point's plane between iterations and the k-d tree stored its points in leaf order); C++ with the incremental
voxel-hash map (`local_map=ivox`, the iVox of Faster-LIO, **the default of the C++ build**; the window map is `--set local_map=window`) **2.2 ms on one thread, 1.7 ms on 2, 1.25 ms on 4
cores** (OpenMP). The same binaries' first iVox version (commit `cc85884`) took 5.4 ms in the same session. Husky (60
sweeps of about 100k raw points): 2.5 ms on one thread, 2.1 ms on four (the voxel filter of the raw cloud dominates
there). On the simulator the matcher needs 2.7 ICP iterations and 1.03 neighbour searches per sweep (wheel odometry
predicts well), so there is nothing left to merge there. Instruction counts (callgrind, 150 sweeps) fell from 1.89 G to
1.26 G over the last two rounds. (An earlier version compared this with "1.2 ms per scan" for FAST-LIO.
That is the time of its Kalman gain alone; the paper gives 6.7-25 ms per scan, FAST-LIO2's 11.5-31.6 ms.) KITTI is
on KITTI (about 5000 matched points per sweep) it takes 15-70 ms with the plane matcher, 4 threads (see the KITTI section). The C++ numbers are within a centimetre of the Python ones; they are not bit-identical
(different k-d tree tie order, float32 points in the exported file).

![C++ map and trajectories](figures/lidar3d_cpp.png)

What the runs show:

- **Deskew matters, the back end repairs what is left.** Without deskewing the front end drifts 60 cm over the lap;
  the back end brings it to 6 cm. With deskewing the lap closes to 2.5 cm.
- **The corridor is rotationally symmetric on purpose.** Candidates on the opposite side of the ring fit with
  overlap about 0.9 and median residual 5 mm, and are only rejected by the shift bound and by the odometry-chain test
  (a loop may differ from the chain by at most 5 chain sigmas). Fitness alone accepts them, which is the aliasing
  failure the 2-D audit found in Cartographer.
- **A robust kernel hides real loops.** With a Cauchy kernel (scale 2) the solver treated the one loop that corrects 60 cm of
  drift as an outlier and left the drift in place; the linear solve closed it to 6 cm. The default is therefore
  linear, with bad loops kept out by the verifier, the neighbour-agreement hold, the chain test and the post-solve
  residual test. (Python needed a gauge fix too: an anchor residual under a robust kernel drifts; node 0 is now held fixed.)
- **No relocalisation.** If the front end loses the map (constant velocity without odometry, or a very weak matcher)
  nothing recovers it; the back end cannot help a trajectory that left the map.
- With this clean simulator the front end alone is already good on the first lap (3.6 cm drift at L1), so the
  back end's gain is measured on the degraded settings above, not on L1.

## Real data: MOLA Husky fragment

`real_husky.py` runs the pipeline on a real recording: Clearpath Husky outdoors with an Ouster (17.3k points per sweep,
per-point time), 60 sweeps at 2 Hz, platform wheel odometry at 18 Hz, and a ground truth from registering each sweep to
a map (3 cm / 0.2 deg standing still). Source: `MOLAorg/mola_test_datasets`, `datasets/ual/husky_benches` (BSD-3
repository; the data keeps its authors' licence). The robot stands still for 18 s, then moves 1.8 m (a short
manoeuvre with a 20 deg turn) in a scene that constrains the position along a long wall only weakly. The 2 Hz
decimation is handled in the loader: odometry is the motion over the 0.5 s interval and the point times are scaled so
the deskew uses a fraction of it. No loops exist, so only the front end is exercised.

| config (Python and C++ agree to 0.1 cm) | ATE first-pose / rigid | RPE per sweep |
|---|---|---|
| wheel + deskew | 7.9 / 7.4 cm | 6.3 cm, 1.28 deg |
| wheel, no deskew | 7.7 / 7.2 cm | 6.2 cm, 1.26 deg |
| ICP only (identity prediction) | 15.8 / 14.7 cm | 8.5 cm, 2.1 deg |
| constant velocity (no odometry) | 381 / 273 cm, diverges | 38 cm, 37 deg |
| wheel odometry alone | 8.1 / 7.4 cm | 6.0 cm, 1.30 deg |

Reading it:

- **The tracker runs on real Ouster data** without a rejected match or a parameter change from the simulator.
- **The ground truth, not the tracker, limits these ATE numbers.** The same-size error (7-8 cm) appears for the
  odometry alone. A check that needs no ground truth, the median plane residual of each sweep against its
  neighbours under a trajectory, gives 5.4 cm for the ground truth, 1.2 cm for the odometry and 0.9 cm for the SLAM
  pose: the SLAM trajectory places the sweeps most consistently, and the "ground truth" is the least consistent with
  the sweeps themselves (it comes from a map registration, whose offsets are not the sweep-to-sweep geometry).
- **Deskew has no measurable effect here** (0.5 s sweeps at 2 Hz decimation, speeds below 0.4 m/s, turn rates
  below 40 deg/s), unlike the simulator where it cut the lap drift. Not tested: fast motion, loops, a larger
  real sequence (Newer College quad-easy is 10.8 GB and was not downloaded), and the back end on real data.


## Real data with loops: KITTI odometry sequence 06

Sequence 06 (Velodyne HDL-64, 1101 sweeps, 1233 m, an out-and-back route whose second half revisits the first, 2711 pairs of sweeps within 5 m and more than 100 m of path apart in the ground truth). The scans come straight from the benchmark's velodyne zip by HTTP range requests (84 GB archive, 2 GB read), the poses and calibration from the small zips; `real_kitti.py` builds the lidar ground truth. KITTI is CC BY-NC-SA 3.0.

**What was run.** The back end was first tested on its own (the front end did not track this data until the pose-orthonormality fix below), in `slam3d --odom-poses`: the real scans, with an odometry made from the ground-truth motion plus a 1 % translation scale error, a 0.005 deg/sweep yaw bias and noise, which drifts 24 m over the route (what a good LiDAR odometry does over 1.2 km). The back end gets no ground truth.

```
python real_kitti.py gt --seq 06 --out gt06.txt            # lidar poses in the first sweep's frame
python real_kitti.py drift --gt gt06.txt --out odom06.txt  # drifting odometry
build/slam3d --kitti velo06 --gt gt06.txt --odom-poses odom06.txt --set pre.voxel=0.4 --set pre.rmax=50 \
             --set be.det.sc.rmax=50 --loops loops06.txt --out-opt opt06.txt --map map06.xyz --out base06.txt
python real_kitti.py loops --gt gt06.txt --loops loops06.txt   # are the accepted loops real revisits?
```

| | odometry | + pose graph |
|---|---|---|
| ATE, first pose aligned | 9.6 m | 2.2 m |
| ATE, best rigid alignment | 5.4 m | 1.4 m |
| error at the last sweep | 24.0 m | 3.8 m |

- **Loops:** 468 candidates (radius and Scan Context) reached the verifier. 404 were accepted and all 404 are real revisits in the ground truth (0 false); their pose error against the ground truth is a median 5.0 cm and a maximum 11.4 cm, 0.10 deg. 56 were rejected as degenerate (translation not observable in every direction) and 8 on fitness. 2 min for the whole sequence (919 keyframes).
- **Why 2.2 m is left:** the loops tie sweeps 830-1100 to sweeps 0-295 in parallel rungs (residual 1 cm after the solve). A rung closes the sum of the drift of the two stretches it joins, not each stretch; the part of the drift on the stretch between the anchor and the first rung is shared with the stretch on the way back, and a graph cannot tell them apart.
- **Chain test needed a drift term.** The first version bounded a loop's correction by 5 sigma of the odometry chain's random walk (sqrt of the summed variances). The real drift is systematic, proportional to the distance travelled, and that bound threw away 1340 of 1444 loops, every one of them real with 5.7 cm pose error. The bound is now the random part plus `drift_rate` (3 %) x path (and `rot_rate`, 3e-4 rad/m); nothing real is dropped (0 of 404). The bound is a parameter that depends on the odometry; with a tighter odometry model it can be tighter.

![KITTI 06](figures/kitti06_backend.png)

**The front end tracks the whole sequence (1101 sweeps, 1233 m, 0 rejected matches).** The earlier divergence at sweep 36-40 was a numerical bug, not the matcher or the map: poses were composed as `T_ * (T_prev^-1 T_)` with `inv()` taking the rotation's transpose, which amplifies any departure from orthonormality by about 2.4x per sweep (1e-12 after 4 sweeps, 2 % by sweep 36), until the matrices were no longer rotations. The simulator and Husky runs (wheel odometry, short) never reached that. The pipeline now re-projects the predicted and the estimated pose onto the nearest rotation (`orthonormalized`, se3.hpp). Found by dumping the matcher's inputs at the failing sweep and seeing a start pose with 1.007 / 1.002 / 1.022 on the diagonal.

| KITTI 06, LiDAR only (constant velocity, no deskew), C++ | p2plane + iVox | p2point + iVox |
|---|---|---|
| ATE first pose / best rigid | 3.2 m / 1.1 m | 2.7 m / 0.95 m |
| error at the last sweep | 7.2 m (0.6 % of 1233 m) | 6.0 m (0.5 %) |
| front end ms/sweep (4 threads) | 69 | 116 |
| with the back end: accepted loops (real / false) | 415 (413 / 2) | 469 (467 / 2) |

```
python cpp/tools/kitti_download.py 06                       # scans; poses and calib from the small zips
python real_kitti.py gt --seq 06 --root <kitti dir> --out gt06.txt
# plane matcher (default)
slam3d --kitti velo06 --gt gt06.txt --set odometry=constvel --set deskewer=none --set pre.voxel=0.5 --set pre.rmax=50 \
       --set lost=coast --set init_speed_max=2 --set max_corr_t=3 --set map.voxel=1.0 --set map.res=0.15 \
       --set map.max_pts=60 --set map.nearby=19 --set be.det.sc.rmax=50 --set be.voxel=0.4 --loops loops.txt
# point-to-point matcher with an adaptive gate (KISS-ICP style): add
       --set matcher=p2point --set pre.voxel=1.0 --set pre.rmin=5 --set pre.rmax=100 --set map.nearby=27 \
       --set map.radius=100 --set map_voxel=0.3
```

`p2point` needs a map much denser than its gate (the map is built from a finer cloud, `map_voxel`, than the one that is matched). The adaptive gate counts only model errors above `min_motion` 0.1 m and learns from the accepted match only (`IScanMatcher::accepted`); counting every match, or the trial matches of the start-speed search, shrank it to the minimum and lost the track. `init_speed_max=2` is needed: from rest the first sweep has no velocity estimate, and without it the ICP settles on a 9 cm step instead of 1.2 m.

**What the back end does here.** The pose graph cannot reduce the drift of the outbound leg (5.8 m at sweep 300 for p2point), because nothing observes it; it corrects the inconsistency between revisits. For the 469 revisit pairs the relative-position error against the ground truth is a median 0.10 m (max 0.29) from the front end and 0.04 m (max 0.13) after the pose graph, while the global ATE does not change (2.7 -> 2.75 m). The earlier test on injected odometry drift (above) shows the back end reducing a drift that the loops do observe. Two of the accepted loops per run are not within 5 m in the ground truth; they did not move the result, and the residual test did not drop them.

Debug aids left in: `--info file` (per sweep ms, rms, matched points, iterations, gate), `L3D_DBG=1` (p2point iteration trace) and `L3D_DUMP=n` (writes the source, map and start pose of the n-th p2point match to files in the scratchpad; the path is hard-coded for this session).

Also fixed on the way:
- the prediction for a sweep used the motion the odometry module reported one sweep earlier; for a velocity-based module (constant velocity) that is a two-sweep lag. It now asks the module after its feedback. (Simulator and Husky results with wheel odometry are unchanged; Husky with constant velocity got worse, 54 -> 381 cm, because the lagged prediction had been damping it.)
- `lost=coast` keeps the predicted motion when a match is rejected (the default `stop` assumes the robot stopped, which is right for a slow robot and wrong for a car at 12 m/s);
- `init_speed_max` tries forward steps 0..max for the second sweep and keeps the best fit (a vehicle starts with unknown speed).

### iVox local map (`local_map=ivox`, the C++ default)

`IVoxMap` (C++ only, `cpp/include/l3d/frontend.hpp`) keeps the map in a hash of `voxel`-sized cells instead of a window of sweeps with a k-d tree rebuilt on each insertion. A sweep is inserted point by point (one point per `res` ball, at most `max_pts` per cell), cells further than `radius` from the robot are dropped, and a query's neighbours come from its own cell and the cells around it (`nearby` = 7, 19 or 27). The matcher now reads the map only through `ILocalMap::knn`, so the two maps are interchangeable; the back end's submap matching goes through `CloudMap`.

| | window + k-d tree | iVox |
|---|---|---|
| simulator L2, front end ms/sweep (1 thread) | 7.8 | 2.2 |
| simulator L2, ATE first pose / rigid | 5.2 / 1.5 cm | 3.2 / 0.9 cm |
| simulator L2 with the back end | 2.5 / 0.9 cm, 14 loops | 2.8 / 1.0 cm, 14 loops |
| Husky, ms/sweep (1 thread), ATE rigid | 8.1, 7.4 cm | 2.5, 7.5 cm |

Limits: the search reaches about one `voxel` size around the query, so the voxel must be at least the correspondence gate you rely on (the default 0.5 m with 7 cells is for the simulator and Husky). On KITTI (sparser, 0.5 m source voxels) the defaults reject every match; `map.voxel=1.0 map.res=0.15 map.max_pts=60 map.nearby=19` tracks as well as the window map The map forgets by distance, not by age, so a revisit finds the old points again as long as they are inside `radius`. There is no Python version of iVox.

The iVox table is open addressing (linear probing, backward-shift erase, pool slots reused) and prunes distant cells every `prune_every` (4) insertions. The matcher fits the plane with a closed-form 3x3 eigen solve (trigonometric roots plus a cross product, checked against Eigen in the tests), accumulates the normal equations in one pass, and the neighbour search keeps the k best unordered (the plane fit does not need them sorted) with points stored as floats per cell. The voxel filter of the raw cloud uses a flat hash set. Tried and left at the defaults: smaller cells or a coarser `res` cut the neighbour search by 15-25 % but raised the simulator ATE (rigid 0.9 -> 1.2-1.4 cm). Not done: an IMU-style motion prior (the data here has wheel odometry or none; KITTI odometry has no IMU) and fewer ICP iterations (the simulator already needs 2.7).

**Default change.** The C++ `slam3d` now builds `ivox` unless `--set local_map=window` is given (the Python reference keeps the window map, so the two implementations differ here by design; their results still agree to about a centimetre on the simulator). Effect of the switch on the simulator without deskew, the one case that changed visibly: front end 30.2 / 13.4 -> 27.5 / 10.6 cm (first pose / rigid), with the back end 7.7 / 5.3 -> 10.5 / 4.8 cm (end drift 6.6 -> 7.3 cm). With deskew, and on Husky, nothing moved. The iVox defaults (0.5 m cells, 7 neighbours) are tuned for the simulator and Husky; for the sparser KITTI source scans use `--set map.voxel=1.0 --set map.res=0.15 --set map.max_pts=60 --set map.nearby=19` or `--set local_map=window` (the KITTI back-end test, which takes poses from outside, does not use a local map).

### Rotating about the sensor (`match.center=1`, default)

The plane matcher's Jacobian used the world point, so rotations were about the world origin and coupled to translation by the distance from the origin (hundreds of metres late in a KITTI run). With `center=1` the rotation is about the current sensor position (`x' = x + w x (x - t) + v`, update `t' = t + v`). Same accuracy everywhere (KITTI 06 plane matcher: ATE 3.2 / 1.1 m both ways, simulator front end 3.2 -> 3.0 cm, Husky unchanged); fewer iterations on KITTI (3.9 -> 3.2 per sweep) and about 10 % less time (10.6 -> 9.6 ms/sweep, 4 threads). `match.center=0` restores the old parameterisation. Not applied to `p2point`, whose gate and prior are written for the old one.

## IMU odometry, mid-sweep deskew, turn-aware gate and re-seed (Newer College OS0-128)

`odometry=imu` (C++): the sweep's rotation is the gyro integral (bias learned online from the matched rotation), the
translation repeats the previous velocity in the new body frame. Needs an L3S2 sequence (L3S1 plus the IMU samples of each
sweep; `lio/tools/l3d_eval.py` of slam-dev writes it from a LID1 recording and scores the run). `desk.ref=0.5` brings the cloud
to mid-sweep and the pose then belongs to that time (stamp it `+0.05 s`): referencing the sweep start with a velocity-only
translation was unstable, and scoring a mid-sweep pose at the sweep start costs about 1 cm on quad-easy.

Ported from the 2-D work, tested on math-hard (fast shaking, up to 175 deg/s), quad-easy and stairs, one run each, same settings:

| front end ATE (m) | quad-easy | math-hard | stairs |
|---|---|---|---|
| `odometry=imu`, `desk.ref=0.5` | 0.0730 | 1.179 | **0.184** |
| + turn-aware gate (`turn_tau=0.03`, the correspondence gate widened with the predicted turn rate) | | 4.18 (7.3 with all stages widened) | |
| + re-seed on rejection only (`rescue_deg=4`) | | 8.56 | |
| + re-seed on a poor match too (`rescue_deg=4 rescue_q=1.5`) | 0.0730 (never triggers) | **0.0689** | 0.2016 |
| same, `rescue_q=2.0` | 0.0730 | **0.0667** | 0.398 |

- **The failure on math-hard was an accepted match, not a rejected one:** around 125 s the residual doubles (0.071 against a typical
  0.037, 10 iterations against 5), the pose jumps 0.7 m and nothing is rejected. Re-seeding only after a rejection made it
  worse; re-seeding when the residual exceeds `rescue_q` times its running level, from yaw-rotated, half-step, stopped and
  translated seeds (best median residual, accepted only if it clearly beats the poor match), fixes it (1.18 -> 0.069 m).
- **Widening the gate with the turn rate hurts:** more distant wrong planes enter the fit. Off by default (`turn_tau=0`).
- **Not a free win:** stairs is 10 % worse with `rescue_q=1.5` and 2x worse with 2.0. The rescue is off by default
  (`rescue_deg=0`); `rescue_deg=4 rescue_q=1.5` is the setting measured here. The settings were chosen on math-hard.

## The back end on someone else's odometry (Newer College OS0-128, December 2026)

`slam-dev/lio/tools/l3d_backend_eval.py` feeds FAST-LIO2 (`lio_ref`) or GLIM-odometry poses to `slam3d --odom-poses` (no front
end, zero start, no ground truth) and scores the input and the optimised trajectory (ATE, m; IMU against ground truth,
Umeyama SE(3)). Same settings everywhere: `pre.voxel=0.4 pre.rmax=50 be.det.sc.rmax=50 be.voxel=0.4`.

| input odometry -> optimised | quad-easy | math-hard | stairs |
|---|---|---|---|
| FAST-LIO2 (`blind` 1 m on stairs) | 0.0689 -> 0.0686 (268 loops) | 0.0613 -> 0.0657 (46) | 0.421 -> 0.405 (33) |
| GLIM odometry, adaptive voxels | 0.0702 -> 0.0698 (268) | 0.0517 -> 0.0605 (50) | 0.165 -> **0.107** (32) |
| `be.ver.sigma_scale=4`, FAST-LIO2 / GLIM | 0.0684 / 0.0695 | 0.0629 / 0.0563 | 0.418 / 0.0999 |

Every accepted loop is a real revisit (index gap 400-1000 sweeps). Each loop scored against the ground truth, next to the
odometry's own relative error between the same two sweeps (median, cm):

| | quad-easy | math-hard | stairs (FAST-LIO2 / GLIM) |
|---|---|---|---|
| loop registration error | 3.1 / 3.3 | 8.0 / 7.2 | 7.2 / 6.7 |
| odometry relative error | 3.2 / 3.0 | 9.4 / 7.7 | 7.8 / **36.9** |
| loop closer to the truth than the odometry | 41-42 % | 59 / 38 % | 55 / **100 %** |

- **The same lesson as the 2-D sub-map alignment:** a loop is worth adding only where the odometry's drift between the two
  sweeps exceeds the registration's own error (3-8 cm, 0.3-2.6 deg here). Only GLIM on stairs drifts that much (37 cm), and
  that is where the back end helps (0.165 -> 0.107 m, as good as the paper's 0.106).
- **On math-hard the loops hurt:** their errors are about as large as the odometry's and they are correlated (they all tie the same
  revisited stretch). Widening the loop sigma (`be.ver.sigma_scale`, default 1 = the verifier's own 3 cm / 0.6 deg, which is
  about half the measured error) reduces the harm but does not remove it (0.0605 -> 0.0563 at 4x); with the loops
  ignored (`sigma_scale=1000`) the output equals the input, so the back end itself adds nothing.
- **A finer verification voxel (`be.voxel` 0.2, 0.3 against 0.4) changes nothing.**

## What was behind the tuned front-end parameters (Newer College OS0-128, December 2026)

An earlier version of this section recommended `map.res=0.1` and the re-seed from single runs. Repeating every setting under
five input changes that should not matter (`pre.rmax` 50 +- 0.3 m, `pre.rmin` 0.8 +- 0.01 m;
`slam-dev/lio/tools/l3d_grid.py`) showed what they were compensating for.

**1. The matcher solved about the world origin** (`match.center=1` fixes it). Far from the start, a small heading correction
needs a large translation of the origin, and the trust region (0.5 m) cut it. **2. The gyro prediction was half a sweep late**
(`gyro_mid=1`): with `desk.ref=0.5` a pose belongs to mid-sweep, but the gyro was integrated from sweep start to sweep start.
Against the ground truth's turn per sweep the late window is wrong by 0.95 / 1.67 deg rms (quad-easy / math-hard), the right one by
0.11 / 0.20 deg. `gyro_deskew=1` moves the points along the measured rotation instead of a constant rate.

ATE (m), median [min .. max] of the five runs, front end only, **no re-seed**:

| | quad-easy | math-hard | stairs |
|---|---|---|---|
| neither fix, `map.res=0.10` | 0.0716 | 2.79 [0.98 .. 26.1] | 0.152 [0.098 .. 0.185] |
| `match.center=1`, 0.10 | 0.0715 | 0.0560 [0.055 .. 0.058] | 0.142 [0.100 .. 0.173] |
| `match.center=1`, 0.15 | 0.0730 | 0.0804 [0.066 .. 1.09] | 0.349 [0.171 .. 3.32] |
| `match.center=1`, 0.07 | 0.0711 | 0.0734 [0.068 .. 1.37] | 0.142 [0.120 .. 0.178] |
| + `gyro_mid=1`, 0.10 | 0.0715 | **0.0520 [0.051 .. 0.053]** | 0.136 [0.111 .. 0.507] |
| + `gyro_mid=1 gyro_deskew=1`, 0.10 | **0.0706** | 0.0561 [0.055 .. 0.057] | 0.143 [0.087 .. 1.19] |
| the same, 0.15 | 0.0707 | 0.0788 [0.078 .. 0.082] | 0.185 [0.127 .. 2.48] |
| the same, 0.07 | 0.0702 | 0.0558 [0.055 .. 0.057] | 0.138 [0.124 .. 0.222] |

- **math-hard:** with both fixes no run fails at any spacing, and the re-seed is not needed. 0.15 stays less accurate.
- **stairs is not solved by these two fixes** (see the next section): results differ by 2x or more between runs that should be equal, and some runs fail. No setting here is
  shown to be better than another, and the earlier "0.202 -> 0.127 m with `map.res=0.1`" was within that spread.
- `gyro_deskew=1` without `gyro_mid=1` fails on math-hard (2.35 m): use them together.
- **Full cells matter:** at 0.10, 78-84 % of the new points on quad-easy and math-hard are refused because the cell holds `map.max_pts=60`.
  Lifting the cap made it worse on all three (0.0756 / 0.0720 / 0.266, with the re-seed on).
- Tried and worse: planes on a fixed 0.3 / 0.5 m patch (`match.patch`; 0.64 / 0.54 m on quad-easy, not run on the others).
- All settings were chosen on these three sequences; nothing here is a held-out result. The fixes are on by default since
  2026-12-23 (`match.center`, `gyro_mid`, `gyro_deskew`; 0 switches them off). `match.center` also applies to the loop verifier.

## Stairs: one resolution does not fit a stairwell and a quad (December 2026)

Nearly every stairs run stumbled at 33 s and 92-95 s, the same place (z about 3.3 m) on the way up and down. There 77 % of the
points are nearer than `pre.rmin` (0.8 m), the 0.3 m voxel leaves 340-430 points, and their normals hold the height with the
weight of 10-15 points (start area: about 440). The planes were fitted on patches of 0.23 m radius; the steps are 0.17 m.
Only settings that made the patches smaller than a step were stable: a finer voxel alone, `pre.rmin=0.3` alone or a finer `map.res`
alone were not, and with 1 m cells `map.max_pts=60` starves the stairwell (over 90 % of the new points refused at `map.res=0.05`).

`pre.target_n=N` refines the voxel (x0.75 per step, down to `pre.voxel_min=0.1`) while a sweep keeps fewer than N points, and scales
`map.res` by the same factor and the cell limit by 1 / factor^2. Use it with `map.voxel=0.5 map.max_pts=15` (in an open scene the
same density as 1.0 / 60). ATE (m), median [min .. max], front end only, `map.res=0.10`, no re-seed; 10 runs on stairs, 5 elsewhere:

| | quad-easy | math-hard | stairs |
|---|---|---|---|
| `map.voxel=1.0 map.max_pts=60` | 0.0706 | 0.0561 [0.055 .. 0.057] | 0.134 [0.076 .. 1.94] |
| `map.voxel=0.5 map.max_pts=15` | 0.0703 | 0.0543 [0.054 .. 0.055] | 0.131 [0.085 .. 0.214] |
| + `pre.target_n=1500` | 0.0703 | 0.0543 | **0.083 [0.064 .. 0.099]** |
| + `pre.target_n=2000` | 0.0703 | 0.0543 | 0.094 [0.074 .. 0.125] |
| + `pre.target_n=3000` | 0.0703 | 0.0543 | 0.083 [0.076 .. 0.104] |

Off by default (`pre.target_n=0`; `config/lidar_imu.conf` sets 1500). It was developed on this stairs recording; the next section scores
unseen ones, but no unseen stairwell.

**A coarser filter for open places (26 December 2026).** `lidar_imu.conf` now has `pre.voxel=0.5` (before: 0.3) and `pre.scale_ref=0.3`: the map's spacing shrinks where the filter in use gets finer than `scale_ref`. Without it, the spacing followed
the ratio to `pre.voxel`, and a coarser start value made the map of narrow places finer by accident (stairs 9.1 cm). ATE in cm, one run each; the back end is the final graph:

| | stairs | cloister | quad-medium | quad-hard | quad-easy | math-hard |
|---|---|---|---|---|---|---|
| odometry, 0.3 → 0.5 | 7.15 → **6.01** | 5.55 → **5.22** | 6.11 → **5.95** | 5.36 → **5.16** | 6.94 → **6.90** | 5.18 → **4.89** |
| with back end | 7.65 → **6.20** | 5.28 → **4.96** | 5.99 → **5.84** | 5.32 → **5.03** | 6.94 → **6.91** | 5.16 → **4.91** |

A third less time per sweep outdoors. Cloister and quad-medium had not been seen with 0.5 before; the rules were written first (`docs/realtime_design.md`, section 2). Stairs varies by 1 to 3 cm with any small change: medians of 7 are 7.15 and 6.23.
With `--set pre.voxel=0.3` the poses are those of the version before, byte for byte.

*The price: long losses.* Sweeps missing for 1 to 2 s, or useless for 1 or 3 s, at four start times on math-hard and stairs (32 cases). Up to 2 s nothing got worse in kind. After **3 s without a usable sweep** 2 of 8 cases end within 0.5 m instead of 4 of 8
(two new misses of 0.7 and 0.8 m). Few cases, but fewer points do give less to hold on to when the prediction is far off. That case needs relocalisation in any event (`docs/cases/lost_sweeps.md`).

The tables below and above are from the time of 0.3.

## Against the published results, and on held-out recordings (24 December 2026)

ATE RMSE (m), IMU against ground truth, `config/lidar_imu.conf`. Published: GLIM paper (arXiv 2407.10344), Table V; its authors ran FAST-LIO2.
quad-medium and quad-hard were downloaded after the binary, the configuration and the test plan were frozen; nothing was changed afterwards.

| | quad-medium (held out) | quad-hard (held out) | quad-easy | math-hard | stairs |
|---|---|---|---|---|---|
| **slam3d, odometry** | 0.062 | 0.050 | 0.070 | 0.054 | 0.074 (10 jittered runs: median 0.083) |
| **slam3d + back end** | 0.061 | 0.050 | 0.070 | 0.056 | 0.077 |
| FAST-LIO2, published | 0.059 | 0.050 | 0.068 | 0.058 | 1.320 |
| GLIM odometry, published | 0.061 | 0.044 | 0.070 | 0.064 | 0.106 |
| GLIM, published | 0.059 | 0.043 | 0.070 | 0.048 | 0.046 |
| FAST-LIO2 stock, run here | 0.057 | 0.074 | 0.069 | 0.061 | diverged |
| GLIM odometry stock, run here | 0.059 (3 runs) | 0.064 / 0.066 / 0.074 | 0.070 | 0.048 - 0.064 | 1.7 - 2.5 |
| GLIM stock, run here | 0.058 (3 runs) | 0.047 / 0.048 / 0.048 | 0.069 | 0.048 | 1.8 - 2.3 |

- No sweep was lost on either held-out sequence. Four small input changes (`pre.rmax` +- 0.3 m, `pre.rmin` +- 0.01 m) move ours by 0.3 mm at most.
- The back end changes the held-out scores by about 1 mm or less.
- Not reproduced: the published odometry scores of FAST-LIO2 and GLIM on quad-hard, with their stock settings. The cause is open.
- The held-out sequences are in the same quad as quad-easy: new motion, not a new kind of place.

## Lost and missing sweeps (24 December 2026)

A sweep without a match has only a predicted pose: it stays out of the map and is no keyframe. `lost_skip` (30): after so many lost sweeps in a row one is inserted, so that the track can continue where the map is empty; 0 inserts every
sweep, as before. `lost_spread` (1): when the match returns, the correction is spread over the lost sweeps instead of becoming the next velocity. Sweeps missing in the input are predicted over the real time.
`fit_ratio` (3 in `lidar_imu.conf`, 0 = off in the code): a match whose median residual is over 3 times its running level is refused and the sweep is lost: noise and a covered sensor no longer pass as matches ([docs/cases/match_quality.md](../docs/cases/match_quality.md)).
`slam3d --info` has four more columns: lost, inserted, points, median residual. Experiments with injected faults, and what still fails: [docs/cases/lost_sweeps.md](../docs/cases/lost_sweeps.md).

## Live, and in the web UI (`slam3d_fastmq`)

`slam3d_fastmq` runs the same pipeline on the lio topics (`lio/include/lio_msgs.hpp`: a replay, a live bag or a driver) and publishes the
pose, the registered sweep and per-sweep diagnostics; the web UI's LIO tab starts it. It is built when a fastmq checkout is found.

```
slam3d_fastmq --config config/lidar_imu.conf --prefix lio --pub lio_ref --out DIR [--odometry-only] [--set key=value]
```

Started by hand before the replay, it attaches to topics left by an earlier replay and waits forever: remove them first
(`rm -f /dev/shm/lio.*`). The web UI does this itself.

Its poses equal those of `slam3d` on the recording (stairs, math-hard, quad-easy, Husky: to the 1e-6 m written). A sweep is processed when the next
one arrives, so it lags by one sweep. The back end runs in the same thread: a loop search delays the next sweep.

The IMU's rotation against the lidar comes from the recording's metadata, here and in `slam3d` on a `.lid`. Until 24 December 2026 it was ignored: no
difference on Newer College (parallel axes), wrong roll and pitch rates on the Husky (180 deg about z).

## A level path, some seconds late (December 2026)

`slam3d REC.bag --level /alphasense_driver_ros/imu --level-rig REC.json --out-opt POSES`: corrects the slow tilt of the map with a *good* accelerometer, 20 s late (`include/l3d/level.hpp`). math-hard 5.18 -> 4.69 cm, better on all five recordings it was made on, 0.1 cm worse on an unseen one: off by default ([case](../docs/cases/gap_math_hard.md)).

## Input without copies (December 2026)

`slam3d` reads sweep by sweep, without converting: a ROS 1 bag (`include/l3d/bag.hpp`; split recordings as `a.bag,b.bag`; LZ4 or
uncompressed chunks), a LID1 recording (`slam-dev/lio/tools/lid.py`), or a LID1 stream on stdin (`lid.py stream BAG | slam3d -`, for ROS 2
bags). `l3d_eval.py` takes any of them. Poses from the bags and from the `.lid` files are bit-identical on quad-easy, math-hard (two
bags) and stairs. A bag with several IMUs: the one in the lidar's namespace is taken; `--imu TOPIC` chooses.

ms per sweep, first 600 sweeps, file in the page cache, 12 threads (`--read-only` times the loader alone):

| | stairs | math-hard | quad-easy |
|---|---|---|---|
| Python bag decoder (`lid.py`) | 15.0 | 14.5 | 15.1 |
| C++ bag reader, 1 / 4 / 8 threads | 12.6 / 3.9 / 2.9 | 12.3 / 4.0 / 3.0 | 11.6 / 3.8 / 3.0 |
| `.lid` | 0.85 | 0.70 | 0.66 |
| SLAM on `.lid`, whole run | 3.8 | 6.8 | 7.9 |
| SLAM on the bag, 8 threads, whole run | 4.4 | 8.1 | 9.3 |

From this machine's SATA SSD (NTFS) a bag that is not cached takes 22-35 ms per sweep: about 5 MB each, camera images and raw
packets included, since they share the chunks.
Set `OMP_WAIT_POLICY=passive` (`l3d_eval.py` does): OpenMP's spinning threads otherwise take the cores from the reader.
