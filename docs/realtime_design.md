# Real time on a small computer: design (25 December 2026)

**Goal.** Lidar, camera and IMU in one SLAM, live on an ARM board of the RK3588 class (4 fast cores A76, 4 small ones A55, a few GB), as a commercial module does it: a smooth pose for the controller, always in time;
a map that gets better in the background. **State: design, with budgets measured on our PC. Nothing here has run on an ARM board yet.**

## 1. Two references

**Manifold Odin1** (a sealed module: solid-state lidar 240 × 180, global-shutter camera, IMU; 280 g, 11 W). Read from its public specification, manuals, driver and issue list; its SLAM is closed, there is no paper and no public recording.

| what they publish | what we take from it |
|---|---|
| The device identifies itself on USB as Rockchip (vendor 2207). The algorithm package for the Odin1 Lite runs on RK3588 and Thor, among others | the class of computer is right |
| The driver's status record has the load of **8** CPU cores and temperatures named package, center, GPU and **NPU**; two lines beside them, commented out, say "4*A76" and "4*A53" | very likely an RK3588 inside (four A76, four small cores, an NPU, and the same names for its sensors in the [Linux kernel](https://lkml.iu.edu/hypermail/linux/kernel/2401.3/09776.html)). *They do not say so* |
| The host package's installer offers `…-arm64-3588npu` (RKNN) for an RK3588, ONNX Runtime with CUDA for a Jetson, OpenVINO for an Intel GPU | **the NPU runs the neural network of loop closure and relocalisation**, on the host. No sign of it in the odometry |
| Three modes: odometry, SLAM (with loop closure), relocalisation in a saved map | the same three; ours has no saved map yet |
| Two poses: a low-rate odometry and a high-rate one from the IMU | section 3, levels A and B |
| Loop closure and relocalisation do *not* run in the Lite but on the host, in a separate package with a factor graph and a learned part (OpenVINO, RKNN, CUDA); its CPU version is "no longer maintained" | the module does the hard real-time part only; the rest may be late |
| The older Odin1 does it all inside: its driver asks the *device* to make the map, then copies the file; for relocalisation it sends the map to the device ([lidar_api.h](https://github.com/manifoldsdk/odin_ros_driver)) | full SLAM fits on such a board; the Lite moved the late part out |
| "Optimizer busy" and "optimised path" are topics of their own | corrections are published, not mixed into the odometry |
| Built-in accuracy: Odin1 ±5 cm + 1 %; the Lite ±2 cm + 0.2 % on the product page, ±5 cm + 1 % in its wiki; "under laboratory conditions" | a claim, not a benchmark. 1 % of our 250 m quads would be 2.5 m |

**Who wrote it.** The CTO, Wei Xu, took his doctorate in HKU's MaRS lab ([interview](https://www.zhenfund.com/en/story/2109934364325449728)); its head, Fu Zhang, [advises the company](https://kr-asia.com/memory-for-machines-manifold-techs-odin-1-brings-spatial-recall-to-robotics). His papers are the best public guess at what is in the module (a guess: they do not say):

| paper | his place | what it adds | here |
|---|---|---|---|
| [FAST-LIO](https://arxiv.org/abs/2010.08196), 2020 | first | iterated filter; a gain whose cost grows with the state, not with the points | – |
| [Statistical motion models](https://arxiv.org/abs/2010.05957), 2020 | first | IMU as a *measurement* of a smooth motion: smooth rates and accelerations with little delay, for controllers | level A |
| [ikd-Tree](https://arxiv.org/abs/2102.10808), 2021 | second | a map that grows without rebuilding | ours: hashed voxels |
| [FAST-LIO2](https://arxiv.org/abs/2107.06829), 2021 | first | raw points, no features | baseline |
| [R2LIVE](https://arxiv.org/abs/2102.12400), 2021; [FAST-LIVO](https://arxiv.org/abs/2203.00893), 2022 | third | the camera joins the filter | – |
| [VoxelMap](https://arxiv.org/abs/2109.07082), 2021 | second | planes with an *uncertainty* each | **next, section 3, point 7** |
| [FAST-LIVO2](https://arxiv.org/abs/2408.14035), 2024 | second | VoxelMap + image patches on lidar points, one map | baseline, runs here |

The CEO, Youming Qin, has one paper on arXiv, about a [flying and rolling robot](https://arxiv.org/abs/2003.09242). None of these papers has loop closure or relocalisation: that part of the product is not published. The interview adds: Odin1 has a small NPU for image semantics.

**FAST-LIVO2** (open, GPL; [arXiv 2501.13876](https://arxiv.org/abs/2501.13876) measures it on an RK3588, CPU only, Hilti data, 10 Hz):

| ms per frame | lidar | camera | sum | on a laptop i9-13900HX |
|---|---|---|---|---|
| FAST-LIVO2 | 56.5 | 19.4 | **75.9** | 35.7 |
| their slimmed version | 53.8 | 4.0 | **57.8** | 26.0 |

So this *is* possible in 100 ms without any accelerator. The slimmed version uses the camera only when the lidar is weak, and moves old map parts out of the working set (1.7 instead of 2.5 GB), for 3 cm more error.

## 2. Our budget today

Measured on stairs (small rooms, few points; outdoors see below), on **one** logical core of an i7-8700K (2017), other work running beside it:

| | CPU per item | worst | rate it must keep | memory |
|---|---|---|---|---|
| `slam3d` (lidar + gyro) | **8 ms** per sweep, loading included ~9 | – | 10 Hz: 100 ms | 50 MB |
| `vslam` (stereo + IMU, loops) | **12 ms** per image | 41 ms (95 %), 0.3 s once | 30 Hz: 33 ms | 420 MB; 1.2 GB on long recordings |
| levelling (accelerometer, 20 s late; optional) | 0.01 ms per sweep | | any | – |
| whole-map bundle adjustment | 2 to 8 s | | background | copy of the map |

For scale: FAST-LIVO2 on the same recording and PC, four threads: 111 ms per update with other work beside it, about 70 on cloister with less.

*To an ARM board:* FAST-LIVO2's authors measured 30.0 ms on a desktop i7-10700K (close to our i7-8700K) and 78.4 on an ARM Kryo 585: 2.6 times slower. **Assumed: 3.** Then a sweep on stairs takes about 27 ms of 100, an image 36: too much for 30 images per second, comfortable at 10 to 15. Both fit on two fast cores *if the cameras run at 15 Hz or less*. An estimate until step R0.

**Outdoors a sweep costs three to four times as much** (more points survive the voxel filter):

| `slam3d`, ms per sweep on the PC | points | 1 thread, mean (95 %) | 4 threads | times 3 for ARM: 1 thread / 4 |
|---|---|---|---|---|
| stairs | 1,900 | 5.9 (10) | 5.4 (8) | 18 / 16 |
| quad-hard | 12,600 | 19.8 (41) | – | 60 / – |
| math-hard | 15,300 | 25.7 (42) | 15.5 (25) | **77 (126)** / 46 (75) |
| math-hard, `pre.voxel=0.5` | 7,400 | 18.9 (30) | – | 57 (91) / – |

One core was not enough there with these settings (0.3 m). First remedy: `pre.voxel=0.5` instead of 0.3. Tested by rules written before the runs; one thread, ATE in cm, medians of 3 (stairs: 7) runs with slightly different `pre.rmin`; *: not seen before with this value:

| | cloister* | quad-medium* | quad-hard | quad-easy | math-hard | stairs |
|---|---|---|---|---|---|---|
| 0.3 (before) | 5.53, 13 ms | 6.11, 22 ms | 5.36, 18 ms | 6.94, 24 ms | 5.18, 24 ms | 7.15 (6.1 to 9.1), 6.3 ms |
| 0.5 | **5.08**, 9 ms | 5.95, 15 ms | 5.16, 12 ms | 6.90, 16 ms | 4.96, 15 ms | **9.10** (6.4 to 11.1), 7.5 ms: failed |
| 0.5, map scale from 0.3 | 5.22, 9 ms | 5.95, 16 ms (1 run) | 5.16, 13 ms (1 run) | 6.90, 17 ms (1 run) | 4.89, 16 ms (1 run) | **6.23** (5.7 to 7.2), 6.6 ms |

Why 0.5 failed on stairs: where few points remain, the filter is refined and the map's spacing with it, *relative to the start value*. A larger start value made the map of narrow places finer by accident (3 cm instead of 4). With the scale taken as min(1, voxel / 0.3) all rules are met.
The cause was found on stairs, so stairs is no proof; there is no second stairwell to test on. **In the program since 26 December 2026** (`pre.voxel=0.5`, `pre.scale_ref=0.3` in `lidar_imu.conf`); tables and the check with faults in `lidar3d_slam/README.md`.

## 3. Design: three levels, by deadline

```
 A  every IMU sample, < 1 ms       pose = last filter state + IMU          odom -> body, smooth, never jumps   ──► controller
 B  every sweep / image, < 50 ms   match lidar, then image patches         corrects A's state                  ──► map, viewer
 C  when there is time             levelling, loops, whole map, splats     map -> odom, may jump               ──► planner, viewer
```

1. **A never waits for B, B never waits for C.** Each level has its own thread and core; queues between them hold one item. A late B is a missed correction, not a late pose.
2. **Two frames, always.** `odom -> body` drifts and is smooth; `map -> odom` carries every correction of C. A controller uses the first, a planner the product. *Built for `vslam`* ([case](cases/smooth_pose.md)): where the live pose jumps by up to 1.6 m at a loop, the odometry moves by 15 mm at most, and fades it.
3. **C is repeatable.** Its results are merged at a moment of the *data*, as the visual SLAM already does. Live, a result that is not ready then is merged at the next such moment and logged; replayed, it is waited for.
4. **B is one filter:** lidar first, then patches on lidar points (L3), as in FAST-LIVO2. The camera is used when the lidar is weak in some direction (our degeneracy measure exists), and in every n-th image to stay warm.
5. **Order of giving way when B is late**, as measured ([case](cases/falling_behind.md)): waiting images or sweeps (only the newest is kept); then older keyframes in the window adjustment (15 instead of 40), then its window (5 instead of 8). Never: IMU samples, and never the number of points followed (half of them: three times the error). What was given up is counted.
6. **Bounded memory.** Working map: a box around the robot (100 m), the rest on disk by submap. Keyframes keep patches and descriptors, not whole image pyramids; those only for the last 30. Target: under 1.5 GB after an hour.
7. **Better planes before the camera.** On stairs and quad-hard FAST-LIVO2 beats `slam3d` (4.8 against 7.1 cm, 4.6 against 5.4), and *without its camera it is as good or better*: the gain is not the images'. Most likely it is VoxelMap's planes, which carry their own uncertainty; R3b tests that. So level B gets that first. *Checked with Voxel-SLAM, which has such planes too:* the same gain on quad-hard (4.55), none on stairs (6.79) or cloister (5.97, ours 5.53). A gain on one recording of six: R3b stays a test, not a decision.
8. **A saved map** that can be loaded: keyframes, descriptors, points, graph. Then "relocalisation" is the loop search against it.

Cores on an RK3588: A76 #1 level B lidar, #2 level B camera, #3 level C, #4 free for the robot's own programs; A55: drivers, A, logging, viewer.

**The accelerator** (NPU, GPU): not needed for A and B; for C a learned place recognition, as Manifold does. Measured in section 6.

## 4. Steps

| | step | pass | needs |
|---|---|---|---|
| R0 | both programs on the board: time per part, memory, heat after 30 minutes | `slam3d` 95 % under 80 ms outdoors, `vslam` at 10 Hz 95 % under 80 | **an RK3588 board** |
| R1 | `map -> odom` apart from `odom -> body`; level A from the IMU. **Done for `vslam`** ([case](cases/smooth_pose.md)); `slam3d` gives out `map -> odom`, its level A waits for R4 | no step in `odom` over 2 cm at any loop: **15 mm**; A at 200 Hz, under 1 ms: **0.03 ms** | |
| R2 | the ladder of rule 5, tested on a slow board made of cgroups (`scripts/arm`). **Done** ([case](cases/falling_behind.md)) | never more than one item waiting; accuracy within 20 % on 2 cores three times slower: **at most +18 %**, 95 % of the poses under 160 ms old | |
| R3 | bounded memory. **Memory done** ([case](cases/bounded_memory.md)): 0.5 GB for an hour, before 9 GB after 26 minutes; on the slow board too. **Open:** there the map shrinks by up to 0.8 % | under 1.5 GB on one hour of repeated recordings, same accuracy | |
| R3b | planes with uncertainty in `slam3d` (own code, from the paper) | stairs and quad-hard at FAST-LIVO2's level, nothing worse, **confirmed on a recording not used before** | |
| R4 | lidar and image patches in one filter (= L3) | no worse than `slam3d` anywhere, better where the lidar is weak; 95 % under 70 ms on the board | R0, L2 |
| R5 | save, load, find itself | 20 random starts in a mapped place: right within 5 s, none wrong | |

## 5. Can the Odin be our baseline?
Not from what is published: no recording, no code, only a claimed accuracy. With a module in hand, yes, and fairly: it streams its **raw** lidar, images and 400 Hz IMU *and* its own odometry. Record both on one walk that returns to its start (better: with a reference), then run our programs and FAST-LIVO2 on the
same raw data. Until then the baseline is FAST-LIVO2: same sensors, same class of computer, open, with published times on the RK3588.

## 6. CUDA, NPU: what would they give us?
**An RK3588 has no CUDA.** Its GPU is a Mali-G610 (OpenCL, Vulkan). CUDA means a Jetson or a PC. Its NPU runs neural networks only: no hash table, no 6x6 system, no patch alignment as we do it.

Proof of concept (`~/dev/gpu_eval`, not in this repository): `slam3d` with neighbour search, plane fits and sums in CUDA, on the PC's RTX 3070. Front end only, single runs, other work beside it.

| math-hard, ms per sweep | CPU, 1 thread | CPU, 4 threads | CUDA | of it: copying the map |
|---|---|---|---|---|
| matching, 15,300 points (today) | 20.0 | 9.1 | 7.6 | 6.9 |
| matching, 55,100 points | 52.9 | 24.3 | **2.5** | 1.0 |
| whole sweep, today | 25.7 | 15.5 | 13.8 | |
| whole sweep, 55,100 points | 65.2 | 38.3 | 14.2 | |

- The matching itself is under 1 ms. The copy is the proof's own laziness (the whole map each time it changes); only the changed cells, or a Jetson's shared memory, should make it small. Then unpacking and filtering the sweep (4 to 10 ms, on the CPU) is what remains.
- **More points do not make it more accurate:** math-hard 5.2 → 5.9 cm, quad-easy 6.9 → 7.2, quad-hard 5.4 → 5.2 from 0.3 to 0.08 m. So CUDA frees CPU cores; it does not buy accuracy.
- Same result as the CPU within 0.1 cm on math-hard and the quads. On stairs it is 9.2 against 7.2 cm: float instead of double is enough to change that recording by 2 cm. *Differences of 2 cm on stairs from single runs mean little, also in our comparison with FAST-LIVO2.*
- `vslam`, 13.8 ms per image on math-hard: patches 5.0 (parallel, fit for a GPU), search for old places 3.5, new keyframe 3.0, the rest small. Its *peaks* (95 %: 53 ms) come with keyframes and places, mostly work a GPU does not help with.

**Decision.** Keep the CPU as the reference, tune it first (voxel, threads). CUDA as an optional matcher only when a Jetson is the target. The NPU only for a learned place descriptor, in level C.

## 7. Inside the host package of the Odin1 Lite
`manifold-lc-sdk-arm64-3588npu` 4.0.0 (18 December 2026, 46 MB, [public download](https://version.manifoldtech.cn/download/manifold-lc-sdk-arm64-3588npu)). Read: headers, settings, symbols, readable text. Not installed, not run, not decompiled; it has no licence file, so nothing of it is used here. What a message *names* is known; how it is done, and how well, is not.

**In:** image, cloud and the *finished* odometry pose. No IMU samples. So the odometry is not in it. **Out:** loops, `T_localmap_odom`, the optimised path and cloud, the pose in the saved map with a confidence (0.3 to 1) and covariance.

| step | what the text names | where |
|---|---|---|
| place, by image | MixVPR, int8, 3 x 320 x 320 → 4096 numbers | **NPU** |
| corners, by image | SuperPoint, int8, 1 x 648 x 800; BRIEF beside it | **NPU** |
| place, by lidar | Scan Context *and* BTC, each with its own threads | CPU |
| is it true? | matched corners, then ICP on the clouds around; refused when the shift is more than the drift possible since then ("drift/span budget") | CPU |
| correction | "DRIFT_EKF": a filter over the drift, fed by loops and by lidar on a voxel map; notices degenerate directions | CPU |
| whole map | online pose graph with an own sparse solver; names of HBA and Voxel-SLAM | CPU |
| find itself in a saved map | several agreeing candidates before it is believed, then one fixed anchor | CPU |

`rknnrt` 2.3.2; the networks are built for `rk3588`. The text gives 0.5 to 2 Hz as the range of the loop frequency: the NPU is for once or twice a second, not for every image.

Names shared with public work: [Voxel-SLAM](https://github.com/hku-mars/Voxel-SLAM) and [HBA](https://github.com/hku-mars/HBA) (GPL-2.0, the founders' former lab), [BTC](https://github.com/hku-mars/btc_descriptor), [Scan Context](https://github.com/gisbi-kim/scancontext) (non-commercial), [MixVPR](https://github.com/amaralibey/MixVPR); `findConnection`, DBoW2 and camodocal appear together in [VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono) (GPL-3.0). What rights they hold is not visible.

**For us:** (1) three independent ways to propose a place, one strict geometric test: our loops have one way per sensor. (2) A drift budget per loop: `slam3d` has a chain test like it; check `vslam`. (3) For R5: believe a relocalisation only after several agreeing ones, and publish a confidence. (4) A learned descriptor is the first thing to try on an NPU, but the public weights of SuperPoint are for non-commercial research, MixVPR's repository states no licence; [XFeat](https://github.com/verlab/accelerated_features) is Apache-2.0.

*Sources:* [Odin1](https://www.3dmanifold.com/products/odin1), [Odin1 Lite](https://www.3dmanifold.com/products/odin1-lite), [downloads](https://www.3dmanifold.com/download?product=odin1), [wiki](https://manifoldtechltd.github.io/wiki/en/odin_series/odin1/), [driver](https://github.com/manifoldsdk/odin_ros_driver), read on 25 December 2026.
