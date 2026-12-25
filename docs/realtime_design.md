# Real time on a small computer: design (25 December 2026)

**Goal.** Lidar, camera and IMU in one SLAM, live on an ARM board of the RK3588 class (4 fast cores A76, 4 small ones A55, a few GB), as a commercial module does it: a smooth pose for the controller, always in time;
a map that gets better in the background. **State: design, with budgets measured on our PC. Nothing here has run on an ARM board yet.**

## 1. Two references

**Manifold Odin1** (a sealed module: solid-state lidar 240 × 180, global-shutter camera, IMU; 280 g, 11 W). Read from its public specification, manuals, driver and issue list; its SLAM is closed, there is no paper and no public recording.

| what they publish | what we take from it |
|---|---|
| The device identifies itself on USB as Rockchip (vendor 2207). The algorithm package for the Odin1 Lite runs on RK3588 and Thor, among others | the class of computer is right. *Which chip is inside the Odin1 is not stated* |
| Three modes: odometry, SLAM (with loop closure), relocalisation in a saved map | the same three; ours has no saved map yet |
| Two poses: a low-rate odometry and a high-rate one from the IMU | section 3, levels A and B |
| Loop closure and relocalisation do *not* run in the Lite but on the host, in a separate package with a factor graph and a learned part (OpenVINO, RKNN, CUDA); its CPU version is "no longer maintained" | the module does the hard real-time part only; the rest may be late |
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

Measured on stairs, on **one** logical core of an i7-8700K (2017), other work running beside it:

| | CPU per item | worst | rate it must keep | memory |
|---|---|---|---|---|
| `slam3d` (lidar + gyro) | **8 ms** per sweep, loading included ~9 | – | 10 Hz: 100 ms | 50 MB |
| `vslam` (stereo + IMU, loops) | **12 ms** per image | 41 ms (95 %), 0.3 s once | 30 Hz: 33 ms | 420 MB; 1.2 GB on long recordings |
| levelling (accelerometer, 20 s late; optional) | 0.01 ms per sweep | | any | – |
| whole-map bundle adjustment | 2 to 8 s | | background | copy of the map |

For scale: FAST-LIVO2 on the same recording and PC, four threads: 111 ms per update with other work beside it, about 70 on cloister with less.

*To an ARM board:* FAST-LIVO2's authors measured 30.0 ms on a desktop i7-10700K (close to our i7-8700K) and 78.4 on an ARM Kryo 585: 2.6 times slower. **Assumed: 3.** Then a sweep takes about 27 ms of 100, an image 36: too much for 30 images per second, comfortable at 10 to 15. Both fit on two fast cores *if the cameras run at 15 Hz or less*. An estimate until step R0.

## 3. Design: three levels, by deadline

```
 A  every IMU sample, < 1 ms       pose = last filter state + IMU          odom -> body, smooth, never jumps   ──► controller
 B  every sweep / image, < 50 ms   match lidar, then image patches         corrects A's state                  ──► map, viewer
 C  when there is time             levelling, loops, whole map, splats     map -> odom, may jump               ──► planner, viewer
```

1. **A never waits for B, B never waits for C.** Each level has its own thread and core; queues between them hold one item. A late B is a missed correction, not a late pose.
2. **Two frames, always.** `odom -> body` drifts and is smooth; `map -> odom` carries every correction of C. A controller uses the first, a planner the product. Today our loops move the pose itself (up to 1.7 m at once, chapter 31): right for a score, wrong for a robot.
3. **C is repeatable.** Its results are merged at a moment of the *data*, as the visual SLAM already does. Live, a result that is not ready then is merged at the next such moment and logged; replayed, it is waited for.
4. **B is one filter:** lidar first, then patches on lidar points (L3), as in FAST-LIVO2. The camera is used when the lidar is weak in some direction (our degeneracy measure exists), and in every n-th image to stay warm.
5. **Order of giving way when B is late** (over 70 ms, average of 10): viewer output; images while the lidar is well; coarser voxels; every second sweep. Never: IMU, map consistency. Each step is logged and shown.
6. **Bounded memory.** Working map: a box around the robot (100 m), the rest on disk by submap. Keyframes keep patches and descriptors, not whole image pyramids; those only for the last 30. Target: under 1.5 GB after an hour.
7. **Better planes before the camera.** On stairs and quad-hard FAST-LIVO2 beats `slam3d` (4.8 against 7.1 cm, 4.6 against 5.4), and *without its camera it is as good or better*: the gain is not the images'. Most likely it is VoxelMap's planes, which carry their own uncertainty; R3b tests that. So level B gets that first.
8. **A saved map** that can be loaded: keyframes, descriptors, points, graph. Then "relocalisation" is the loop search against it.

Cores on an RK3588: A76 #1 level B lidar, #2 level B camera, #3 level C, #4 free for the robot's own programs; A55: drivers, A, logging, viewer.

**The accelerator** (NPU, GPU): not needed for A and B. Later perhaps for learned place recognition, as Manifold does.

## 4. Steps

| | step | pass | needs |
|---|---|---|---|
| R0 | both programs on the board: time per part, memory, heat after 30 minutes | `slam3d` 95 % under 50 ms, `vslam` at 10 Hz 95 % under 80 | **an RK3588 board** |
| R1 | `map -> odom` apart from `odom -> body`; level A from the IMU | no step in `odom` over 2 cm at any loop; A at 200 Hz, under 1 ms | |
| R2 | the ladder of rule 5, tested by taking cores away (`taskset`) and with `faults.py` | never more than one item waiting; accuracy within 20 % on 2 cores | |
| R3 | bounded memory | under 1.5 GB on one hour of repeated recordings, same accuracy | |
| R3b | planes with uncertainty in `slam3d` (own code, from the paper) | stairs and quad-hard at FAST-LIVO2's level, nothing worse, **confirmed on a recording not used before** | |
| R4 | lidar and image patches in one filter (= L3) | no worse than `slam3d` anywhere, better where the lidar is weak; 95 % under 70 ms on the board | R0, L2 |
| R5 | save, load, find itself | 20 random starts in a mapped place: right within 5 s, none wrong | |

## 5. Can the Odin be our baseline?
Not from what is published: no recording, no code, only a claimed accuracy. With a module in hand, yes, and fairly: it streams its **raw** lidar, images and 400 Hz IMU *and* its own odometry. Record both on one walk that returns to its start (better: with a reference), then run our programs and FAST-LIVO2 on the
same raw data. Until then the baseline is FAST-LIVO2: same sensors, same class of computer, open, with published times on the RK3588.

*Sources:* [Odin1](https://www.3dmanifold.com/products/odin1), [Odin1 Lite](https://www.3dmanifold.com/products/odin1-lite), [downloads](https://www.3dmanifold.com/download?product=odin1), [wiki](https://manifoldtechltd.github.io/wiki/en/odin_series/odin1/), [driver](https://github.com/manifoldsdk/odin_ros_driver), read on 25 December 2026.
