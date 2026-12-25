# Evaluation of 2-D and 3-D SLAM, and the plan for visual SLAM (24 December 2026)

Follows [research_workflow.md](research_workflow.md). **State: audit, baseline and proof of concept done; V0 to V4 done, the gate passed; L1 done (gain not confirmed on unseen data), L2 runs; next the real-time design ([realtime_design.md](realtime_design.md)) and L3.**

## 1. Are the 2-D and 3-D systems ready to be built on?

| | 2-D (`cpp_frontend`) | 3-D (`lidar3d_slam`) |
|---|---|---|
| accuracy, rerun or checked today | intel 1.5, aces 3.4, mit-killian 2.6, mit-csail 3.0, fr079 4.3 cm: the published numbers | 7.0, 6.2, 5.0, 5.4, 7.4 cm on five recordings: level with FAST-LIO2, close to GLIM |
| tests | 22 pass, 2 skipped (they need `shapely`, `pyyaml` and ir-sim, which `requirements.txt` does not install) | 40 in `lio/tests`, `test_l3d` |
| robustness | tuned on the logs it is scored on | lost, missing and bad sweeps handled; blind for 3 s or more is not |
| open | loop search in the tracking thread; 1 to 6 times real time | **no gravity, no velocity, no accelerometer**; one lidar type; loops in the tracking thread |

**Verdict.** Both are good enough to stop working on them. One gap matters for the road ahead: a FAST-LIVO2-like system is an IMU filter that lidar *and* image correct. `slam3d` has no such filter. Visual-inertial SLAM needs the same state. *Build it once.*

## 2. What is ready for visual SLAM

| | |
|---|---|
| data | five recordings with synchronised stereo (30 Hz) and IMU (200 Hz) on disk, 0.24–0.6 GB each as `.cam` |
| calibration | checked and corrected ([chapter 31](cookbook/31-visual-slam-in-practice.md)); lidar and camera agree to 0.1 px |
| baseline | ORB-SLAM3, three runs each: [orbslam3-dev](https://github.com/waxz/orbslam3-dev); live in the web UI's Visual tab |
| proof of concept | 170 lines: 5 cm error in 10 m, tracking never lost on two quads |

## 3. Design

- **Own code, MIT.** ORB-SLAM3, FAST-LIVO2, VINS-Mono and OpenVINS are GPL: read, run, compare, do not copy.
- **Front end:** corners tracked by Lucas–Kanade with gyro prediction, matched to the points of a *local map*. No fixed parallax limit: points are weighted by their depth uncertainty.
- **State:** pose, velocity, both biases, gravity. A module of its own, with preintegration, used by visual SLAM first and by `slam3d` and the lidar-visual filter later.
- **Back end:** keyframes, local bundle adjustment with IMU terms, loops through our pose graph.
- **Same frame as the rest:** topics over fastmq, runs in the web UI, one thread gives the same result twice.

## 4. Milestones

Every number: median of three runs (or of small input changes), calibration as above, all frames counted.

| | build | pass | if missed |
|---|---|---|---|
| V0 | `.cam` input, camera models in C++, calibration check as a tool, web UI view with the image and its tracks. *Done: the recordings' format, the live stream ([vslam/](../vslam/README.md)) and the web UI's Visual tab, with our stereo odometry and ORB-SLAM3; camera model and reader in C++; calibration: check, refine, board ([chapter 32](cookbook/32-camera-calibration.md)): planted errors are found and repaired, a board from nothing is as good as Kalibr's* | the same poses twice; checks find planted calibration errors | |
| V1 | stereo odometry in C++ with a local map | quads: better than the proof of concept by 3 times (under 0.8 m), under 20 ms per frame. *Done: 0.61, 0.48, 0.46 m (medians of 3, worst 0.71), 6 ms on average, 95 % within about 20 ms, 37 at most. math-hard 1.02 m with 14 images lost; stairs 0.94 m, no better than the proof of concept: bare walls need V2. Found on the way: keyframes held fixed let the scale creep by 7 % ([chapter 31](cookbook/31-visual-slam-in-practice.md), step 5)* | look at association before anything else |
| V2 | IMU state in the local bundle adjustment; points without a stereo partner (a wall nearer than 20 cm) | quads ≤ 0.35 m; **math-hard and stairs: at least 95 % covered, no crash, under 1 m and 0.3 m**. *Done: math-hard 0.66 m, stairs 0.09 m, 100 % covered, no crash. **Quads 0.42, 0.46, 0.38 m: target missed.** State alone: NEES 0.99. What is left is slow heading drift and one stretch with nothing near but grass; no setting changes it beyond chance, so it went to V3, which met it: 0.32, 0.17, 0.16 m live ([chapter 31](cookbook/31-visual-slam-in-practice.md), step 6). Points without a stereo partner were not needed* | test the state alone on simulated data, NEES |
| V3 | loops, relocalisation. *Done: final 0.09, 0.11, 0.12 m; math-hard 0.48, stairs 0.08. Live 0.32, 0.17, 0.16 m (ATE), math-hard 0.58; single moments up to 1.7 m before the first loop. 630 loops, none false ([chapter 31](cookbook/31-visual-slam-in-practice.md), step 7)* | **not worse than ORB-SLAM3's better variant on any quad (0.17, 0.32, 0.29 m)**, live error after start-up under 0.5 m | report the gap with `gap.py` |
| V4 | faults: dropped, dark, blurred images, one camera dead. *Done: eleven kinds, four recordings, no crash; back after each. Final path as if healthy up to 3 s, and after 10 s on the quads. Found and cured: a repeated image, a silent IMU, a dead camera, long blind gaps ([chapter 31](cookbook/31-visual-slam-in-practice.md), step 8)* | no crash; finds its place again | |
| **gate** | held-out: a recording never used (cloister). *Passed on 25 December: final 0.07 m, live 0.32 m, 100 % covered; ORB-SLAM3 stereo-inertial 0.13 and 1.74 ([chapter 31](cookbook/31-visual-slam-in-practice.md), step 9). Cloister is no longer held out* | V2 and V3 hold | stop, find out why |
| L1 | the IMU state in `slam3d` (plan P1–P5 of [gap_math_hard.md](cases/gap_math_hard.md)). *Done as a late tilt correction: math-hard 4.69 cm, quads and stairs better; on unseen cloister 0.1 cm worse, so off by default (its section 6)* | math-hard ≤ 4.8 cm, quads not worse | |
| L2 | FAST-LIVO2 as a baseline, own repository ([fastlivo2-dev](https://github.com/waxz/fastlivo2-dev); beside it Voxel-SLAM, [voxelslam-dev](https://github.com/waxz/voxelslam-dev), numbers in [the gap case](cases/gap_math_hard.md)). *Runs without ROS (sources unchanged): 7.06, 6.02, 4.65, 5.62, 4.80 cm, cloister 5.72; without its camera 7.05, 6.02, 4.63, 6.16, 4.78, cloister 6.03: on our data its strength is the lidar map; the camera adds 0.5 cm at most. Not yet: its published level on its own data (Hilti, NTU VIRAL)* | its published level on its own data | |
| L3 | image patches on lidar points, one filter; built for the budget of [realtime_design.md](realtime_design.md) | better than `slam3d` where the lidar is weak, not worse elsewhere | off by default |

**Where L3 can be judged.** On these five recordings the lidar alone reaches 5–7 cm, near the ground truth's own limit: images cannot show their worth there. It needs places where the lidar fails (tunnel, one wall, narrow view): cut the lidar's field of view, or another dataset.

## 5. Risks
- Stairs: few corners, dark. The IMU has to carry; may stay the hardest case.
- One rig, 11 cm baseline. Settings may not travel.
- The ground truth's stamps and orientation (known, handled).
- Disk: 23 GB free on `/mnt/disk-1`.
