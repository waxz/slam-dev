# Keeping book and project in step

**The rule:** theory guides the experiment, the experiment corrects the theory. Neither changes alone.

| when | do |
|---|---|
| starting work on a part | read its chapter first; the plan names the chapter |
| an experiment confirms or contradicts a chapter | change the text and its Mirror table in the same commit |
| a failure is explained | add it to [chapter 25](25-case-studies.md): symptom, wrong turns, test, truth, lesson |
| a number changes | re-run the demo, change the number; never round a memory |
| an idea is only theory | say so in the Mirror table ("none yet") |

Check: `python docs/cookbook/code/check_mirror.py` finds dead links, missing Mirror tables and project files that a chapter names but that no longer exist. `python docs/cookbook/code/run_all.py` runs the demos. After a change of the text, `python docs/cookbook/code/build_html.py` (needs `markdown-it-py`) makes the [web pages](https://waxz.github.io/slam-dev/cookbook/) again; commit them with it.

## Map

| chapter | project code | benchmark or experiment | state |
|---|---|---|---|
| 2 frames | `lidar3d_slam/cpp/include/l3d/se3.hpp` | `lio/tests/test_slam3d_live.py` | in use |
| 3, 6 filters | – | demos only | theory ahead of code |
| 4 least squares | `lidar3d_slam/cpp/include/l3d/frontend.hpp` | `lidar3d_slam/README.md` | in use |
| 5 Lie groups | `lidar3d_slam/cpp/include/l3d/se3.hpp` | `lidar3d_slam/cpp/tests/test_l3d.cc` | in use |
| 7, 11 matching | `lidar3d_slam/cpp/include/l3d/frontend.hpp` | `lio/tools/l3d_eval.py`, `lio/tools/l3d_grid.py` | in use |
| 8 sensors | `lio/tools/diagnose.py`, `scripts/freiburg_reader.py` | `docs/diagnosis.md` | in use |
| 9, 14 graphs, loops | `lidar3d_slam/cpp/include/l3d/backend.hpp` | `docs/cases/backend3d.md`, `lio/tools/l3d_backend_audit.py` | in use; no gain on short loops |
| 10 2-D SLAM | `cpp_frontend` | `docs/benchmark.md` | in use |
| 12 IMU | `lidar3d_slam/cpp/include/l3d/frontend.hpp` | `lidar3d_slam/README.md` | gyro only |
| 13 lidar-inertial | `lidar3d_slam/cpp/src/slam3d.cc`, `lidar3d_slam/cpp/src/slam3d_fastmq.cc` | `docs/glim_lessons.md` | in use |
| 15–20 cameras | – | demos; real stereo data in chapter 31 | next stage of the project |
| 21 splats | – (trials outside the repository) | InstantGS with the poses of `vslam/cpp`: chapter 21, "Under a second" | 0.83 s on 8 GB; not in the web UI yet |
| 33 real time | `lidar3d_slam/cpp/src/slam3d_fastmq.cc`, `vslam/cpp/include/vs/odometry.hpp` | `docs/realtime_design.md`, `docs/cookbook/code/ch33_realtime.py` | measured on a PC; the three levels run in the visual SLAM (`docs/cases/smooth_pose.md`), and give way on a computer made slow (`docs/cases/falling_behind.md`, `scripts/arm`); no ARM board yet |
| 16, 31 visual SLAM in practice | `vslam/cpp/` (`patch.hpp`, `map.hpp`, `imu.hpp`, `place.hpp`, `graph.hpp`, `odometry.hpp`), `vslam/tools/score.py`, `vslam/vso.py` (baseline: `orbslam3-dev`) | `docs/cookbook/code/ch31_stereo_vo.py`, `docs/cookbook/code/ch31_stereo_calib.py` | stereo + IMU with loops and global adjustment runs, better than ORB-SLAM3 on the five recordings; faults survived; passed on a recording never seen |
| 32 calibration | `vslam/tools/calib.py`, `vslam/cpp/include/vs/camera.hpp` | `vslam/tests/test_calib.py` | in use |
| 22 robust | `lidar3d_slam/cpp/include/l3d/backend.hpp` | – | gates only |
| 23 degeneracy | `lio/tools/diagnose.py` | `docs/glim_lessons.md` | in use |
| 27 gap diagnosis | `lio/tools/gap.py`, `lio/tests/test_gap.py` | `docs/cases/gap_math_hard.md` | in use |
| 28 anatomy | `lidar3d_slam/cpp/include/l3d/pipeline.hpp`, `lidar3d_slam/cpp/include/l3d/io.hpp` | `lio/tools/faults.py`, `docs/cases/lost_sweeps.md` | two of six gaps fixed, and bad matches refused |
| 29 benchmarks | `lio/tools/eval_ref.py`, `lio/tools/ate.py` | `lidar3d_slam/README.md` | in use |
| 30 troubleshooting | `lio/tools/checkup.py`, `lio/tools/diagnose.py`, `lidar3d_slam/cpp/include/l3d/pipeline.hpp` | `docs/cases/match_quality.md`, `lio/tests/test_checkup.py` | in use; start-up only from reading |
| 24 evaluation | `lio/tools/ate.py`, `lio/tools/eval_ref.py` | `docs/research_workflow.md` | in use |

## Open questions the book asks the project
1. Chapter 13: the book's 170 lines reach slam3d's accuracy on two of three recordings. Which options of slam3d still earn their place? And does a per-plane uncertainty beat its flatness threshold on both stairs and math-hard? *A hint, not an answer: two systems that have it win on quad-hard and lose on cloister.*
2. Chapters 12, 13, 27: gravity against tilt drift. *Answered: on line it does not help; 20 s late it helps all five known recordings (math-hard 4.7 cm) and not the unseen one.* Off by default; `docs/cases/gap_math_hard.md`, section 6.
3. Chapter 9: a loop weight from the matched points, tested where geometry is poor.
4. Chapter 22: injected false loops: how many survive our gates?
5. Chapters 15–19, 31: a visual-inertial SLAM on the Newer College cameras, against ORB-SLAM3. *Answered: better than ORB-SLAM3 on the quads and math-hard, level on the stairs (chapter 31). A recording never used: passed (step 9). Open: another rig.*

6. Chapter 28: lost and missing sweeps are fixed, bad matches refused (chapter 30). Next: a dead IMU, a restarted clock, and finding the place again after 3 s or more.

7. Chapter 33: the program on an ARM board: does the factor 3 hold? (Why the visual SLAM's gravity shakes: *answered*, it trades places with the accelerometer bias; `docs/cases/shaking_gravity.md`.)
8. Chapter 21: a splat map that refreshes beside the running SLAM.

## What experiments have already changed in the book
- Fewer points do not make tracking faster, but slower and wrong; the order of giving way is measured, not guessed (33).
- Two ways to lose a right loop show only when its result is late (25, 33).
- Gravity is constant, its estimate is not: enforced at once, it turned the pose by 4.7° (25, 33).
- A loop's correction arrives in two parts; the second, with the next window adjustment, was up to 57 cm (33).
- Splats need not be offline: under a second on 8 GB, with a SLAM's own poses (21).
- A time per sweep from a staircase says nothing about a quad: 6 ms against 26 (33, case 22).
- A GPU does the matching's arithmetic in under 1 ms instead of 20; the whole sweep became less than twice as fast, and the result no better (33).
- Accepted loops may change nothing: count the corrections, not the loops (14).
- Reference orientation is not to be trusted for relative poses (chapters 14, 24, 25).
- Textbook RANSAC counts are too small with noisy minimal samples (15).
- Free brightness parameters can swallow the image error (17).
- A stereo calibration report can be wrong by 0.3°, and matches alone cannot repair the squint (15, 25, 31).
- A calibration belongs to a day: an excellent one from four weeks later is useless (32).
- Old keyframes held *fixed* in a local bundle adjustment hand on their scale: 7 % in 160 s, against the stereo pair. Hold them softly (16, 31).
- A patch bent as if its surface faced the camera is off by half a pixel after eight keyframes, without any noise. The neighbours' distances give the slant and halve it (17, 31).
- Reusing points of 30 earlier keyframes instead of 10 removed the creeping scale (31).
- After a loop, adjusting the whole map cuts the final error by half to two thirds against the pose graph alone (14, 16, 31).
- A repeated image is the most dangerous one: many matches, all saying "we stand still" (30, 31).
- Five recordings of five better, the unseen sixth worse: a gain is proven only where the idea did not grow (27).
- ORB-SLAM3's fisheye mode ignores points beyond 5.5 m on an 11 cm pair (18, 31).
- The median residual against its own level tells a bad match; the RMS does not (30).
- A pose correction is not a motion; a wider search when lost does harm (25, 28).
- One wrong degree hurts an aligned ATE most in the *middle* of the path, not at the start (24, 29).
- Drift must not be expressed in the reference's orientation, and much of the error is shared by all systems (24, 27).
- Good geometry does not mean a well-held tilt (23, 27).
- The flatness threshold decides which walls may vote (13, 25).
