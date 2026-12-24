# 28. Anatomy of the frameworks

*Level: advanced to PhD. Needs: chapters 8 to 21, or curiosity about how real systems are built.*

A paper describes the estimator. A program is mostly the rest: threads, queues, unit conversions, and what happens when a message is missing. This chapter opens 23 systems and compares exactly that.

**How to read it.** Everything was *read* at fixed commits ([READING.md](READING.md)), nothing was run. Statements marked ° are deductions from the code ("this would follow"), not observed. Line numbers are in the reading notes; the most striking ones were opened twice. Respect for the authors:
these are research programs that work, given to us with source. The faults below are the kind every program has, ours included.

## 1. The common skeleton

```
 driver ─► INPUT DOOR ─► SYNC ─► PREPROCESS ─► PREDICT ─► ASSOCIATE + SOLVE ─► GATE ─► MAP ─► KEYFRAME ─► BACK END
            order, NaN,   IMU     range, voxel,  IMU or     points/pixels       is it    insert   enough       loops, BA,
            units, gaps   covers  deskew, grey,  constant   to map              true?    or not   new?         graph
                          sweep?  features       velocity
```

The boxes in capital letters that papers skip, *door*, *sync* and *gate*, are where robots fail.

## 2. One-paragraph portraits

**Lidar**

| system | structure | estimator | what is special in the code |
|---|---|---|---|
| LOAM (A-LOAM) | 3 processes | scan to scan, then scan to map | the slow stage drops, the fast one never; a correction $T_{map\leftarrow odom}$ joins them. Deskew switched off |
| LIO-SAM | 4 processes | matching + separate IMU graph + pose graph | two outputs: one that jumps with loops, one that never does |
| KISS-ICP | 1 object, 1 call | point-to-point ICP | a whole odometry in 30 lines; time needs no unit |
| KISS-SLAM | 1 Python thread | + 100 m local maps, small graph | the odometry is not touched, only restarted per map |
| CT-ICP | library | two poses per sweep | on failure, dumps sweep, map and guess to disk before dying |
| DLIO | IMU and lidar callbacks + helper | GICP + observer | background map building gives way to the real-time path |
| FAST-LIO2 | 1 thread | iterated filter | the classic "wait until the IMU covers the sweep" |
| VoxelMap | the same skeleton | + plane uncertainty | as shipped: no deskew, no IMU |
| FAST-LIVO2 | the same + camera | lidar, then image update | sweeps are cut again at image times |
| GLIM | 3 worker threads | fixed-lag smoother, matching factors | best input door; repairs its own solver failures |
| Cartographer | caller + pool of 4 | grid matching, branch and bound | a collator that orders all sensors before anything else |
| PIN-SLAM | 1 Python process + GPU | point to neural distance field | a doubtful sweep never enters the map |

**Camera**

| system | structure | estimator | what is special in the code |
|---|---|---|---|
| ORB-SLAM3 | 3 threads + bundle adjustment on demand | keyframe BA | the keyframe decision is the pressure valve for a slow mapper |
| DSO | 2 threads, or 1 | photometric window | a written catch-up policy; double buffer between threads |
| VINS-Mono | 3 processes | sliding window | the solver gets 40 ms, so results depend on the computer's load |
| OpenVINS | 1 thread by default | MSCKF | handles every border case of IMU selection in one function |
| Kimera-VIO | 1 thread per module, or all in one | iSAM2 smoother | the same code runs sequentially with one switch: testable |
| DROID-SLAM | 1 (async: 2) | learned flow + BA | global optimisation after the last frame |
| DPVO | 1 + reader | learned patches + BA | every rejected frame still gets a pose |
| MASt3R-SLAM | 2 processes | pointmaps + Sim(3) graph | starts from one image, no motion needed |
| SplaTAM, MonoGS, NICE-SLAM | 1 to 3 | rendering loss | offline habits: first pose from the ground truth in two of three |

## 3. When the computer is too slow

Three policies, three ways to fail:

| policy | who | latency | danger |
|---|---|---|---|
| **drop** | LIO-SAM, KISS-ICP (middleware), DLIO | bounded | a motion model "per sweep" is wrong after a gap |
| **grow** | FAST-LIO2, VoxelMap, FAST-LIVO2, VINS-Mono, OpenVINS, GLIM | without limit | memory, stale poses |
| **block** | Kimera (5 packets), DPVO (8), ours in replay | bounded | only for recordings; a live sensor does not wait |

LIO-SAM limits itself to one sweep per 0.15 s: a 10 Hz lidar is mapped at 5 Hz even on a fast machine°.

Good rules seen in the code: drop in the *slow* stage only (A-LOAM); when dropping an image keep its IMU data (Kimera, ORB-SLAM3's ROS node); when dropping sweeps carry their odometry into the next prediction (our 2-D front end); predict per *second*, not per sweep (VoxelMap).

**Determinism** needs one thread, or a fixed order of hand-over. Of 23 systems about six can give the same output twice. Without it you cannot tell a change from luck (chapter 24).

## 4. Preprocessing, side by side

**Lidar** (values as shipped)

| | range (m) | filter: size, which point | deskew by, to | IMU |
|---|---|---|---|---|
| LIO-SAM | 1–1000 | 0.4 surface, 0.2 edge; centroid | gyro rotation only, first point | 9-axis required |
| KISS-ICP | 0–100 | 0.5, then 1.5; first | last motion, end | – |
| CT-ICP | none | 0.5; random | estimated | – |
| DLIO | box of 1 m cut out | 0.25; centroid, *in the world frame* | IMU, median point | with lever arm |
| FAST-LIO2 | from 0.5–4 | every 3rd–4th, then 0.5; centroid | IMU, end | scaled so that rest is 9.81 |
| VoxelMap | none effective | 0.5; centroid | none as shipped | off |
| FAST-LIVO2 | from 0.6–1 | 0.1; centroid | IMU, image time | scaled |
| PIN-SLAM | 2.5–80 | 0.05, then 0.6; nearest the centre | last motion, middle | – |
| GLIM | 0.5–100 | 1.0 grid, 10 000 random | IMU, start; again after smoothing | unit detected |
| Cartographer 2-D | 0–30 | 0.025, adaptive until 200 points | extrapolator | gravity filter |
| slam3d (ours) | 0.8–50 | 0.3 → 0.1 until 1 500 points; first | gyro, middle | gyro only |

*Which point represents a voxel?* **First:** a real measurement, cheap, depends on the order. **Random:** unbiased, needs a seed. **Centroid:** averages noise, but invents points off the surface at edges, and averages every other field too (time, ring). **Nearest the centre:** regular, costs a sort.

**Camera**

| | contrast | detector | tracks | undistort | outliers |
|---|---|---|---|---|---|
| ORB-SLAM3 | – | FAST 20, retry 7; 1 200 | descriptors | points | χ² in 4 rounds |
| DSO | response, vignette | gradient; 2 000 | direct | image | Huber, energy |
| VINS-Mono | CLAHE | Shi-Tomasi; 150, 30 px apart | KLT 21 px | points | fundamental matrix, 1 px |
| OpenVINS | equalisation | FAST; 200 in 5×5 cells | KLT 15 px | points | the same + χ² 95 % |
| Kimera | off | Shi-Tomasi; 300 | KLT 24 px, started by the gyro | points | 2-point RANSAC with the gyro |
| DROID, DPVO | network norm | all, or 96 random patches | learned | image | learned weights |

Do not mix contrast enhancement with a photometric residual. Feature systems undistort *points*; it is cheaper and loses no image.

## 5. Edge cases: the table nobody publishes

– means: we found no handler.

| what happens | LIO-SAM | KISS-ICP | DLIO | FAST-LIO2 | GLIM | PIN-SLAM | slam3d |
|---|---|---|---|---|---|---|---|
| starts while moving | velocity fine, bias not | wide first gate | motion becomes bias and tilt° | becomes bias, gravity, scale° | **handled**: lidar odometry first | – | gyro only |
| IMU late | drops the sweep | no IMU | waits, no timeout | waits | waits, warns | no IMU | waits, silent° |
| hole in the IMU | one long step | | one long step | one long step | warns; constant velocity | | last turn rate goes on° |
| time runs backwards | stalls° | not noticed | negative step° | clears one of two queues | refuses and says so | not noticed | live: – |
| no time per point | warns | warns | deskew off for good, silent | rebuilt from the angle (Velodyne) | rebuilt from the order | guessed from the layout | silent |
| time field constant | no effect | 0/0: all points vanish° | one pose | | used as is | **treated as missing** | |
| empty sweep | undefined° | undefined in ROS° | skipped under 64 points | skipped | undefined° | skipped under 10 | lost |
| no matches | under 50: no step | **zero matches count as converged**° | – | only zero handled | IMU carries on | invalid | under 40: lost |
| corridor | weak directions dropped | – | – | – | smoother's window | only with the viewer open° | translation only |
| impossible jump | IMU graph: 30 m/s | – | – | – | – | over 5 m: restart | 1 m or 20°: lost |
| solver fails | – | – | – | – | **caught, repaired, retried** | – | step refused |
| doubtful sweep into the map? | yes° | yes° | yes° | yes° | | **no** | **yes** |

| what happens | ORB-SLAM3 | DSO | VINS-Mono | OpenVINS | Kimera |
|---|---|---|---|---|---|
| standing at start | waits | waits | waits | starts at rest | assumes rest, untested |
| turning on the spot at start | refuses | waits | gate lets it pass° | waits | untested |
| hole in the IMU | integrates over it | no IMU | integrates over it | stretches the last sample | integrates over it |
| frame without IMU | dangling pointer° | | image waits | clones the pose° | dropped, IMU kept |
| time runs backwards | **new map** | not noticed | full reset | dropped | dropped |
| lost | vision: relocalise 3 s; with IMU: predict 5 s, then a new map | stops | restarts at the origin° | no such state | program ends |
| standing still | a keyframe every 0.5 s | nothing | IMU term grows, cut after 10 s | detector, off by default | zero-velocity terms |
| NaN | one check, in local BA | step set to zero | passes the tests° | passes the tests° | backup and retry |

Nobody checks whether the IMU is saturated. Only GLIM is built to start in motion.

## 6. Twelve traps, by name

1. **Half a queue.** Clouds and their times in two queues; on a time jump only one is cleared, and every later sweep gets an older time°. (FAST-LIO2, VoxelMap, FAST-LIVO2.) *One queue of records.*
2. **The stale output.** An early `return` leaves the output from last time. FAST-LIO2 without IMU samples matches and inserts the *previous* sweep again°.
3. **Not enough, try again, for ever.** `return false` without removing the item: one nearly empty cloud stops FAST-LIVO2's lidar mode°.
4. **Division by a range that is zero.** Normalising time by max − min.
5. **Orphans.** NaN points removed, their time stamps not: each point gets another's time° (KISS-ICP's Python reader, copied into PIN-SLAM).
6. **NaN walks through the gate.** `if (x > limit) reject` is false for NaN. Write `if (!(x <= limit)) reject`.
7. **Zero means success.** No matches → zero step → "converged".
8. **A check that depends on the viewer.** PIN-SLAM computes the eigenvalues for its degeneracy test only when the display is on°.
9. **Recovery that cannot run.** VINS-Mono sets a flag "continue from the last pose" and calls a function that clears it. DSO prints "hope we may somehow recover" and returns NaN°.
10. **One switch, two effects.** ORB-SLAM3 without loop closing also never fills the database that relocalisation needs°.
11. **Waiting without a clock.** A dead sensor silently stops the whole system.
12. **Helpful deletion.** LIO-SAM's map service runs `rm -r` on `$HOME` plus the name you typed. Read a program's `system()` calls before you use it.

## 7. Twelve things to copy (as ideas; mind the licences)

1. Repair the time per point in *one* place, with rules and warnings (GLIM).
2. Four named answers to "is there IMU for this frame?": available, not yet, never, too few (Kimera).
3. Keep doubtful sweeps out of the map, but force one in after a few skips (PIN-SLAM, CT-ICP).
4. Two outputs: smooth odometry, and a corrected pose that may jump (LOAM, LIO-SAM).
5. Use a new map when it is ready; never wait for it (DLIO).
6. Initialise from lidar motion and IMU together (GLIM).
7. A solver's result is a proposal: back up, check, commit (Kimera, ORB-SLAM3).
8. Ask at run time whether the IMU is better than no IMU (GLIM).
9. One reader for files, pipes and live topics (ours): what happened live can be repeated.
10. The same modules sequential or parallel, by one switch (Kimera).
11. A pose for every input frame, also the rejected ones (DPVO).
12. On failure, write the evidence to disk (CT-ICP).

## 8. A checklist for your own system
- [ ] Time: strictly increasing; a jump has a defined reaction; many refusals in a row mean a restarted clock.
- [ ] IMU: gap limit, unit test at rest, finite, saturation.
- [ ] Zero points, zero features, zero matches are normal inputs. Test each.
- [ ] Every wait has a timeout and a message. Every queue has a limit and a policy.
- [ ] States with names: starting, good, coasting (time limit), lost. Who may change them?
- [ ] A lost frame does not write to the map.
- [ ] Finite first, then range.
- [ ] Sequential mode gives the same output twice.
- [ ] Shutdown: stop input, drain, join, save. And append the trajectory while running.
- [ ] **Fault injection:** drop 10 % of the frames, repeat one, swap two, cut the IMU for 0.2 s and for 2 s, send an empty one, restart the clock. By reading, none of the 23 would pass all.

## 9. The mirror turned on ourselves
The same reading found gaps in `slam3d`, ranked by risk. Numbers 1 and 4 are **fixed**, with injected faults as the test (`docs/cases/lost_sweeps.md`); the others are to be tested before fixing.

| | gap | consequence |
|---|---|---|
| 1, fixed | a lost sweep was inserted into the map, and can become a keyframe with normal weights | later sweeps match to a wrong map; looks healthy |
| 2 | the IMU stops | live: waits for ever, silent; recording: the last turn rate goes on° |
| 3 | bags: IMU rotation against the lidar not applied | wrong rates if the axes differ (known, in the README) |
| 4, fixed | a dropped sweep | point times stretched by the gap, and a prediction for one sweep only |
| 5 | an exception (a cut recording) | no trajectory at all |
| 6 | loop search in the tracking thread | delay grows with the map |

**What the experiment taught.**
- *Reading found the defect, not its size.* With the sensor covered for 1 s, two of five runs ended 1.9 and 14.6 m off; now all are within 2 mm.
- *The obvious fix alone made another case worse* (2.5 → 32 m). The correction after a loss had become a velocity. **A pose correction is not a motion.**
- *Searching wider when lost sounds right and was a disaster* (445 m): it accepts false matches.
- *Our own fix had trap 4 in it:* a division by the duration of an empty sweep.
- *Then:* bad sweeps that match well enough. A check of the residual now refuses most of them (chapter 30). Being wrong and knowing it is easy to handle; being wrong and not knowing it is the hard case (chapter 23).

Ahead of most: live equals offline by construction, dropped outputs are counted, a plausibility gate, two agreeing loops required.

## Exercises
1. Run any two systems through `lio/tools/faults.py`. Which statements marked ° come true?
2. Draw the threads and queues of one system from its source, without its paper.
3. Pick one trap and find it in your own code. (Number 6 is the most common.)

## Mirror
| | |
|---|---|
| project code | `lidar3d_slam/cpp/include/l3d/io.hpp` (input door), `lidar3d_slam/cpp/include/l3d/pipeline.hpp` (gate, map), `lidar3d_slam/cpp/src/slam3d_fastmq.cc` (sync) |
| experiments | `lio/tools/faults.py`, `docs/cases/lost_sweeps.md`, `docs/cases/match_quality.md` |
| what it changed | section 9 is the project's robustness list |
