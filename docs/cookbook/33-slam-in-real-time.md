# 33. SLAM in real time: deadlines, threads, small computers

*Level: advanced. Needs: chapters 11 to 14; 31 for the camera part. Code: [`code/ch33_realtime.py`](code/ch33_realtime.py) (simulation).*

A SLAM that is right but late steers a robot into the wall just like one that is wrong. This chapter turns a good offline program into one that answers in time, on a computer of the size a robot carries. What we built is marked as measured; what we only planned is marked **design**. Nothing here has run on an ARM board yet.

## 1. "Real time" is a deadline, not an average

| user | needs | how late may it be? |
|---|---|---|
| controller (balance, steering) | smooth pose and speed, 100–400 Hz | a few ms, **always** |
| local map, obstacle avoidance | a pose for every sweep | one sweep: 100 ms |
| planner | the right place in the whole map | a second |
| people, splats, a saved map | a good-looking, consistent result | seconds to minutes |

One program with one loop gives everybody the worst of these. So never report "30 ms per sweep" alone: give the mean, the 95 % value, the worst, the recording, the number of cores, and what else was running.

**Measure outdoors.** We budgeted `slam3d` with 8 ms per sweep, measured on a staircase. Outdoors, on math-hard, 15 300 points instead of 1 900 survive the voxel filter: **25.7 ms**, 95 % under 42 (one thread of an i7-8700K). The plan was wrong by a factor of three to four, and no profiler would have told us: the easy recording is the *small* one. (Case 22 in [chapter 25](25-case-studies.md))

**From PC to ARM.** FAST-LIVO2's authors measured 30.0 ms on a desktop i7 and 78.4 on an ARM Kryo 585, 2.6 times as long. We assume 3 until we have a board. Our 25.7 ms then become 77, and the slowest 5 % miss the deadline of 100 ms on one core.

## 2. What happens when a sweep is late

The demo: 10 Hz, 64 ms per sweep on average, so a third of the time is free. For ten seconds the robot crosses an open space, and a sweep takes 2.6 times as long.

| the queue | age of the newest pose: median | 95 % | worst | sweeps skipped |
|---|---|---|---|---|
| first in, first out | 100 ms | 3 800 ms | **5 000 ms** | 0 |
| holds one item, the newest | 100 ms | 300 ms | 500 ms | 33 of 1 200 |

The first queue loses nothing and is five seconds behind. **A queue between a sensor and an estimator holds one item.** The exception is the IMU: never drop a sample, they are small, and the next prediction needs all of them.

Skipping needs a method that survives it: predict over the gap with the IMU, and test it by leaving out sweeps on purpose (chapter 28, `lio/tools/faults.py`).

## 3. Three levels

```
 A  every IMU sample, < 1 ms     newest filter state + IMU              odom -> body: smooth, never jumps  ──► controller
 B  every sweep or image         match lidar, then image patches        corrects A's state                 ──► local map
 C  when there is time           loops, whole map, levelling, splats    map -> odom: may jump              ──► planner, viewer
```

A never waits for B, B never waits for C. Each has its own thread, and one-item queues between them. The systems of chapter 28 that behave well have this shape (LOAM, LIO-SAM, DLIO, Cartographer), whatever their estimator. Our visual SLAM has all three, tested on recordings with results held back by 50 ms (`vslam/cpp/include/vs/follow.hpp`); the lidar SLAM has B and C.

## 4. A late result belongs to its own time

A lidar pose is ready 80 ms after the sweep. Meanwhile the robot has moved. In the demo a cart drives at about 1 m/s, with a noisy accelerometer:

| the late place is … | error of the live position, median |
|---|---|
| used as if measured now | 5.0 cm |
| put at its own time, then the stored IMU samples are applied again | **0.7 cm** |

So level A keeps the IMU samples and states of the last half second. A correction goes to the state it belongs to, and the samples after it are replayed: a hundred small matrix products, well under a millisecond. The error of the wrong way is speed × delay: invisible on a bench, 16 cm at 2 m/s.

The same rule holds for clocks: use the time of measurement, not of arrival (chapter 8).

## 5. Two frames, or the robot jerks

A loop closure is a good thing for the map and a shock for the controller. In the demo the odometry has slid 40 cm to the side when the loop repairs it:

| | largest step of the steering command |
|---|---|
| the correction is mixed into the pose | 1.60 rad/s |
| `odom → body` untouched, correction in `map → odom` | **0.008 rad/s** |

$$T_{map\leftarrow body}=T_{map\leftarrow odom}\;T_{odom\leftarrow body}$$

The right factor drifts and is smooth; the left one is corrected and may jump. The controller lives in `odom`. The planner moves the *goal* into `odom`, as slowly as it likes. ROS prescribes these frames (REP 105), and a commercial module does it as well: Manifold's manual for the Odin1 Lite gives exactly this reason for its `map → local_map → odom`.

**On real recordings** our visual SLAM moved its live pose by up to 1.6 m at a loop. With the two frames the odometry moves by 15 mm at most at loops, 30 mm at any image, and these steps are faded out. It also became *better* nearby (error in 10 m pieces on quad-easy: 1.8 cm instead of 3.9) and worse far away, as odometry should be. A pose per IMU sample costs 1 µs.

Three things the simple picture does not tell ([the case](https://github.com/waxz/slam-dev/blob/main/docs/cases/smooth_pose.md)):
- **A loop does not end with the loop.** The next local bundle adjustment pulls the newest keyframes the rest of the way: steps of up to 57 cm, half a second later. Hang the frame on the keyframe *before* the newest: whatever moves that one is a correction of the map.
- **Down, yes, but slowly.** A robot needs true roll and pitch, so the frame must not tilt with the map. But a window's estimate of gravity shakes, ours by up to 4.8° between keyframes. Turn with the map, lean towards gravity over ten seconds.
- **Try a silent IMU.** Ours answered three seconds of silence with 22 m/s: one integration step from the last sample to the next. Over a gap, go on straight.

## 6. Giving way in order

When level B is late for a second (average of the last ten sweeps over 70 ms), something has to give. Decide the order *before* it happens (**design**):

1. pictures for the viewer;
2. camera images, while the lidar is well;
3. a coarser voxel;
4. every second sweep;
5. never: IMU samples, and never a half-finished map update.

Each step is logged and shown. A system that silently got worse is one more thing to debug.

Test it by taking cores away (`taskset -c 0,1`), not by hoping.

## 7. Live and repeatable

Threads that merge "when ready" make every run different, and then no small change can be judged (case 20). The cure: the result of level C is merged at a fixed moment **of the recording**, chosen when the work starts. In a replay the program waits for it; live, it is merged at the next such moment if it is not ready, and logged. Our visual SLAM does this, and two runs are equal to the last bit.

How much it matters shows in others' programs, on the same machine:

| program | two runs of the same recording |
|---|---|
| Voxel-SLAM, real-time pace, three runs | ATE equal to 0.01 cm |
| FAST-LIVO2, camera off (stairs, first 40 s) | equal |
| FAST-LIVO2, camera on (the same) | up to **17 cm** apart in place |

Over whole recordings the last one's ATE agrees within 0.03 cm, but on the stairs it goes from 4.4 to 5.1. Where a program does not repeat, quote the spread.

## 8. Faster for free

Before new hardware, look at what the work consists of. For lidar matching the cost is points × iterations × neighbours, and most points repeat what others say.

`slam3d` with a voxel filter of 0.5 m instead of 0.3 (rules written before the runs; one thread; median of 3, stairs of 7; the two recordings marked * had not been seen with it):

| ATE in cm, ms per sweep | cloister* | quad-medium* | math-hard | stairs |
|---|---|---|---|---|
| 0.3 m | 5.53, 13 | 6.11, 22 | 5.18, 24 | 7.15, 6.3 |
| 0.5 m | **5.08, 9** | **5.95, 15** | **4.96, 15** | 9.10, 7.5 |
| 0.5 m, map spacing as before | 5.22, 9 | 5.95, 16 | 4.89, 16 | **6.23, 6.6** |

Outdoors a third faster and no worse. On the stairs it failed at first, and was even *slower*: another part of the program scaled the map by the ratio to the start value (case 21). The third line is now the default (`pre.scale_ref`). Its price: after 3 s without a usable sweep, 2 instead of 4 of 8 cases find back to within 0.5 m. *Test a cheaper setting on damaged data too; healthy recordings do not show what the spare points were for.* At 0.8 m it breaks everywhere outdoors (22 to 41 cm). More points are no remedy either: 0.08 m, 55 000 points, gives 6.0 cm on math-hard.

## 9. GPU, NPU: what do they buy?

We moved the matching of `slam3d` (neighbour search, plane fits, sums) to CUDA on an RTX 3070, as a proof of concept. Math-hard, ms per sweep:

| | CPU, 1 thread | CPU, 4 threads | CUDA | of it: copying the map |
|---|---|---|---|---|
| matching, 15 300 points | 20.0 | 9.1 | 7.6 | **6.9** |
| matching, 55 100 points | 52.9 | 24.3 | 2.5 | 1.0 |
| the whole sweep, 15 300 points | 25.7 | 15.5 | 13.8 | |

- The arithmetic takes under 1 ms. **Moving data and the part left on the CPU decide**: unpacking and filtering stay at 4 to 10 ms. This is Amdahl's law: with a share $p$ of the work made $s$ times faster, the whole gains $1/((1-p)+p/s)$, never more than $1/(1-p)$.
- It did not become more accurate. A GPU frees CPU cores; it does not improve the estimate by itself.
- In the camera program 5 of 14 ms per image are patch alignment and would suit a GPU. Its *peaks* (95 %: 53 ms) come mostly from keyframes and the search for old places, which would not.

**Which accelerator is on the board?**

| | runs | does not run |
|---|---|---|
| CUDA (Jetson, PC) | anything parallel | on any other maker's chip. An RK3588 has a Mali GPU: OpenCL, Vulkan |
| NPU (RK3588: RKNN) | neural networks, best in 8 bits | hash tables, linear solvers, patch alignment |

So the NPU's natural job in SLAM is level C: recognising places. The installer and the readable text of Manifold's host package for the RK3588 point the same way: they name MixVPR and SuperPoint as 8-bit networks for the NPU, and a loop search of 0.5 to 2 Hz. We found no sign of an NPU in the odometry. (What we read, and what we did not: `docs/realtime_design.md`, section 7.)

## 10. How fast are the others?

| | computer | ms per frame | source |
|---|---|---|---|
| FAST-LIO2 | ARM (Khadas VIM3) | 46–100 | its paper |
| FAST-LIVO2 | ARM (Qualcomm RB5) | 78 | its paper |
| FAST-LIVO2 | RK3588, no accelerator | 76, slimmed 58 | [2501.13876](https://arxiv.org/abs/2501.13876) |
| Voxel-SLAM, Newer College settings | our PC, two runs side by side | 22–51 | measured |
| Voxel-SLAM, Hilti settings | the same | 19–111, not in time on quad-easy | measured |
| `slam3d` | our PC, one thread | 6 (stairs) to 26 (math-hard) | measured |

Read with care: different lidars, point counts and settings. Lidar, camera and IMU in one estimator at 10 Hz *is* possible on an RK3588 without any accelerator. That is the only conclusion this table carries.

## 11. Checklist
1. Who needs the pose, how smooth, how late at most? Write the three numbers down.
2. Time per item on your **largest** place: mean, 95 %, worst.
3. All queues hold one item, except the IMU's.
4. Late results go to their own time; the IMU is replayed.
5. `odom → body` never jumps: record a loop closure and look at the largest step.
6. The order of giving way is written, and tested with fewer cores.
7. Memory after an hour, not after a minute: keyframe images are the first to grow.
8. Heat: the speed after 30 minutes, in the closed housing.
9. The recording of the raw sensors runs beside it, or you will never find out why it failed.

## Exercises
1. In `serve`, let a sweep cost more the longer the last one is ago (the gate must be wider). When does the one-item queue collapse too?
2. In `late`, what does the wrong way cost at 80, 40 and 10 ms? Which delay can you ignore?
3. In `frames`, let the goal move into `odom` ten times faster. Which speed does your robot bear?
4. From section 9: what is the best possible time per sweep if matching cost nothing? What would you speed up next?

## Mirror
| | |
|---|---|
| project code | `lidar3d_slam/cpp/src/slam3d_fastmq.cc`, `vslam/cpp/src/vslam.cc` (live programs); `vslam/cpp/include/vs/odometry.hpp` (`begin_global`, `merge`: work merged at a fixed moment of the data; `carry`: the two frames), `vslam/cpp/include/vs/follow.hpp` |
| experiments | `docs/realtime_design.md` (budgets, voxel test, CUDA); `docs/cases/gap_math_hard.md` (Voxel-SLAM, FAST-LIVO2); baselines in `waxz/voxelslam-dev`, `waxz/fastlivo2-dev` |
| state | measured on a PC only. Level A and the two frames: in `vslam` (`docs/cases/smooth_pose.md`), delay simulated. The order of giving way, bounded memory: planned |
| what it changed | the budget is measured outdoors; the camera is no longer the next step for the lidar; per-plane uncertainty is a test, not a plan |
