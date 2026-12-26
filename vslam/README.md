# Visual SLAM

The next stage of the project ([plan](../docs/plan_visual_slam.md), theory: [cookbook chapters 15 to 19 and 31](../docs/cookbook/31-visual-slam-in-practice.md)). So far: the recordings' format, the stream between a front end and the web UI's **Visual** tab, calibration, and a stereo-inertial SLAM.

| file | what |
|---|---|
| `vso.py` | the stream (below): writer for front ends, reader for the web UI |
| `tools/calib.py` | camera calibration: `check` and `refine` from ordinary recordings, `board` from nothing with an AprilGrid ([chapter 32](../docs/cookbook/32-camera-calibration.md)) |
| `tools/make_cam.py`, `tools/make_json.py` | a bag to `NAME.cam`; Kalibr's file to `NAME.json` |
| `cpp/` | the visual SLAM itself, in C++: stereo and IMU, local map, loops, global adjustment ([how it works](../docs/cookbook/31-visual-slam-in-practice.md), steps 5 to 7) |
| `tools/faults.py` | what damage does: dark, frozen, missing, blurred images, a dead camera, a silent IMU, put into a recording ([results](../docs/cookbook/31-visual-slam-in-practice.md), step 8) |
| `tools/score.py` | a run of it against the ground truth |
| `stereo_vo_stream.py` | the cookbook's stereo odometry (`docs/cookbook/code/ch31_stereo_vo.py`) as a live front end; needs OpenCV |
| [orbslam3-dev](https://github.com/waxz/orbslam3-dev) `run_cam --stream` | ORB-SLAM3 as a live front end (GPL, separate repository) |

## A recording
`NAME.cam`: the stereo pair as recorded (JPEG) and the camera's IMU, made from a ROS 1 or ROS 2 bag by `tools/make_cam.py`. "CAM1" + 4 zero bytes, then records in time order: `u8 kind, u8 camera, u16 0, u32 size, f64 stamp`, payload. Kind 1: an image; 2: gyro and accelerometer, 6 f64.

`NAME.json` beside it: what a front end must know. Paths are relative to the file.

```json
{"calib": "calib/camchain-imucam.yaml", "fix_deg": [-0.302, -0.007, 0.009], "left": 1,
 "T_base_imu": [1, 0, 0, 0.038, 0, -1, 0, -0.008, 0, 0, -1, 0.065, 0, 0, 0, 1],
 "gt": "gt.csv", "gt_shift": 0.0, "orbslam3": "ncd_collection1_rect.yaml"}
```

`tools/make_json.py` adds the cameras written out (`cams`, `T_cam1_cam0`, `T_cam0_imu`, `t_imu_minus_cam`), which C++ and `calib.py` read; `T_imu_lidar` (camera's IMU <- lidar) lets `calib.py` use a lidar.

`fix_deg`: a correction of the rotation between the cameras. `T_base_imu`: the ground truth's body from the camera's IMU. `gt_shift`: seconds to add to the ground truth's stamps.

## The stream (VSO1)
A front end plays the recording itself and writes records to its standard output, with the same 16-byte head as above (stamp: the image's):

| kind | payload |
|---|---|
| 10 start | JSON: `label`, `cam` (the camera whose corners are sent), `gravity` (true: the world's z is up; false: the UI levels the first pose) |
| 11 frame | f64 × 7: position, quaternion (x y z w) of the **camera's IMU** in the world; i32 state (1 tracked, 0 lost); f32 ms; u32 n; n × f32 × 3: corner u, v in the raw image, frames it has been followed |
| 12 points | n × (f32 × 3, u32): map points in the same world, and each one's number. Sent again with the same number, a point has moved: a map keeps the newest |
| 13 final | n × f64 × 8: stamp, position, quaternion: the path after all corrections |
| 14 end | JSON: a summary |

It reads lines from its standard input: `pause`, `resume`, `speed X` (0: as fast as possible), `stop`. Everything else it prints goes to standard error.

## Tests

```bash
python -m pytest vslam/tests          # calibration on simulated rigs, the built program; needs OpenCV; about a minute
cmake -S vslam/cpp -B vslam/cpp/build && cmake --build vslam/cpp/build && ctest --test-dir vslam/cpp/build
```

## Run it

```bash
vslam/cpp/build/vslam REC.bag --json REC.json --out /some/folder/run1   # straight from a ROS 1 bag, nothing extracted; a split one: A.bag,B.bag
vslam/cpp/build/vslam REC.cam --out /some/folder/run1        # run1.live.txt (pose of every image), run1.final.txt (after all corrections), run1.loops.txt, run1.info.txt
python vslam/tools/score.py REC.cam /some/folder/run1        # needs numpy
```

**Long walks:** where three older keyframes stand within 1 m and look the same way, a keyframe is retired once more than 150 are active: it keeps its place and gives up the rest. An hour in one courtyard takes 0.5 GB. `--set most=0` keeps everything. `--laps N` makes a long walk from a short `.cam`. [Measured](../docs/cases/bounded_memory.md); open: over an hour the scale may creep by up to 0.8 %.

**For a robot:** `run1.odom.txt` holds a pose and velocity per IMU sample (stamp, place, quaternion x y z w, velocity, age of the last image result) in a frame that no loop moves, and `run1.map_odom.txt` that frame's place in the map, whenever it changes. Results count as 50 ms late (`--delay MS`); steps fade out (`--fade S`). In a program of your own: `Follower` in `cpp/include/vs/follow.hpp`, fed with `odom_nav()` and `odom_gravity()`. [How well it works](../docs/cases/smooth_pose.md).

**Too slow a computer** (`--speed 1`, or a live source): one image waits at most, loops and the whole map are taken when they are ready, and the window adjustment shrinks when keyframes take over 0.1 s (`--set budget=S`). The summary counts it: `skipped`, `age_ms` (median, 95 %, worst), `keyframes_by_level`. `--all`: every image, however late. Played as fast as possible (the default) nothing is left out. [Measured](../docs/cases/falling_behind.md) with `scripts/arm/arm.sh 2 3 2G vslam ...`: like two cores three times slower, with 2 GB.

`--fault right:60:10`: camera 0 of our rig is dead for 10 s from second 60 (kinds: `cpp/include/vs/faults.hpp`). `--speed 1`: as recorded; `--set name=value`: a setting (`Options` in `cpp/include/vs/odometry.hpp`). The same recording gives the same poses, bit for bit. In the web UI: Visual tab, "stereo + IMU + loops". `--set imu=0`: without the inertial state; `--set loops=0`: odometry only.
