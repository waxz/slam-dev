# Benchmark: 3-D lidar, visual and lidar-visual SLAM

26 December 2026. Six recordings of Newer College 2021 (handheld: Ouster OS0-128, stereo cameras, IMU), three families of systems, one scoring function. The 2-D benchmark is in [benchmark.md](benchmark.md).

**In short**
- **Lidar + IMU:** no system wins everywhere. Ours is best on cloister and on math-hard among the runs that cover it; others are better on quad-hard and on the stairs.
- **Stereo cameras + IMU:** ours is ahead of ORB-SLAM3 on five of six; on the stairs both have about 8 cm, where two of its three runs crashed. It is still up to ten times less accurate than a lidar.
- **Lidar + camera + IMU:** we have no such system yet. With FAST-LIVO2 the camera brings 0.5 cm on math-hard and 0.3 on cloister, and nothing on the others.

Position error in cm (ATE, RMSE), **median of three runs** unless marked. Bold: the lowest measured here in the column.

## Lidar + IMU

| | quad-easy | quad-medium | quad-hard | math-hard | cloister | stairs |
|---|---|---|---|---|---|---|
| path | 247 m | 260 m | 235 m | 321 m | 429 m | 57 m |
| **slam3d** (ours), odometry | 6.90 | 5.95 | 5.17 | **4.96** | 5.22 | 6.01 |
| **slam3d** + back end | 6.91 | 5.84 | 5.06 | 4.98 | **4.96** | 6.20 |
| FAST-LIO2 | 6.79 | 5.62 ¹ | 7.76 ¹ | 5.55 | – | 42.7 |
| FAST-LIVO2, camera off ¹ | 7.05 | 6.02 ² | 4.63 | 6.16 | 6.03 | **4.78** |
| Voxel-SLAM, Hilti settings, live | 6.90 | 5.71 | **4.55** | 57 % ³ | 5.97 | 6.79 |
| … after its global adjustment | 6.83 | **5.58** | 4.58 | 57 % ³ | 6.04 | 7.58 |
| Voxel-SLAM, Newer College settings, live | 6.80 | 5.63 | 5.32 | 88 % ³ | 6.77 | failed |
| … after its global adjustment | **6.78** | 5.59 | 4.86 | 88 % ³ | 6.23 | failed |
| *GLIM, as published* ⁴ | *7.0* | *5.9* | *4.3* | *4.8* | – | *4.6* |

¹ One run. ² The program aborts 6 s before the end ("double free or corruption"), in every run and both modes; 97 % of the walk are scored. ³ It starts late: it wants measured gravity within 9.6 to 10.0 m/s², this IMU gives 9.53 to 9.55. Over the same part of the walk:

| math-hard, only the part covered | slam3d | slam3d + back end | Voxel-SLAM live | after its adjustment |
|---|---|---|---|---|
| last 88 % (Newer College settings) | 4.96 | 4.92 | 4.95 | **4.38** |
| last 57 % (Hilti settings) | 5.33 | 5.18 | **4.01** | 4.38 |

⁴ [arXiv 2407.10344](https://arxiv.org/abs/2407.10344), Table V, its authors' settings and scoring: beside the table, not in the ranking. Run here with its stock settings GLIM gave 6.9, 5.8, 4.8, 4.8 cm, and lost the stairs by about 2 m ([table](../lidar3d_slam/README.md)).

**Spread of three runs.** Ours, with `pre.rmin` 0.79, 0.80, 0.81 m (it repeats exactly otherwise): quads within 0.07 cm, math-hard 4.89–5.04, cloister 4.85–5.23, **stairs 5.72–7.37**. Voxel-SLAM: equal to 0.01. FAST-LIO2: up to 0.17. *On the stairs differences under 2 cm mean little; the quads share about 5 cm of error that is common to all systems ([why](cases/gap_math_hard.md)).*

## Stereo cameras + IMU

| | quad-easy | quad-medium | quad-hard | math-hard | cloister | stairs |
|---|---|---|---|---|---|---|
| **vslam** (ours), final | **8.0** | **11.0** | **12.0** | **49** | **7.1** | 8.6 |
| ORB-SLAM3 stereo + IMU, final | 17 | 32 | 47 | 92 | 13 | 8, two of three crashed |
| ORB-SLAM3 stereo, final | 21 | 86 | 29 | lost, 29 % covered | 123 | lost, 27 % covered |
| **vslam** (ours), live | **28** | **18** | **19** | **69** | **35** | **9** |
| ORB-SLAM3 stereo + IMU, live | 134 | 560 | 109 | 140 | 174 | 140 |

*Final:* the path after all loops and the adjustment of the whole map. *Live:* each pose as it was known at that moment, which is what a robot gets.

- Same images, same corrected calibration for both. ORB-SLAM3 with the settings of its TUM-VI example, not tuned, played at real time.
- Spread, ours: final 7.9–**17.3**, 10.6–11.2, 11.3–13.3, 47–59, 6.9–7.3, 6.9–12.2; live 27–33, 18–20, 15–24, 63–75, **13–40**, 7–12. Three values of `max_points` (280, 300, 320); quad-hard, math-hard and stairs ten.
- *These are the numbers since the map is bounded* (26 December, [case](cases/bounded_memory.md)). Before, keeping every keyframe: 9.0, 10.9, 11.5, 46, 6.9, 8.0. The run with 17.3 is a map 0.4 % too small: an open problem, worse in walks of an hour.
- Our settings were chosen on the first four and the stairs. **Cloister was held out:** program, settings and pass rule were fixed before its images were opened ([chapter 31](cookbook/31-visual-slam-in-practice.md), step 9).

## Lidar + camera + IMU

| | quad-easy | quad-medium | quad-hard | math-hard | cloister | stairs |
|---|---|---|---|---|---|---|
| FAST-LIVO2 | 7.06 | 6.02 ² | 4.65 | 5.62 | 5.72 | 4.80 (4.44–5.08) |
| the same, camera off ¹ | 7.05 | 6.02 ² | 4.63 | 6.16 | 6.03 | 4.78 |
| **what the camera changes** | 0 | 0 | 0 | **−0.54** | **−0.31** | 0 |
| *for comparison: slam3d + back end, lidar only* | *6.91* | *5.84* | *5.06* | *4.98* | *4.96* | *6.20* |
| **ours** | *planned: step L3 of the [plan](plan_visual_slam.md)* | | | | | |

- FAST-LIVO2 with its authors' values: the camera part from their HILTI22 file, the lidar part from their NTU_VIRAL file. Every third image, 10 per second. It has **not** been checked here on its authors' own data.
- Spread of three runs: 0.03 cm at most; on the stairs 0.6.
- These places are full of geometry. A camera beside a lidar is worth most where geometry is missing (tunnels, long corridors, open fields). No recording here is of that kind, so this table cannot show it.

## How it was scored
- **ATE:** the estimate at the truth's stamps (interpolated), one rigid fit without scale, RMSE of the distance (`lio/tools/ate.py`). The two ORB-SLAM3 rows and their coverage come from [chapter 31](cookbook/31-visual-slam-in-practice.md): the same fit, but the truth interpolated at the images' stamps.
- **Start:** every system starts at its own zero. The truth is used for scoring only.
- **Body:** all poses are moved into the truth's body with one set of extrinsics. That is why some numbers differ by up to 0.4 cm from older tables of this project.
- **Truth:** the dataset's: lidar matched to a surveyed laser scan. Stairs: its stamps are shifted by −0.05 s.
- **Counted:** at least 95 % of the walk. Less is reported as a share and not ranked.
- **Not a held-out test for slam3d:** its settings grew on quad-easy, math-hard and stairs. The filter change of 26 December was decided on cloister and quad-medium, by rules written before.
- **No times here:** the runs shared the machine with others. In real time on a made-up slow board: [chapter 33, section 11](cookbook/33-slam-in-real-time.md) and [the case](cases/falling_behind.md).

## What ran

| system | code | settings |
|---|---|---|
| slam3d | this repository, `lidar3d_slam/cpp` | `lidar3d_slam/config/lidar_imu.conf` (with `pre.voxel=0.5`, `pre.scale_ref=0.3`) |
| vslam | this repository, `vslam/cpp` | defaults |
| FAST-LIO2 | [fastlio-dev](https://github.com/waxz/fastlio-dev) | `os0_128.yaml`; stairs: `blind` 1 m |
| FAST-LIVO2 `0d2c034` | [fastlivo2-dev](https://github.com/waxz/fastlivo2-dev) | `ncd_os0_128.yaml` |
| Voxel-SLAM `70fc8a2` | [voxelslam-dev](https://github.com/waxz/voxelslam-dev) | `newer_college.yaml`, `hilti.yaml`: the authors' values |
| ORB-SLAM3 | [orbslam3-dev](https://github.com/waxz/orbslam3-dev) | its TUM-VI example's |
| GLIM | [glim-dev](https://github.com/waxz/glim-dev) | stock |

```bash
lidar3d_slam/cpp/build/slam3d REC.bag --imu /os_cloud_node/imu --config lidar3d_slam/config/lidar_imu.conf --stamps st.txt --out odo.txt --out-opt opt.txt
vslam/cpp/build/vslam REC.bag --json REC.json --out run1
```
