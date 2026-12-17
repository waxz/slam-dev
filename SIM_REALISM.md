# Simulator realism against the MIT Stata Center data

Date: 2026-12-17. Real sequence: `2012-01-27-07-37-01.bag` (408 s; PR2 robot, Hokuyo UTM-30LX base laser), converted
by `stata_reader.py`. Simulated: rooms world, seed 100, L1 and L2 (`sim_generate.py`). Statistics from
`stata_realism.py`; checks from `stata_check.py`. Data: `/mnt/disk-1/datasets/stata/`.

## 1. The real data

| item | measured | how |
|---|---|---|
| scan rate | 20.0 Hz, stamp jitter 0.98 ms std, 3 gaps > 75 ms in 408 s | stamps |
| beams, field of view | 1040 beams, 260 deg (-130 to +130), 0.25 deg step; rear 100 deg blind | `LaserScan` |
| per-beam timing | 17.36 us per beam, so a scan sweeps in **18 ms** of the 50 ms period | `time_increment`; that the stamp marks the first beam is the ROS convention, **not yet verified** against the ground truth |
| range | median 2.0 m, p95 8.2 m, max 36.5 m; driver limit 60 m; 1 mm quantisation | all scans |
| range noise, by range (median per-beam spread, robust) | 4.4 mm below 2 m, 5.9 mm at 2-4 m, 8.2 mm at 4-8 m, 11.9 mm at 8-15 m, 14 mm at 15-30 m | 1 300 stationary scans |
| range noise, by incidence (below 8 m) | 4.4 mm at 0-30 deg, 5.4 at 30-60, 7.4 at 60-75, 9.9 at 75-90 deg | same |
| invalid returns | 1.8 % overall; 1-3 % at most angles, 4-5 % within 15 deg of straight ahead | all scans |
| outliers | isolated spikes 0.23 per 1 000 beams; mixed pixels at depth edges 6.8 per 1 000 beams (12 % of edges > 0.5 m) | second difference |
| laser mounting | 0.275 m ahead of the base frame | `/tf` |
| motion (teleoperated) | speed median 0.49 m/s (p95 0.74); yaw rate p95 0.43 rad/s; acceleration p95 0.38 m/s²; 13 stops of 1 s or more | ground truth |
| wheel odometry | distance scale -1.5 % (p90 of abs 2.9 %); heading drift -0.32 deg/m; -0.65 % of each turn | 5 s windows against ground truth |
| PR2 wheel+IMU EKF | same scale; heading drift -0.30 deg/m | same |
| IMU | 100 Hz; mounted upside down; gyro z bias -0.0025 rad/s (stable over 13 stops, spread 0.0003); gyro noise 0.0041 rad/s per sample; accelerometer noise 0.05-0.06 m/s² | stationary periods |
| ground truth | laser pose, floor-2 frame, for 0-112 s and 302-390 s. Stated 2-3 cm. Jitter around a 1 s smoothing: 3.5 mm RMS (p99 9 mm), heading 0.19 deg RMS (p99 0.66 deg). Time offset to odometry 0.00 / -0.01 s | `stata_check.py` |

The ground truth is good enough to evaluate drift and robustness: scans drawn at ground-truth poses give single crisp
walls, and its time base matches the odometry. It cannot rank methods below about 2-3 cm.

**Floor plan: not aligned yet.** `stata_floorplan.py` parses the MITquest XML. Room polygons give the walls;
`implicit` portals are open boundaries and are dropped; `explicit` portals are doors, cut as 0.9 m gaps. The
coordinates are in feet (a 320 x 310 unit floor with 15-unit offices). Automatic fitting failed for the floor 1, 2
and 3 plans: rotation search with FFT correlation, then ICP, both mirror orientations. Only 15-20 % of scan points
fell within 10 cm of a plan wall, and the corridor directions did not match. The likely cause is that a walls-only
plan matches poorly to cluttered office scans. A few hand-picked corresponding points (door corners, corridor ends)
would settle it. Until then, map scores on real data can use a reference map built from scans at ground-truth poses.

## 2. Simulator against the real data

| item | real (Stata) | simulator now | gap |
|---|---|---|---|
| field of view, beams | 260 deg, 1040 | 360 deg, 1440 | no blind sector |
| sweep per scan | 18 ms of 50 ms | 50 ms of 50 ms | beam timing model differs; front ends assume the simulator's |
| laser position | 0.275 m ahead of the base | at the base | no lever arm |
| range noise | 4-6 mm under 4 m, rising to 12-14 mm at 8-30 m, plus 2x at grazing incidence | 20 mm everywhere (L1), 50 mm (L2), 100 mm (L3) | L1 is 4x too noisy at short range; no range or incidence dependence |
| quantisation | 1 mm | none | small |
| spikes | 0.23 per 1 000 | 0 (L1), 7.8 (L2), more at L3 | L2/L3 have 30x too many random-range outliers |
| mixed pixels | 12 % of depth edges | only skew effects | missing |
| invalid returns | 1.8 %, structured (straight ahead, grazing, glass) | 1 % beyond 20 m (L1), 5-10 % random (L2/L3) | random dropout instead of structure |
| range distribution | median 2.0 m, p95 8.2 m | median 5.5 m, p95 15 m | rooms world is too open and too clean |
| stamp jitter, gaps | 1 ms std, rare gaps | none | missing |
| speed | 0.49 m/s median, varies, stops | constant 1.0 m/s | 2x too fast, no stops |
| yaw rate | p95 0.43 rad/s | up to 1.5 rad/s | turns 3x faster |
| acceleration | p95 0.38 m/s² | p95 1.7, p99 3.0 m/s² (no speed slew limit) | bang-bang |
| wheel odometry | scale -1.5 %, heading -0.32 deg/m | scale +0.24 %, heading -1.7 deg/m | heading drift 5x too large, scale 6x too small |
| gyro odometry | heading -0.30 deg/m (PR2 EKF) | +0.10 deg/m | 3x better than real |
| IMU rate | 100 Hz | 20 Hz (one sample per scan) | too slow |
| gyro bias / noise | -0.0025 rad/s / 0.0041 rad/s | +0.01 rad/s / 0.005 rad/s | bias 4x too large |
| ground truth | 2-3 cm, 3.5 mm jitter | exact | evaluation floor differs |

## 3. How to make the simulator realistic, in order of effect on SLAM

1. **Sensor profile from the real lidar.** Configurable field of view (260 deg) and beam count, sweep time separate
   from the scan period (18 ms of 50 ms), and the laser mounting offset (0.275 m). Write `beam_time` into
   `data.npz`, as the reader does. The front ends then have to use real beam timing, which they need for real data
   anyway.
2. **Range noise model from the measurement:** interpolate the measured tables above: about 4.4 mm below 2 m,
   rising to 12-14 mm at 8-30 m, and roughly doubling from normal to grazing incidence. Add 1 mm quantisation. No
   simple formula fits both ends: 4.4 mm + 0.7 mm/m x r matches within 1 mm up to 15 m but gives 20 mm at 22 m
   (14 mm measured). Keep the L1-L3 levels as a scale factor on this curve, not as a flat sigma.
3. **Structured invalid returns and outliers instead of uniform dropout:**
   - no return at grazing incidence above about 80 deg, and from surfaces tagged as glass or dark;
   - mixed pixels at depth edges: with probability about 0.12, return a range between the near and far surface;
   - isolated spikes at about 0.2 per 1 000 beams.
   The current L2/L3 random outliers (8-50 per 1 000) and 5-10 % random dropout are 30x and 3-5x the real rates.
   They are useful as stress tests, but should not be called realistic.
4. **Motion profile from teleoperation.** Speed 0.3-0.75 m/s with a slew limit about 0.4 m/s² (`SIM_ACC_V` exists
   but defaults to off), yaw rate up to about 0.5 rad/s, and stops of 1-20 s.
5. **Odometry error model fitted to the PR2.**
   - Symmetric wheel scale about -1.5 % (random per run, sigma about 1.5 %) and a small left/right difference for
     -0.3 deg/m. The current 1.01 / 0.995 asymmetry gives -1.7 deg/m.
   - IMU at 100 Hz with integration sub-steps, gyro bias about 0.0025 rad/s, noise 0.004 rad/s per sample, and the
     upside-down mounting rotation.
   - A gyro-fused odometry whose heading drift is about 0.3 deg/m, not 0.1.
6. **Environment.** Range median 2 m means narrow corridors and furniture. Add clutter (desks, chairs and their
   legs, open and closed doors, curved walls like Stata's). Best of all, use the Stata floor plan as a simulator world
   once it is aligned. The same building in simulation and reality allows a direct sim-to-real comparison.
7. **Timing:** stamp jitter about 1 ms, and occasional dropped scans.
8. **Evaluation:** report results on real data against the 2-3 cm ground-truth floor. On simulated data, optionally
   add ground-truth noise of the same size, so that numbers on both are comparable.

Items 1, 2, 4 and 5 are parameter changes in `sim_generate.py` (one `--profile stata` switch). Item 3 needs surface
tags per segment. Item 6 needs the floor plan aligned, or a new clutter generator.

## 4. Front-end consequences

- The C++ front end and the Cartographer driver assume beams spread over the whole period. Both must read
  `beam_time`. With an 18 ms sweep, deskew matters less per scan, but a wrong timing model would deskew in the
  wrong direction.
- The lever arm (0.275 m) makes the laser move sideways when the robot turns in place. A lateral odometry sigma of
  2 mm on the laser pose (`--sig-lat`) is wrong for an offset laser: either transform the prior to the base frame or
  loosen it.
- Odometry is 5-15x worse than in the simulator (3.4 m and -8 deg after 112 s), so the robust prior and the
  degeneracy gate matter more here.
