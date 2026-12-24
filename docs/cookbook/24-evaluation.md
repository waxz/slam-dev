# 24. Evaluation: how not to fool yourself

*Level: all. Needs: chapter 5. Code: `umeyama` in `lie.py`, `score` in `ch10_slam2d.py`, `lio/tools/ate.py`.*

## Two numbers

**ATE, absolute trajectory error.** Align the estimate to the truth with the best rigid motion, then the RMS of position differences. Global consistency.

$$\mathrm{ATE}=\sqrt{\tfrac1N\sum_i\|p_i-(Rq_i+t)\|^2}$$

**RPE / RTE, relative error.** Compare motions over a fixed time or distance. Drift.

$$E_i=(G_i^{-1}G_{i+\Delta})^{-1}(T_i^{-1}T_{i+\Delta})$$

What they hide:
- ATE depends on *when* an error happens. One wrong degree on a straight kilometre costs 0.01 m if it comes near either end, because the alignment turns it away, and 1.26 m in the middle (`ch29_metrics.py`). A path that returns home looks good by luck.
- RPE over one frame mostly measures the noise of the *reference*. Use windows of seconds or metres.
- **RPE rotates errors by the reference's orientation.** If that is noisy or tilted, the number is about the reference (chapter 25).
- Horizontal and vertical errors can differ by an order of magnitude in lidar work. Report both.
- **Part of every error is not the system's.** What all systems share comes from the reference or the sensor: 6.9 of our 7.0 cm on quad-easy (chapter 27).
- Equal ATE, different maps: double walls do not show. Look at the map, or measure distances between mutual nearest points at revisits.

## Ten questions before you compare two numbers
1. **Alignment:** 6 DoF or 7 (scale free)? Monocular results use 7. A robot needs metres.
2. **Which poses:** all frames or keyframes only? Fast, blurred frames are often the missing ones.
3. **Causal?** The pose at the moment, or after all later corrections? DROID-SLAM online 0.186 m, final 0.022.
4. **Odometry or with loops?** LIO-SAM's Table II: 0.04 m with GPS and loops, 36 m without.
5. **Statistic:** mean, median, best of five, one run?
6. **Coverage:** how much of the path was tracked? Averages over survivors reward giving up.
7. **Tuned on what?** Per sequence, per dataset, or once?
8. **Who ran the baseline?** Numbers for the *same* method on the *same* sequence: NICE-SLAM on fr2/xyz is 1.8, 6.19 or 31.73 cm in three papers.
9. **Hardware, frame skip, resolution.**
10. **How good is the reference?** Below its accuracy, ranking is noise.

## Noise of the method itself
Run it five times. GLIM on math-hard: 0.048–0.064 m, one configuration. If your method is deterministic, change something that should not matter (range limit ±0.3 m) and look at the spread. A gain inside the spread is not a gain.

We once recommended a map resolution from single runs. Five jittered runs per setting showed ranges as wide as 0.09 to 1.19 m that overlapped. The search for *why* they scattered found two real errors in the program. *Scatter is information.*

## Held-out data
Tuning on the test set is the norm in this field, often without intention. Split: develop on some, choose on others, report on data used once. Our own test: settings from three recordings, then frozen (binary, configuration and written plan, before the download), then two new ones.

| | quad-medium | quad-hard |
|---|---|---|
| ours, frozen | 0.062 m | 0.050 m |
| FAST-LIO2, published | 0.059 | 0.050 |
| GLIM with global mapping, published | 0.059 | 0.043 |

It held, but note: same courtyard, so *new motion, not a new place*.

## Classic datasets

| | sensors | good for | beware |
|---|---|---|---|
| Freiburg / MIT 2-D logs | wheels, 2-D laser | first SLAM | clocks; relations as truth |
| KITTI | car: lidar, stereo | driving | clouds already deskewed; saturated (0.50–0.53 %) |
| EuRoC | drone: stereo, IMU | visual-inertial | small rooms |
| TUM RGB-D | hand: depth camera | indoor, loops | which subset? |
| Newer College 2021 | hand: OS0-128, IMU, 4 cameras | lidar, stairs, shaking | orientation of the reference; one reference 50 ms early |
| NTU VIRAL, Hilti, MulRan, GrandTour | drones, construction sites, cities, legged robots | generalisation | extrinsics |
| TartanAir, Replica | simulated | training, stress | perfect data flatter |

## Minimum report
Sensors; alignment; poses scored; causal or final; runs and spread; coverage and failures; what was tuned on what; time and hardware; error by axis; a picture of the map.

## Exercises
1. Build a trajectory with a tiny ATE and a terrible map.
2. Write a permutation test: are five runs of A better than five of B?
3. Score any trajectory after rotating the reference's body frame by 0.5°. Which metric moves?

## Mirror
| | |
|---|---|
| project code | `lio/tools/{ate,l3d_eval,eval_ref,l3d_grid}.py`; `docs/benchmark.md`; `docs/research_workflow.md` |
| experiments | held-out test in `lidar3d_slam/README.md` |
| rule | no result enters a table without its spread |
