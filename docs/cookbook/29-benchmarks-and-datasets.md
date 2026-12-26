# 29. Benchmarks, datasets, challenges

*Level: all. Needs: chapter 24. Code: `code/ch29_metrics.py`. Web pages read on 24 December 2026; ranks and rules change, so check before you rely on them.*

A dataset gives you recordings. A **benchmark** adds a truth, a metric and rules. A **challenge** adds a deadline and rivals. This chapter says which exist, how to enter, and what a rank is worth.

## 1. The metrics, and why each has its own winner

**KITTI odometry.** For every tenth frame $i$ and every length $L\in\{100,200,\dots,800\}$ m, let $j$ be the frame $L$ metres further along the true path:

$$E_{i,L}=(\hat T_i^{-1}\hat T_j)^{-1}\,(T_i^{-1}T_j),\qquad t_{rel}=\operatorname{mean}\frac{\|\operatorname{trans}E_{i,L}\|}{L},\qquad r_{rel}=\operatorname{mean}\frac{\angle E_{i,L}}{L}$$

$\hat T$ is the estimate, $T$ the truth. Read 0.6 % as "6 m after a kilometre". No alignment is needed. Loop closure helps little: the longest piece is 800 m.

**ATE and RPE:** chapter 24. **Area under the curve (ETH3D):** for each error limit up to 8 cm, count the runs below it; a failure costs a little everywhere instead of ruining a mean. **Points (Hilti 2022, 2023):** for each surveyed point, 10 points below 1 cm, 6 below 3 cm, 3 below 6 cm, 1 below 10 cm (2022).
**Exponential (Hilti 2026):** $100\,e^{-0.4605\,e}$ with $e$ in metres.

Three simulated systems on 3 km round a block:

| | ATE (m) | RPE, 1 frame (m) | KITTI (%) |
|---|---|---|---|
| very smooth, slowly turns away | 6.66 | **0.004** | 0.75 |
| never drifts, jitters by 10 cm | **0.17** | 0.241 | **0.11** |
| an ordinary odometry | 1.53 | 0.034 | 0.29 |

A controller wants the first system, a map the second. *Choose the metric from the use, before you see the numbers.*

The shape of a score matters as much. An error of 10 cm earns nothing in Hilti 2022 and 95.5 of 100 in Hilti 2026: one contest for surveyors, one for not getting lost.

## 2. Is the truth hidden? The first question about a leaderboard

| benchmark | sensors | truth hidden? | limits | metric |
|---|---|---|---|---|
| [KITTI odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php) | car: stereo, 64-beam lidar | **yes** (11–21) | 3 per month, paper needed | KITTI |
| [KITTI-360](https://www.cvlibs.net/datasets/kitti-360/) trajectory | + fisheye | **yes** | login needed to read | APE, RPE; 4 entries only |
| [ETH3D SLAM](https://www.eth3d.net/slam_benchmark) | hand: RGB-D, stereo, IMU | **yes** (35 sets) | – | area under the curve |
| [LaMAria](https://lamaria.ethz.ch/leaderboard) | glasses: 2 cameras, IMU | **yes** (63) | one test per 24 h | score at surveyed points |
| [Boreas](https://www.boreas.utias.utoronto.ca/) | car: lidar, radar, camera; snow | **yes** (13) | submit once | KITTI |
| COMFORT on [GrandTour](https://grand-tour.leggedrobotics.com/) | legged: everything | **yes** (6) | real time only; closed 30 Oct 2026 | mean ATE |
| [Hilti-Trimble 2026](https://hilti-trimble-challenge.com/) | 360° camera, IMU, floor plans | no, public since June 2026 | ranking closed, uploads open | exponential |
| Boreas-RT | + Doppler lidar | no, by design | honour rule | KITTI |
| Hilti 2021–2023, ICCV 2023 (SubT-MRS) | lidar, cameras, IMU | no longer | closed | points; mean of 1/ATE |

With public truth a board is an honour system. Treat only results from *before* the release as blind.

Everything else (EuRoC, TUM RGB-D, TUM-VI, Newer College, NTU VIRAL ...) has no referee at all: "state of the art" there is whatever papers print.

## 3. KITTI, the famous one
22 drives in Karlsruhe, 2012. Drives 00–10 come with truth (GPS/IMU, stated better than 10 cm), 11–21 without.

| rank | method | sensor | $t_{rel}$ | year |
|---|---|---|---|---|
| 1 | SOFT2 | stereo | 0.53 % | 2022 |
| 2 | V-LOAM | camera + lidar | 0.54 % | 2015 |
| 3 | LOAM | lidar | 0.55 % | 2014 |
| 6 | CT-ICP2 | lidar | 0.58 % | 2022 |
| 9 | GLIM | lidar | 0.59 % | 2021 |
| 15 | KISS-ICP | lidar | 0.61 % | 2023 |

Read it with five facts in mind:
1. **Fifteen ranks within 0.08 points.** A 2014 method is third. We found no proof that these gaps are below the truth's own error, but they are no evidence of progress either.
2. **The clouds are already deskewed**, with the same GPS/IMU that made the truth. KITTI odometry cannot test deskewing. Use KITTI *raw*, KITTI-360 or a handheld set.
3. **Known errors:** more than 5 m of GPS error at the start of drive 08; a vertical angle error of the lidar of about 0.2° that several methods correct in the loader and others do not know about. Better camera calibration alone brought SOFT2 to the top.
4. **A smooth car on good roads.** Nothing here predicts behaviour on a staircase.
5. Numbers from before October 2013 used pieces of 5–400 m: not comparable.

*Still good for:* comparison with fourteen years of papers, and finding blunders.

**To enter:** one parameter set for all drives, no manual step; develop on 00–10; a real paper is required, and submission rights are granted by hand. Files `11.txt` to `21.txt`, one row of 12 numbers per frame: the 3×4 pose of the *left camera* in the first camera frame. A lidar method converts with the calibration
$T_{cam\leftarrow velo}$:

$$T^{cam}=T_{cam\leftarrow velo}\;T^{velo}\;T_{cam\leftarrow velo}^{-1}$$

(Forgetting this is the classic first mistake: a perfect path, turned by 90°.) Boreas wants the *inverse* poses, world to robot. Read the format twice.

## 4. Challenges, and what the winners teach
- **Hilti 2022:** the winner (CSIRO's Wildcat, 563.8 of 800) used offline global optimisation with future data. Best camera-only entry: 32.5. For surveying, lidar was another league.
- **Hilti 2023:** the runner-up had a *smaller* RMSE than the winner, 0.012 against 0.033 m, but covered 82 % of the points against 100 %. RMSE counts only what you hand in. The four best lidar systems were all non-causal.
- **Hilti-Trimble 2026:** a consumer 360° camera with its IMU. 62 teams; the best five averaged 0.09–0.22 m. Below 99 % coverage a run scores 0.
- **ICCV 2023, SubT-MRS:** smoke, dark, tunnels. Its ranking averages 1/ATE, so one brilliant easy sequence can beat steady work.
- **GrandTour / COMFORT 2026:** the only one here that forbids post-processing. A missing mission costs 9999 m.
- **LaMAria:** 22 hours of walking with glasses; the best blind test for camera + IMU today.

## 5. Datasets by question

| your question | first choice | second | not |
|---|---|---|---|
| Compare with driving papers | KITTI odometry | KITTI-360 | nuScenes (short clips) |
| Does my deskewing work? | [Newer College](https://ori-drs.github.io/newer-college-dataset/), [MCD](https://mcdviral.github.io/) | KITTI raw | KITTI odometry |
| Handheld lidar + IMU | Newer College 2021, Hilti 2022 | [Oxford Spires](https://dynamic.robots.ox.ac.uk/datasets/oxford-spires/) | KITTI |
| Below a centimetre | Hilti 2022, 2023 | RTK-SLAM | SubT-MRS (truth ±10 cm) |
| Smoke, dark, tunnels | [SubT-MRS](https://superodometry.com/datasets) | GrandTour, M3DGR | EuRoC |
| Legged robot | GrandTour | FusionPortable V2 | cars |
| Drone with lidar | [NTU VIRAL](https://ntu-aris.github.io/ntu_viral_dataset/) | MARS-LVIG | |
| Camera + IMU, indoors | [EuRoC](https://projects.asl.ethz.ch/datasets/euroc-mav/), [TUM-VI](https://cvg.cit.tum.de/data/datasets/visual-inertial-dataset) *room* | ETH3D | ScanNet |
| Depth camera | [TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset) | ETH3D | |
| Direct methods | TUM monoVO | TUM-VI | |
| Seasons, years | [NCLT](http://robots.engin.umich.edu/nclt/), Boreas | OpenLORIS (indoors) | |
| Several lidar types | HeLiPR | MulRan | |
| 2-D laser | Freiburg relations | MIT Stata Center | Deutsches Museum (no truth) |
| Training a network | TartanAir V1, V2 | | testing on the same |

**Before downloading:**
- *Size.* One Newer College recording here: up to 16 GB. Whole sets: GrandTour 2.1 TB, M2DGR 1.2 TB, LaMAria 0.9 TB raw.
- *Licence.* Most are non-commercial (KITTI-360, Hilti, Newer College, NTU VIRAL). Freer: TUM, TartanAir, SubT-MRS, Boreas, LaMAria (CC BY), GrandTour (CC BY-SA).
- *Who made the truth?* Lidar registration (Newer College, Oxford Spires, Hilti 2026) is fine to judge cameras and weak for the last centimetre of a lidar method.
- *Which point does it describe?* On NTU VIRAL the prism sits 0.4 m from the IMU.
- *Does it last?* The Freiburg server for the 2-D relations did not answer on the day we looked; an archive copy did. Keep your own copy, with checksums.

## 6. Twelve ways a ranking misleads
1. Differences smaller than the truth's error, or than the method's own scatter.
2. Input that somebody already corrected.
3. Parameters per sequence.
4. Offline smoothing compared with online odometry.
5. Low error on the 80 % that was tracked.
6. The shape of the score.
7. Truth that leaked.
8. Many submissions: a slow way of tuning on the test set. (Hilti 2026: over 1 800 uploads.)
9. Entries without a paper or code: 82 of KITTI's 132 link no code.
10. Alignment: it can hide most of an absolute error (a 2026 study with a total station: up to 76 %).
11. Truth made by a relative of the method.
12. A sensor used for the truth *and* as input.

## 7. An honest protocol
- [ ] Question first, then metric, then dataset.
- [ ] One parameter set. Sequences split: develop, choose, **test once**.
- [ ] Baselines run by you, with their published configuration; if you miss their number, say so.
- [ ] Five runs, or small input changes. Report the spread.
- [ ] Every sequence, failures included, with coverage.
- [ ] Causal or not; deskewed or raw; alignment; which body point; computer.
- [ ] Reference: how made, how good, checked by you (chapter 27, step 1).
- [ ] The command and the configuration, so that others can repeat it.

**Tools:** [evo](https://github.com/MichaelGrupp/evo) (metrics and plots; KITTI, TUM, EuRoC, bags), [evalio](https://github.com/contagon/evalio) (lidar-inertial systems on many datasets), [VSLAM-LAB](https://github.com/VSLAM-LAB/VSLAM-LAB) (the same for cameras), the KITTI devkit. Test any tool on a trajectory with a known error first.

## 8. Where this project stands
We have used the Freiburg logs (2-D), OpenLORIS, and Newer College 2021: six recordings, one campus, one lidar type, one kind of motion. We have never entered a hidden-truth benchmark.

**Our own benchmark** ([full tables](https://github.com/waxz/slam-dev/blob/main/docs/benchmark_3d.md)): eight systems, one scoring function, medians of three runs, position error in cm:

| | quad-easy | quad-medium | quad-hard | math-hard | cloister | stairs |
|---|---|---|---|---|---|---|
| lidar + IMU: ours, with back end | 6.9 | 5.8 | 5.1 | 5.0 | **5.0** | 6.2 |
| lidar + IMU: the best other | **6.8** | **5.6** | **4.6** | 5.6 | 6.0 | **4.8** |
| stereo + IMU: ours | **9.0** | **10.9** | **11.5** | **46** | **6.9** | 8.0 |
| stereo + IMU: ORB-SLAM3, better variant | 17 | 32 | 29 | 92 | 13 | 8 (2 of 3 crashed) |
| lidar + camera + IMU: FAST-LIVO2 | 7.1 | 6.0 | 4.7 | 5.6 | 5.7 | 4.8 |

What making it taught us, beyond the numbers:
- *No lidar system wins everywhere.* Whoever shows one recording can show any winner.
- *Broken runs score.* A crash left half a line, and the half line was scored (chapter 25, case 26). Demand that a run ends, and say what share of the way it covers.
- *A setting can be ignored in silence:* one system's own file for this very dataset has section names that its program no longer reads.
- *Repeat runs:* some programs repeat to the last digit, others differ by centimetres. Three runs, median and range.
- *Accuracy and time are two benchmarks.* The second is in chapter 33, section 11, with its own rules.

So the claim is "level with the good ones *on this set*", not more.

Suggested order, by what each would teach (downloads need the owner's agreement: the disk is nearly full):
1. **Newer College cloister:** the same sensor in an unseen place. 16 GB. *Used since 25 December 2026, for cameras and lidar.*
2. **NTU VIRAL,** one flight: another lidar (16 beams), a drone, a truth not made by lidar. 4–9 GB.
3. **Hilti 2022,** one bag: surveyed points at the millimetre level. From 6 GB.
4. **GrandTour,** one mission: legs. The robot we also simulate.
5. **Boreas:** the only open blind test for lidar. Submit once, when frozen.

## Exercises
1. In `ch29_metrics.py`, build a system that wins KITTI % and loses ATE.
2. Put one wrong degree at 10, 500 and 990 m of a straight kilometre. Predict the ATE, then run it. (Chapter 24 had this wrong until this program was written.)
3. Take a table from a recent paper. Which of the twelve points can you *not* decide from the text?

## Mirror
| | |
|---|---|
| project code | `lio/tools/ate.py`, `lio/tools/eval_ref.py`, `lio/tools/l3d_eval.py`; `docs/benchmark.md` for 2-D |
| experiments | eight systems on six recordings: `docs/benchmark_3d.md`; against published numbers: `lidar3d_slam/README.md` |
| what it changed | the rule in chapter 24 about early and late errors; the next recordings are chosen by what they test |
| missing | the KITTI metric in the project's tools; any hidden-truth result |
