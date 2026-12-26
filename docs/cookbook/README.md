# The SLAM cookbook

From "what is a pose?" to open research problems, in 33 chapters: lidar and camera, mathematics, running code, and real failures.

**How it differs from a textbook**
- **Everything runs.** Each result quoted from the book's own code is printed by a program in [`code/`](code/), using only NumPy, SciPy and Matplotlib.
- **Real data.** A complete 2-D SLAM (200 lines) maps the Intel lab to 1.8 cm. A 3-D lidar-inertial odometry (170 lines) follows a person up a staircase to 7 cm.
- **Papers against code.** For the well-known systems we read both, and list where they differ.
- **Failures.** [Chapter 25](25-case-studies.md): twenty-eight of ours, with what we wrongly believed first.

## The book and the project mirror each other

```
        theory, guidance                       experiments, benchmarks
   docs/cookbook/ ─────────────────────►  slam-dev code, web UI, recordings
      ▲                                                 │
      └────────── results correct the text ◄────────────┘
```

Every chapter ends with a **Mirror** table: the project code that implements it, the experiment that tests it, and what the result changed. Rules in [MIRROR.md](MIRROR.md).

## Chapters

| | | level |
|---|---|---|
| **I** | **Foundations** | |
| 1 | [What SLAM is](01-what-is-slam.md) | beginner |
| 2 | [Frames and poses](02-frames-and-poses.md) | beginner |
| 3 | [Uncertainty and filters](03-probability-and-filters.md) | beginner + |
| 4 | [Least squares](04-least-squares.md) | intermediate |
| 5 | [SO(3) and SE(3)](05-lie-groups.md) | intermediate |
| 6 | [EKF-SLAM and consistency](06-ekf-slam.md) | intermediate + |
| **II** | **A working system** | |
| 7 | [Scan matching](07-scan-matching.md) | intermediate |
| 8 | [Sensors and clocks](08-sensors.md) | beginner + |
| 9 | [Pose graphs and factor graphs](09-pose-graphs.md) | intermediate + |
| 10 | [A complete 2-D SLAM](10-2d-slam.md) | intermediate |
| **III** | **Lidar in 3-D** | |
| 11 | [Lidar odometry](11-lidar-odometry.md) | advanced |
| 12 | [IMU: error states, preintegration](12-imu.md) | advanced |
| 13 | [Lidar-inertial odometry](13-lidar-inertial.md) | advanced |
| 14 | [Loop closure, global mapping](14-loops-and-global-maps.md) | advanced |
| **IV** | **Cameras** | |
| 15 | [Camera geometry](15-camera-geometry.md) | intermediate |
| 16 | [Visual odometry, bundle adjustment](16-visual-odometry-and-ba.md) | advanced |
| 17 | [Direct methods](17-direct-methods.md) | advanced |
| 18 | [Feature-based SLAM](18-feature-slam.md) | advanced |
| 19 | [Visual-inertial odometry](19-visual-inertial.md) | advanced + |
| 20 | [Learned SLAM](20-learned-slam.md) | PhD |
| 21 | [Neural and Gaussian maps](21-neural-and-gaussian-maps.md) | PhD |
| **V** | **Research** | |
| 22 | [Robust and certifiable estimation](22-robust-and-certifiable.md) | PhD |
| 23 | [Observability and degeneracy](23-observability-and-degeneracy.md) | PhD |
| 24 | [Evaluation](24-evaluation.md) | all |
| 25 | [Case studies](25-case-studies.md) | all |
| 26 | [Doing research](26-research.md) | PhD |
| 27 | [Diagnosing a gap to the baseline](27-diagnosing-a-gap.md) | PhD |
| 28 | [Anatomy of the frameworks](28-anatomy-of-the-frameworks.md) | advanced |
| 29 | [Benchmarks, datasets, challenges](29-benchmarks-and-datasets.md) | all |
| 30 | [Troubleshooting: the complete guide](30-troubleshooting.md) | all |
| 31 | [Visual SLAM in practice](31-visual-slam-in-practice.md) | advanced |
| 32 | [Camera calibration](32-camera-calibration.md) | advanced |
| 33 | [SLAM in real time](33-slam-in-real-time.md) | advanced |
| | [Reading list and what was read](READING.md) | |

## Paths
- **One weekend:** 1, 2, 3 (first half), 10. Run the 2-D SLAM.
- **I build a robot with a lidar:** 1–5, 7–9, 11–14, 24, 25, 28.
- **I use cameras:** 1–5, 9, 12, 15–19, 32, 31, 24.
- **I write or choose a SLAM system:** 8, 28, 29, 24.
- **It must run on the robot, in time:** 33, 28, 30.
- **I want a map that looks like the place:** 15, 16, 21, then 33.
- **It does not work:** 30, then 8, 25.
- **My system is a little worse than another:** 24, 29, 27.
- **I start a PhD:** all, then 26, then break something.

## Run the code

```bash
cd docs/cookbook/code
python run_all.py                                  # the self-contained demos, about a minute; each checks itself
python ch10_slam2d.py DATA/intel --fig intel.png   # real robot, 2-D
python ch13_lio3d.py REC.lid --gt GT.csv --adaptive 1500   # real handheld lidar + IMU, 3-D (minutes)
python ch31_stereo_vo.py REC.cam --calib camchain-imucam.yaml --gyro --gt GT.csv   # real handheld stereo pair (minutes; OpenCV)
```

The three real-data programs need recordings: the 2-D logs come from `scripts/freiburg_reader.py`, 3-D recordings from `lio/tools/lid.py convert BAG OUT.lid`, camera recordings from `tools/make_cam.py` of [orbslam3-dev](https://github.com/waxz/orbslam3-dev).

## Notation

| | |
|---|---|
| $T_{AB}$ | pose of frame $B$ in $A$; takes points from $B$ to $A$ |
| $R,t$ | rotation, translation |
| $\xi=(\rho,\phi)$ | small motion: translation part, rotation part; perturbations on the **right**, $T\,\mathrm{Exp}(\xi)$ |
| $v^\wedge$ | cross-product matrix: $v^\wedge w=v\times w$ |
| $\Sigma$, $\Lambda=\Sigma^{-1}$ | covariance, information |
| $\|r\|^2_\Sigma$ | $r^\top\Sigma^{-1}r$ |
| $H$ | $J^\top J$, information of the unknowns |
| $\pi$ | camera projection |

## How far to trust it
- Numbers "from the demo" were printed by the code in this folder. Numbers with a table reference were read in the paper. Numbers of our systems link to a report.
- "Paper against code" remarks come from *reading* the source at a fixed commit ([READING.md](READING.md)). We did not run those programs to measure the effects. A few of the most striking were checked twice.
- Some details are marked as not checked. If you find an error, that is feedback: see [MIRROR.md](MIRROR.md).

Text and code: MIT, as slam-dev. All code here was written for the book; nothing is copied from the GPL or non-commercial projects it discusses.
