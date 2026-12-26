# slam-dev

Lidar and visual SLAM in C++ without ROS, and its evaluation:

- **2-D** (`cpp_frontend/`): a continuous-time scan-to-map front end with a keyframe / submap pose graph, scored on the
  Freiburg benchmark logs, with Cartographer and GMapping as baselines;
- **3-D** (`lidar3d_slam/`): modular lidar-inertial odometry with a pose graph, scored on Newer College ([its README](lidar3d_slam/README.md));
- **visual** (`vslam/`): stereo-inertial SLAM with loops in C++, calibration, recordings, live front ends in the web UI, ORB-SLAM3 as the baseline ([plan](docs/plan_visual_slam.md));
- a **web UI** ([viser-webui](https://github.com/waxz/viser-webui)) that starts, replays and inspects the runs.

**Start here:** [install](#install) · [web UI](#web-ui) · [2-D SLAM](#2-d-slam-from-the-command-line) · [3-D SLAM](#3-d-slam-from-the-command-line) · [visual SLAM](#visual-slam-from-the-command-line) · [benchmarks](#benchmark-3-d-visual-and-lidar-visual-slam)

> **The guide to this project is [the SLAM cookbook](https://waxz.github.io/slam-dev/cookbook/)** ([source](docs/cookbook/README.md)): theory from beginner to PhD, running code and our case studies. The code here is its experiment;
> results go back into its chapters ([how](docs/cookbook/MIRROR.md)).

## Install

Needs Linux, a C++17 compiler, CMake, Eigen 3 and [uv](https://docs.astral.sh/uv/). The repositories sit next to each other; the 2-D
build needs the `fastmq` checkout.

```bash
git clone https://github.com/waxz/slam-dev
git clone https://github.com/waxz/fastmq
git clone https://github.com/waxz/viser-webui
cd slam-dev

cmake -S cpp_frontend -B cpp_frontend/build -DCMAKE_BUILD_TYPE=Release && cmake --build cpp_frontend/build -j            # 2-D SLAM
cmake -S lidar3d_slam/cpp -B lidar3d_slam/cpp/build -DCMAKE_BUILD_TYPE=Release && cmake --build lidar3d_slam/cpp/build -j # 3-D SLAM
cmake -S lio -B lio/build && cmake --build lio/build -j                                                                  # 3-D replay

uv venv && uv pip install -r requirements.txt rosbags small_gicp ../fastmq -e ../viser-webui
```

All commands below run in `slam-dev/`.

## Web UI

```bash
.venv/bin/python ../viser-webui/examples/slam_viewer/app.py --port 8097 --slam-viewer slam_viewer \
    --runs runs --records records --maps maps --lio-data lio_data \
    --lio-python .venv/bin/python --loc-python .venv/bin/python
```

Open <http://127.0.0.1:8097>. The four folders are where runs, exported records, maps and 3-D recordings live (their defaults are
this project's workstation paths). `--host 0.0.0.0` opens it to the network: anyone who can reach the page can start runs.

- **2-D: the Run tab.** Choose a dataset and start `ours`, or `cartographer` with [cartographer-dev](https://github.com/waxz/cartographer-dev) built next to
  this repository (or `CARTO_DEV=<path>`). Datasets are found under `/mnt/disk-1/datasets`; add your own scan file with
  `--input name=/path/scans_odom_imu_bt.bin`.
- **3-D: the LIO tab.** Put recordings (`.lid`) or ROS 1 / ROS 2 bags under `--lio-data`, choose one, choose a front end and press Play. The
  map, the trajectory and the per-scan diagnostics appear live; a ground truth file (`.csv`) under the same folder scores the run.

  | front end | needs |
  |---|---|
  | **slam3d (ours)**, odometry alone or with its back end | nothing more: built by the install step above |
  | FAST-LIO2 | [fastlio-dev](https://github.com/waxz/fastlio-dev) built as its README says, `--lio-ref ../fastlio-dev` |
  | GLIM, odometry alone or with its back end | [glim-dev](https://github.com/waxz/glim-dev) built as its README says, `--glim-ref ../glim-dev` |

  On Newer College's stairs the default configurations of FAST-LIO2 and GLIM drift away; there use `os0_128_blind1.yaml` (0.42 m) and
  `gpu_adaptive` (about 0.2 m). slam3d's default scores 0.06 m there (it was developed on that recording).

- **Visual SLAM: the Visual tab.** Put camera recordings (`NAME.cam` with `NAME.json`, [vslam/README.md](vslam/README.md)) under `--cam-data`, choose one, a front end and press Play: the image with its tracked points, the map, the path and its error appear live.
  Front ends: our stereo-inertial SLAM in C++ (`vslam/cpp`, cmake), the cookbook's short one (needs a Python with OpenCV, scipy and pyyaml: `--vslam-python`) and ORB-SLAM3 ([orbslam3-dev](https://github.com/waxz/orbslam3-dev), `--orbslam3 ../orbslam3-dev`).

`python slam_viewer/server.py --port 8095 --runs runs` starts the older 2-D viewer, which needs no viser.

## 2-D SLAM from the command line

```bash
# a CARMEN log (intel.clf, from the Freiburg SLAM benchmark) -> data.npz and the SLAM input scans_odom_imu_bt.bin
.venv/bin/python scripts/freiburg_reader.py intel.clf data/intel --relations intel.relations
.venv/bin/python -c "import sys; sys.path.insert(0, 'cpp_frontend'); import run_cpp; run_cpp.export(__import__('pathlib').Path('data/intel'))"

cpp_frontend/build/ct_frontend data/intel/scans_odom_imu_bt.bin intel.tum --slam \
    --lc-adaptive --lc-degenerate --lc-free-side \
    --odom-tau 0.06 --rot-search 1 --rescue 3 --odom-stall 2 --kp g_sig_turn=0.03

# the benchmark score. intel's clock is rebuilt, so it has its own relations file; the other logs use <log>.relations
.venv/bin/python scripts/eval_relations.py data/intel/relations intel.tum:ours
```

Every option is described in [docs/options.md](docs/options.md). The simulator scripts and some tests also need an ir-sim checkout
(`IRSIM_ROOT`, default `../ir-sim`).

## 3-D SLAM from the command line

`slam3d` reads a ROS 1 bag or a `.lid` recording directly. `lidar_imu.conf` holds the settings for a lidar with an IMU; without it the
built-in defaults expect wheel odometry and lose track.

```bash
export OMP_WAIT_POLICY=passive     # idle threads must not take the cores from the bag reader
lidar3d_slam/cpp/build/slam3d stairs.bag --config lidar3d_slam/config/lidar_imu.conf \
    --out poses.txt --out-opt poses_opt.txt --map map.xyz
```

- `poses.txt`: the front end's pose of each sweep, one row-major 4x4 matrix per line; `poses_opt.txt`: after the pose graph.
- A split bag: `a.bag,b.bag`. A bag with several IMUs: `--imu TOPIC`. A ROS 2 bag:
  `.venv/bin/python lio/tools/lid.py stream BAG | slam3d - ...`, or convert it once with `lid.py convert BAG out.lid`.
- `--map-odom FILE`: the back end's correction, whenever it changes. `poses.txt` is the odometry: loops never move it.
- `--set key=value` after `--config` changes one setting.
- With a ground truth, `lio/tools/l3d_eval.py REC GT --slam3d lidar3d_slam/cpp/build/slam3d --config lidar3d_slam/config/lidar_imu.conf
  --stamp-shift 0.05 --out DIR` runs and scores it (a bag also needs `--extrinsics JSON`). Newer College stairs: 0.060 m front end, 0.062 m with
  the pose graph (medians of three; this recording varies by a centimetre or two).
- A bag is read as if its IMU and lidar axes were parallel; a `.lid` recording carries the rotation between them.
- `slam3d_fastmq` is the same SLAM on live topics; it is what the web UI runs.

## Visual SLAM from the command line

`vslam` needs a stereo pair, an IMU and their calibration ([formats and calibration](vslam/README.md)), and OpenCV 4 to build.

```bash
cmake -S vslam/cpp -B vslam/cpp/build && cmake --build vslam/cpp/build -j
vslam/cpp/build/vslam REC.bag --json REC.json --out run1      # run1.live.txt: poses as they were known; run1.final.txt: after all corrections
                                                              # run1.odom.txt: smooth, per IMU sample, for a controller; run1.map_odom.txt: its frame in the map
```

## Benchmark: 3-D, visual and lidar-visual SLAM

Six recordings of Newer College 2021 (handheld lidar, stereo cameras, IMU; 57 to 429 m), all systems scored by the same function against the dataset's ground truth. Position error (ATE) in **cm**, median of three runs; bold: the lowest.
Spread, settings, commits and what the numbers do *not* show: **[docs/benchmark_3d.md](docs/benchmark_3d.md)**.

**Lidar + IMU**

| | quad-easy | quad-medium | quad-hard | math-hard | cloister | stairs |
|---|---:|---:|---:|---:|---:|---:|
| **slam3d (ours)** | 6.90 | 5.95 | 5.17 | **4.96** | 5.22 | 6.01 |
| **slam3d + back end** | 6.91 | 5.84 | 5.06 | 4.98 | **4.96** | 6.20 |
| FAST-LIO2 | 6.79 | 5.62 ¹ | 7.76 ¹ | 5.55 | – | 42.7 |
| FAST-LIVO2, camera off ¹ | 7.05 | 6.02 ² | 4.63 | 6.16 | 6.03 | **4.78** |
| Voxel-SLAM, Hilti settings, live | 6.90 | 5.71 | **4.55** | late start ³ | 5.97 | 6.79 |
| Voxel-SLAM, Newer College settings, final | **6.78** | **5.59** | 4.86 | late start ³ | 6.23 | failed |

**Stereo cameras + IMU** (final path, after loops and global adjustment)

| | quad-easy | quad-medium | quad-hard | math-hard | cloister (held out) | stairs |
|---|---:|---:|---:|---:|---:|---:|
| **vslam (ours)** | **8.0** | **11.0** | **12.0** | **49** | **7.1** | 8.6 |
| ORB-SLAM3 stereo + IMU | 17 | 32 | 47 | 92 | 13 | 8 (2 of 3 crashed) |
| ORB-SLAM3 stereo | 21 | 86 | 29 | lost | 123 | lost |

**Lidar + camera + IMU**

| | quad-easy | quad-medium | quad-hard | math-hard | cloister | stairs |
|---|---:|---:|---:|---:|---:|---:|
| FAST-LIVO2 | 7.06 | 6.02 ² | 4.65 | 5.62 | 5.72 | 4.80 |
| change by its camera | 0 | 0 | 0 | −0.54 | −0.31 | 0 |
| ours | *planned* ([L3](docs/plan_visual_slam.md)) | | | | | |

¹ One run. ² Aborts 6 s before the end; 97 % scored. ³ Covers 88 % (Newer College) or 57 % (Hilti) of the walk; over the same 88 % its final path has 4.38, slam3d 4.96 and 4.92 with back end.

- **No lidar system wins everywhere**, and most differences on the quads are millimetres. GLIM's published numbers (4.3 on quad-hard, 4.8 on math-hard, 4.6 on stairs) are lower than ours on those three.
- **Cameras alone** are 1.2 to 10 times less accurate here than the lidar.
- **slam3d and vslam were developed on some of these recordings.** Cloister was kept back for vslam until its test of 25 December (6.9 cm). On the stairs, differences under 2 cm mean little.

## Benchmark: 2-D SLAM

All numbers below come from one build (commit `17a7607`) and one configuration per kind of odometry, rerun on
2026-12-20. Every dataset is scored against an independent reference, never against another SLAM output.

| aces: the run as it happened | mit-killian: the run as it happened |
|---|---|
| ![aces run](docs/figures/benchmark/aces_run.gif) | ![mit-killian run](docs/figures/benchmark/mit-killian_run.gif) |

*Replayed from each run's event log (`scripts/events_gif.py`): the map growing, with the submaps placed by the poses
known at that moment (loop closures visibly correct it); light blue the clear area, dark the walls, orange the
trajectory, red the live scan, blue the robot. Synchronous runs with `--free-space`.*

![Maps and trajectories](docs/figures/benchmark/all.png)

*The maps are ray-cast occupancy grids (5 cm cells) built along our SLAM trajectory (orange): light blue where beams
passed, dark where they ended. Where the dataset has a ground-truth trajectory it is drawn in green after the best
rigid fit.*

**Benchmark site:** <https://waxz.github.io/slam-dev/> (GitHub Pages from `docs/`: the run GIFs, the maps, the results).
Full-resolution image and interactive map (zoom to the 5 cm cells, hover readouts) per dataset:

| dataset | image | interactive |
|---|---|---|
| intel | [intel.png](docs/figures/benchmark/intel.png) | [open](https://waxz.github.io/slam-dev/figures/benchmark/html/intel.html) |
| aces | [aces.png](docs/figures/benchmark/aces.png) | [open](https://waxz.github.io/slam-dev/figures/benchmark/html/aces.html) |
| mit-killian | [mit-killian.png](docs/figures/benchmark/mit-killian.png) | [open](https://waxz.github.io/slam-dev/figures/benchmark/html/mit-killian.html) |
| mit-csail | [mit-csail.png](docs/figures/benchmark/mit-csail.png) | [open](https://waxz.github.io/slam-dev/figures/benchmark/html/mit-csail.html) |
| fr079 | [fr079.png](docs/figures/benchmark/fr079.png) | [open](https://waxz.github.io/slam-dev/figures/benchmark/html/fr079.html) |
| office_ring | [office_ring.png](docs/figures/benchmark/office_ring.png) | [open](https://waxz.github.io/slam-dev/figures/benchmark/html/office_ring.html) |
| rooms | [rooms.png](docs/figures/benchmark/rooms.png) | [open](https://waxz.github.io/slam-dev/figures/benchmark/html/rooms.html) |
| hub | [hub.png](docs/figures/benchmark/hub.png) | [open](https://waxz.github.io/slam-dev/figures/benchmark/html/hub.html) |
| corridor | [corridor.png](docs/figures/benchmark/corridor.png) | [open](https://waxz.github.io/slam-dev/figures/benchmark/html/corridor.html) |
| cafe1-1 | [cafe1-1.png](docs/figures/benchmark/cafe1-1.png) | [open](https://waxz.github.io/slam-dev/figures/benchmark/html/cafe1-1.html) |
| cafe1-2 | [cafe1-2.png](docs/figures/benchmark/cafe1-2.png) | [open](https://waxz.github.io/slam-dev/figures/benchmark/html/cafe1-2.html) |

### Freiburg logs: relation error

The five classic 2-D logs have **no ground-truth trajectory**. Their reference is a set of manually verified relative
poses between pairs of scans (Kümmerle et al. 2009): the "relations".

<!-- tables:freiburg -->
**Translational error (m), mean ± std**

| log | relations | Ours | Cartographer [H16] | Graph mapping [K09] | RBPF, 50 particles [K09] | Scan matching [K09] |
|---|---:|---:|---:|---:|---:|---:|
| intel | 2,984 | **0.015 ± 0.010** | 0.023 ± 0.024 | 0.031 ± 0.026 | 0.070 ± 0.083 | 0.220 ± 0.296 |
| aces | 1,279 | **0.034 ± 0.033** | 0.037 ± 0.043 | 0.044 ± 0.044 | 0.060 ± 0.049 | 0.173 ± 0.614 |
| mit-killian | 4,677 | **0.026 ± 0.024** | 0.040 ± 0.049 | 0.050 ± 0.056 | 0.122 ± 0.386 | 1.651 ± 4.138 |
| mit-csail | 1,172 | 0.030 ± 0.032 | 0.032 ± 0.036 | **0.004 ± 0.009** | 0.049 ± 0.049 | 0.106 ± 0.325 |
| fr079 | 1,685 | **0.043 ± 0.033** | 0.045 ± 0.035 | 0.056 ± 0.042 | 0.061 ± 0.044 | 0.258 ± 0.427 |

**Rotational error (deg), mean ± std**

| log | relations | Ours | Cartographer [H16] | Graph mapping [K09] | RBPF, 50 particles [K09] | Scan matching [K09] |
|---|---:|---:|---:|---:|---:|---:|
| intel | 2,984 | **0.25 ± 0.25** | 0.45 ± 1.33 | 1.3 ± 4.7 | 3.0 ± 5.3 | 1.7 ± 4.8 |
| aces | 1,279 | **0.31 ± 0.29** | 0.37 ± 0.47 | 0.4 ± 0.4 | 1.2 ± 1.3 | 1.2 ± 1.5 |
| mit-killian | 4,677 | **0.29 ± 0.26** | 0.35 ± 0.35 | 0.5 ± 0.5 | 0.8 ± 0.81 | 2.3 ± 4.5 |
| mit-csail | 1,172 | 0.38 ± 0.40 | 0.37 ± 0.36 | **0.05 ± 0.08** | 0.6 ± 1.21 | 1.4 ± 4.5 |
| fr079 | 1,685 | **0.46 ± 0.49** | 0.54 ± 0.72 | 0.6 ± 0.6 | 0.6 ± 0.61 | 1.7 ± 2.1 |

**Worst relation (translation, rotation)**

| log | Ours | Cartographer [H16] | Graph mapping [K09] | RBPF, 50 particles [K09] | Scan matching [K09] |
|---|---:|---:|---:|---:|---:|
| intel | 0.102 m, 3.2° | – | 0.229 m, 6.4° | 0.698 m, 34.7° | 1.168 m, 4.5° |
| aces | 0.416 m, 2.0° | – | 0.347 m, 3.5° | 0.433 m, 7.9° | 4.869 m, 12.1° |
| mit-killian | 0.760 m, 3.0° | – | 0.765 m, 5.4° | 2.513 m, 7.4° | 19.467 m, 21.6° |
| mit-csail | 0.564 m, 4.6° | – | 0.096 m, 0.8° | 0.508 m, 18.2° | 3.570 m, 26.3° |
| fr079 | 0.218 m, 5.3° | – | 0.459 m, 5.4° | 0.856 m, 6.4° | 2.280 m, 9.9° |

Mean ± standard deviation over all relations of each log (Kümmerle et al. 2009, Eq. 4). The errors are non-negative with a long tail, so the standard deviation can exceed the mean, as in the published tables. Bold: the lowest mean in the row. Published values as reported by their authors (translation rounded to 1 mm). Cartographer [H16] reports no maxima.
<!-- /tables:freiburg -->

Sources of the published results (`scripts/published_results.py`):
- **[K09]** Kümmerle et al., *On Measuring the Accuracy of SLAM Algorithms*, Autonomous Robots 2009. Its graph mapping
  and RBPF results used scan matching as a preprocessing step for the odometry.
- **[H16]** Hess et al., *Real-Time Loop Closure in 2D LIDAR SLAM*, ICRA 2016, tuned per dataset by its authors.

Configuration: `--slam --lc-adaptive --lc-degenerate --lc-free-side --odom-tau 0.06 --rot-search 1 --rescue 3
--odom-stall 2 --kp g_sig_turn=0.03`. The input carries the odometry stream. intel's row was run with its stream rejected (its
stamps are wrong); the reader has since rebuilt that log's clock, with the same result (0.015 m, 0.25°).

Our settings were developed on these logs, so this is **not a held-out test**.

### Datasets with a ground-truth trajectory: ATE and RPE

<!-- tables:gt -->
| dataset | poses | ATE RMSE (cm) | ATE max (cm) | RPE 1 m: translation (cm) | RPE 1 m: rotation (°) | RPE 10 m: translation (cm) | RPE 10 m: rotation (°) |
|---|---:|---:|---:|---:|---:|---:|---:|
| sim: office_ring | 5,744 | 3.8 | 13.7 | 1.4 | 0.06 | 3.3 | 0.07 |
| sim: rooms | 2,328 | 0.3 | 4.3 | 0.2 | 0.03 | 0.4 | 0.03 |
| sim: hub | 6,462 | 3.6 | 12.0 | 1.3 | 0.05 | 3.6 | 0.09 |
| sim: corridor | 1,934 | 15.1 | 36.0 | 1.7 | 0.06 | 6.5 | 0.07 |
| OpenLORIS cafe1-1 | 2,279 | 4.8 | 14.9 | 2.7 | 0.31 | 7.6 | 0.38 |
| OpenLORIS cafe1-2 | 3,603 | 5.5 | 19.0 | 3.8 | 0.45 | 9.4 | 0.77 |
<!-- /tables:gt -->

Configuration: the Freiburg one without `--odom-tau` and `--rot-search`, because these sources have timely odometry
(the run manager does the same).

**The configuration matters.** With the Freiburg options, office_ring scores 142 cm, hub 58 cm and cafe1-2 571 cm.
`--odom-tau` switches off the corridor handling (`--degen-remap`), which these runs need.

- **The simulations** (`scripts/sim2d.py`) have an exact ground truth, but they are our own environments: a check of
  the method, not a comparison with others.
- **OpenLORIS's ground truth** comes from offline laser SLAM on the same scans ([docs/openloris.md](docs/openloris.md)).

### Error metrics

Notation:
- poses are planar, `x = (x, y, θ)`;
- `⊖` is the relative pose, `a ⊖ b = a⁻¹ ⊕ b`;
- estimates `x_i`, references `g_i`;
- translation errors are Euclidean norms of the `(x, y)` part, rotation errors are `|wrap(θ)|`.

1. **Relation error** (Kümmerle et al. 2009, Eq. 4): for each reference relation `δ*_ij` between the stamps `t_i` and
   `t_j`, with `δ_ij = x_i ⊖ x_j` from the estimate,
   `e_ij = δ*_ij ⊖ δ_ij`. We report:
   - translation `|e_ij,xy|` and rotation `|e_ij,θ|`: mean ± standard deviation over all relations;
   - the mean of the squared translation;
   - the worst relation.

   It needs no alignment and no global frame. It weighs what the relations cover: mostly short, local motion, plus
   some loop pairs. (`scripts/eval_relations.py`)
2. **ATE**, the absolute trajectory error (Sturm et al. 2012): the estimate is interpolated at the reference stamps,
   aligned by the best rigid 2-D transform (Horn/Umeyama, no scale), then `sqrt(mean |R x_i + t − g_i|²)`. The maximum
   is reported too. It measures global consistency, including the loops.
3. **RPE**, the relative pose error over a distance `d` (Sturm et al. 2012, by path length): for every pair `(i, j)`
   whose reference path between them is `d` (1 m and 10 m here),
   `|(x_i ⊖ x_j)_xy − (g_i ⊖ g_j)_xy|`, given as a mean, as a % of `d`, and for the rotation. It measures drift and is
   independent of the alignment. (`scripts/benchmark_figures.py`)

### Metrics for future benchmarks

| group | metric | what it catches |
|---|---|---|
| trajectory | ATE with first-pose alignment (no fit), next to ATE with the rigid fit | errors a fit hides: a heading error at the start |
| trajectory | RPE by distance bins (1, 5, 10, 50 m) and per minute; heading drift (°/m) | drift growth; corridors (along-track) vs turns |
| trajectory | relation error split into local relations and loop relations | whether an error is the front end's or the loop closure's |
| loop closure | precision / recall of accepted loops against the reference (true revisits within 0.5 m / 5°) | false loops (map breaks) vs missed loops (doubled walls) |
| map | wall thickness, doubled-wall length ([docs/wall_consistency.md](docs/wall_consistency.md)); mean map entropy | a map that is locally sharp but globally duplicated |
| map | occupancy IoU and wall-segment error against the floor plan (simulations); CAD wall count and fit residual | geometric accuracy of the map itself, not only of the trajectory |
| map use | localisation success rate on a map from another run (`loc_eval`); relocalisation time | whether the map is usable, beyond being accurate |
| robustness | failure rate over repeated runs, seeds and injected faults (odometry stalls, log gaps, dropped frames) | rare breaks that a single run's mean hides |
| real time | cycle time p50 / p99 / max per frame, real-time factor, end-to-end latency, memory, graph size per m² | whether it runs live on large maps (the revisit problem: [docs/revisit_events.md](docs/revisit_events.md)) |
| reproducibility | byte-identical repeated runs, synchronous = asynchronous ([docs/decoupled_backend.md](docs/decoupled_backend.md)) | timing-dependent results |

Method details, our own GMapping and Cartographer runs, worst cases and history: [docs/benchmark.md](docs/benchmark.md).

### Reproduce

```
# per dataset (the Freiburg options above; without --odom-tau / --rot-search for OpenLORIS and simulations)
cpp_frontend/build/ct_frontend <dataset>/scans_odom_imu_bt.bin <name>.tum <options>
python scripts/eval_relations.py <freiburg>/raw/<name>.relations <name>.tum:ours           # relation error
python scripts/benchmark_figures.py docs/figures/benchmark <name>=<dataset_dir>:<name>.tum ...   # figures, HTML, ATE, RPE
python scripts/benchmark_site.py                                                         # docs/index.html (the GitHub Pages site)
cpp_frontend/build/ct_frontend <...> --free-space --events run.jsonl                     # a run with its event log
python scripts/events_gif.py run.jsonl run.gif --frames 120 --title <name>               # the GIF of the run
```

## Map export for localisation

`scripts/map_export.py` turns a run (its scan file and trajectory) into maps a localisation program can load; the web
viewer's Map tab runs it on the shown run ("Export map"), with a handle in the 3D view to place the origin. The viewer
stores each export under a name in its map library (`--maps`, default `/mnt/disk-1/datasets/slam_maps/<name>/`, with a
`map.json` naming the source run, its dataset and ground truth), and its Loc tab loads maps from there (any folder in
the library with a `map.pcd` and / or `map.yaml` works, also maps made elsewhere).

```
python scripts/map_export.py <scans_odom_imu_bt.bin> <run.tum> <out_dir> --type both --voxel 0.05 --voxel-min 2 \
    --grid-res 0.05 [--origin X Y YAW_DEG] [--align-axes] [--origin-corner] --zip
```

The pipeline, in order:

1. **Origin transform.** Every hit and sensor position moves into the exported frame, whose origin is the pose
   `--origin X Y YAW_DEG` of the SLAM frame (which starts at the first scan): `p_map = R(−yaw) (p_slam − (x, y))`, so
   that pose becomes (0, 0, 0). `--align-axes` sets the yaw to the dominant wall direction (short wall segments, modulo
   90°); `--origin-corner` moves the origin to the map's lower-left corner. In the viewer these are buttons that move
   the 3D handle, and the export uses the handle's pose.
2. **Voxel filter**, for both maps: a voxel is kept when it holds at least `--voxel-min` hits (an isolated return is
   noise), at the centroid of its hits.
3. **Point cloud:** the kept voxels at `--voxel`.
4. **Grid** at `--grid-res`: the walls are the kept voxels at the grid's size; the free space comes from ray casting.

| output | contents | for |
|---|---|---|
| `map.pcd`, `map.ply` | the point cloud, z = 0 | NDT / ICP localisers |
| `map.pgm`, `map.yaml` | the grid in the ROS `map_server` format: trinary (0 occupied, 254 free, 205 unknown), `origin` = the pose of the lower-left pixel | AMCL, Nav2 |
| `trajectory.tum` | the trajectory in the exported frame | |
| `export.json` | every parameter, the origin pose, the 3×3 SLAM → map transform, the pipeline, counts | |
| `preview.png`, `map_export.zip` | the grid with the trajectory and the frame's axes; everything in one file | |

On OpenLORIS cafe1-2, aligned (the walls at 15.5°) with the origin at the corner: 2.5 M hits → 11,978 points (5 cm,
≥ 2 hits; 13,448 with ≥ 1) and a 607 × 488 grid, in 8 s.

## Localisation against an exported map

`scripts/localize.py` localizes a recording against a `map_export` output (or a `.pcd` / `.f32` / `.yaml` map) from a
given start pose, with one of four localizers:

```
python scripts/localize.py <scans_odom_imu_bt.bin> <map_dir> <out.tum> --method ours|gicp|icp|amcl \
    (--init X Y YAW_DEG | --init-tum ref.tum) [--gt gt.tum] [--amcl '{"max_beams": 180}']
```

| method | map | what |
|---|---|---|
| `ours` | point cloud | `ct_frontend --loc-map`: our scan-to-map matcher on a frozen map (odometry prior, deskew) |
| `gicp`, `icp` | point cloud | [small_gicp](https://github.com/koide3/small_gicp) GICP / point-to-plane ICP per scan from the odometry prediction (`pip install small_gicp`) |
| `amcl` | grid | the ROS AMCL / nav2_amcl algorithm without ROS (odometry motion model, likelihood field, KLD sampling), nav2's default parameters |

Simulated Stata world (`stata/mapsim`, exact truth): map exported from recording 1 (5 cm points, 5 cm grid),
recording 2 localized (8,140 scans, 408 s). Error against the truth in cm, p50 / p95.

| method | map from the true poses | map from our SLAM | lost (> 0.5 m) | time |
|---|---|---|---|---|
| `icp` | **0.24 / 0.53** | 7.44 / 9.24 | 0 | 57 s |
| `gicp` | 0.28 / 0.62 | 7.48 / 9.20 | 0 | 51 s |
| `ours` | 0.75 / 2.15 | 7.23 / 10.85 | 0 / 0.1 % | **13 s** |
| `amcl`, nav2 defaults | 10.3 / 135 | 12.7 / 103 | 9.4 / 9.3 % | 15 s |
| `amcl`, tuned (180 beams, sigma_hit 0.05, alphas 0.05, updates every 0.1 m) | 3.1 / 26 | 7.6 / 30 | 0.3 / 0 % | 15 s |

- With the SLAM map every localizer lands at ~7.4 cm: the map's own deformation, not the localizer.
- On the true-pose map small_gicp's point-to-plane ICP is 3× more precise than our matcher (0.24 vs 0.75 cm; ours
  reaches 0.21 cm on the noise-free oracle map): open item.
- AMCL with nav2's defaults loses the robot 9 % of the time (corridors, 1–2 m slides that recover); tuned, it tracks
  but stays at cm level, as a 5 cm grid and 60–180 beams allow.
- A 2 cm point map changes nothing for `ours`, `gicp`, `icp` (within 0.1 cm).

## Layout

| path | contents |
|---|---|
| `cpp_frontend/` | the 2-D SLAM system (`ct_frontend.cpp`, `ct_kfmap.hpp`), map cleaning, localisation evaluation, simulators, matcher benchmark |
| `lidar3d_slam/` | the 3-D SLAM system (`cpp/`: `slam3d`), its Python reference and simulator |
| `vslam/` | visual SLAM: stereo-inertial with loops (`cpp/`), calibration, recordings, faults, scoring |
| `lio/` | 3-D recordings: conversion, replay over fastmq, scoring and diagnosis tools |
| `slam_viewer/` | the run manager the web UI uses, and the older 2-D viewer |
| `scripts/` | readers, evaluation, simulation, plots and experiment scripts |
| `sim_envs/` | simulator environments (walls, obstacles, routes) for `scripts/sim2d.py` |
| `tools/analysis/` | the analysis scripts behind [docs/findings-2026-12.md](docs/findings-2026-12.md) |
| [cartographer-dev](https://github.com/waxz/cartographer-dev) | Cartographer without ROS (and the older ROS 2 way), its own repository |
| `tests/` | `pytest tests` |
| `docs/` | benchmarks ([2-D](docs/benchmark.md), [3-D and cameras](docs/benchmark_3d.md)), options, findings, design notes, reading list |
| `legacy/` | superseded experiments, kept for reference |
