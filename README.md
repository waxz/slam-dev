# slam-dev

A 2-D lidar SLAM system and its evaluation: a continuous-time scan-to-map front end with a keyframe/submap pose graph
(C++, no ROS), Cartographer and GMapping as baselines, a live web viewer, and scoring on the Freiburg benchmark logs.

## Benchmark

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

Full-resolution image and interactive map (zoom to the 5 cm cells, hover readouts) per dataset:

| dataset | image | interactive |
|---|---|---|
| intel | [intel.png](docs/figures/benchmark/intel.png) | [open](https://htmlpreview.github.io/?https://github.com/waxz/slam-dev/blob/main/docs/figures/benchmark/html/intel.html) |
| aces | [aces.png](docs/figures/benchmark/aces.png) | [open](https://htmlpreview.github.io/?https://github.com/waxz/slam-dev/blob/main/docs/figures/benchmark/html/aces.html) |
| mit-killian | [mit-killian.png](docs/figures/benchmark/mit-killian.png) | [open](https://htmlpreview.github.io/?https://github.com/waxz/slam-dev/blob/main/docs/figures/benchmark/html/mit-killian.html) |
| mit-csail | [mit-csail.png](docs/figures/benchmark/mit-csail.png) | [open](https://htmlpreview.github.io/?https://github.com/waxz/slam-dev/blob/main/docs/figures/benchmark/html/mit-csail.html) |
| fr079 | [fr079.png](docs/figures/benchmark/fr079.png) | [open](https://htmlpreview.github.io/?https://github.com/waxz/slam-dev/blob/main/docs/figures/benchmark/html/fr079.html) |
| office_ring | [office_ring.png](docs/figures/benchmark/office_ring.png) | [open](https://htmlpreview.github.io/?https://github.com/waxz/slam-dev/blob/main/docs/figures/benchmark/html/office_ring.html) |
| rooms | [rooms.png](docs/figures/benchmark/rooms.png) | [open](https://htmlpreview.github.io/?https://github.com/waxz/slam-dev/blob/main/docs/figures/benchmark/html/rooms.html) |
| hub | [hub.png](docs/figures/benchmark/hub.png) | [open](https://htmlpreview.github.io/?https://github.com/waxz/slam-dev/blob/main/docs/figures/benchmark/html/hub.html) |
| corridor | [corridor.png](docs/figures/benchmark/corridor.png) | [open](https://htmlpreview.github.io/?https://github.com/waxz/slam-dev/blob/main/docs/figures/benchmark/html/corridor.html) |
| cafe1-1 | [cafe1-1.png](docs/figures/benchmark/cafe1-1.png) | [open](https://htmlpreview.github.io/?https://github.com/waxz/slam-dev/blob/main/docs/figures/benchmark/html/cafe1-1.html) |
| cafe1-2 | [cafe1-2.png](docs/figures/benchmark/cafe1-2.png) | [open](https://htmlpreview.github.io/?https://github.com/waxz/slam-dev/blob/main/docs/figures/benchmark/html/cafe1-2.html) |

### Freiburg logs: relation error

The five classic 2-D logs have **no ground-truth trajectory**. Their reference is a set of manually verified relative
poses between pairs of scans (Kümmerle et al. 2009): the "relations".

| log | relations | ours: translation (cm) | ours: rotation (°) | worst | Cartographer [H16] | graph mapping [K09] | GMapping / RBPF [K09] |
|---|---|---|---|---|---|---|---|
| intel | 2,984 | **1.48** ± 1.05 | **0.25** ± 0.25 | 10.2 cm, 3.2° | 2.29 / 0.45 | 3.1 / 1.3 | 7.0 / 3.0 |
| aces | 1,279 | **3.39** ± 3.27 | **0.31** ± 0.29 | 41.6 cm, 2.0° | 3.75 / 0.37 | 4.4 / 0.40 | 6.0 / 1.2 |
| mit-killian | 4,677 | **2.62** ± 2.36 | **0.29** ± 0.26 | 76.0 cm, 3.0° | 3.95 / 0.35 | 5.0 / 0.50 | 12.2 / 0.8 |
| mit-csail | 1,172 | 2.98 ± 3.18 | 0.38 ± 0.40 | 56.4 cm, 4.6° | 3.19 / 0.37 | **0.4 / 0.05** | 4.9 / 0.6 |
| fr079 | 1,685 | **4.32** ± 3.35 | **0.46** ± 0.49 | 21.8 cm, 5.3° | 4.52 / 0.54 | 5.6 / 0.60 | 6.1 / 0.6 |

The comparison columns give translation (cm) / rotation (°), as reported by their authors:
- **[K09]** Kümmerle et al., *On Measuring the Accuracy of SLAM Algorithms*, Autonomous Robots 2009. Its graph mapping
  and RBPF results used scan matching as a preprocessing step for the odometry.
- **[H16]** Hess et al., *Real-Time Loop Closure in 2D LIDAR SLAM*, ICRA 2016, tuned per dataset by its authors.

Configuration: `--slam --lc-adaptive --lc-degenerate --lc-free-side --odom-tau 0.06 --rot-search 1 --rescue 3
--odom-stall 2 --kp g_sig_turn=0.03`. The input carries the odometry stream; intel's stream is rejected because it is
stamped on arrival.

Our settings were developed on these logs, so this is **not a held-out test**.

### Datasets with a ground-truth trajectory: ATE and RPE

| dataset | poses | ATE RMSE (cm) | ATE max (cm) | RPE over 1 m: cm (%) / ° | RPE over 10 m: cm (%) / ° |
|---|---|---|---|---|---|
| sim: office_ring | 5,744 | 3.8 | 13.7 | 1.4 (1.4 %) / 0.06 | 3.3 (0.3 %) / 0.07 |
| sim: rooms | 2,328 | 0.3 | 4.3 | 0.2 (0.2 %) / 0.03 | 0.4 (0.0 %) / 0.03 |
| sim: hub | 6,462 | 3.6 | 12.0 | 1.3 (1.3 %) / 0.05 | 3.6 (0.4 %) / 0.09 |
| sim: corridor | 1,934 | 15.1 | 36.0 | 1.7 (1.7 %) / 0.06 | 6.5 (0.6 %) / 0.07 |
| OpenLORIS cafe1-1 | 2,279 | 4.8 | 14.9 | 2.7 (2.7 %) / 0.31 | 7.6 (0.8 %) / 0.38 |
| OpenLORIS cafe1-2 | 3,603 | 5.5 | 19.0 | 3.8 (3.8 %) / 0.45 | 9.4 (0.9 %) / 0.77 |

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
cpp_frontend/build/ct_frontend <...> --free-space --events run.jsonl                     # a run with its event log
python scripts/events_gif.py run.jsonl run.gif --frames 120 --title <name>               # the GIF of the run
```

## Quick start

```
cmake -S cpp_frontend -B cpp_frontend/build -DCMAKE_BUILD_TYPE=Release && cmake --build cpp_frontend/build -j
pip install -r requirements.txt

# a CARMEN log (e.g. intel.clf) -> data.npz, then the SLAM input scans_odom_imu_bt.bin
python scripts/freiburg_reader.py intel.clf data/intel
python -c "import sys; sys.path.insert(0, 'cpp_frontend'); import run_cpp; run_cpp.export(__import__('pathlib').Path('data/intel'))"

cpp_frontend/build/ct_frontend data/intel/scans_odom_imu_bt.bin intel.tum --slam \
    --lc-adaptive --lc-degenerate --lc-free-side \
    --odom-tau 0.06 --rot-search 1 --rescue 3 --odom-stall 2 --kp g_sig_turn=0.03
python scripts/eval_relations.py intel.relations intel.tum:ours     # the benchmark score
python slam_viewer/server.py --port 8095                            # the live viewer: http://127.0.0.1:8095
```

Python 3.10+. The simulator scripts also need an ir-sim checkout for its sensor and odometry models (`IRSIM_ROOT`,
default: `../ir-sim` next to this repository); the tests use them too. Every SLAM option is described in [docs/options.md](docs/options.md).

## Layout

| path | contents |
|---|---|
| `cpp_frontend/` | the SLAM system (`ct_frontend.cpp`, `ct_kfmap.hpp`), Cartographer without ROS (`carto_offline.cc`), map cleaning, localisation evaluation, simulators, matcher benchmark |
| `slam_viewer/` | live viewer and run manager (stdlib server, WebGL page) |
| `scripts/` | readers, evaluation, simulation, plots and experiment scripts |
| `sim_envs/` | simulator environments (walls, obstacles, routes) for `scripts/sim2d.py` |
| `tools/analysis/` | the analysis scripts behind [docs/findings-2026-12.md](docs/findings-2026-12.md) |
| `baselines/cartographer_ros/` | Cartographer through ROS 2 (bags, configs, replay) |
| `tests/` | `pytest tests` |
| `docs/` | benchmark, options, findings, design notes, reading list |
| `legacy/` | superseded experiments, kept for reference |

A 3-D viewer with a run / replay / performance / loop-editor panel is the example application of
[viser-webui](https://github.com/waxz/viser-webui); it uses `slam_viewer/server.py` as its run manager.
