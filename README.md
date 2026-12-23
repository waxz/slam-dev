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
--odom-stall 2 --kp g_sig_turn=0.03`. The input carries the odometry stream; intel's stream is rejected because it is
stamped on arrival.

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
| `cpp_frontend/` | the SLAM system (`ct_frontend.cpp`, `ct_kfmap.hpp`), map cleaning, localisation evaluation, simulators, matcher benchmark |
| `slam_viewer/` | live viewer and run manager (stdlib server, WebGL page) |
| `scripts/` | readers, evaluation, simulation, plots and experiment scripts |
| `sim_envs/` | simulator environments (walls, obstacles, routes) for `scripts/sim2d.py` |
| `tools/analysis/` | the analysis scripts behind [docs/findings-2026-12.md](docs/findings-2026-12.md) |
| [cartographer-dev](https://github.com/waxz/cartographer-dev) | Cartographer without ROS (and the older ROS 2 way), its own repository |
| `tests/` | `pytest tests` |
| `docs/` | benchmark, options, findings, design notes, reading list |
| `legacy/` | superseded experiments, kept for reference |

A 3-D viewer with a run / replay / performance / loop-editor panel is the example application of
[viser-webui](https://github.com/waxz/viser-webui); it uses `slam_viewer/server.py` as its run manager.
