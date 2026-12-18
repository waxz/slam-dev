# slam-dev

A 2-D lidar SLAM system and its evaluation: a continuous-time scan-to-map front end with a keyframe/submap pose graph
(C++, no ROS), Cartographer and GMapping as baselines, a live web viewer, and scoring on the Freiburg benchmark logs.

## Benchmark

Mean relative-pose error on the Freiburg logs (Kümmerle et al. 2009, Eq. 4: translation / rotation, averaged over all
manually verified relations). One configuration for every log; published results as reported by their authors.

| log | ours | Cartographer [H16] | graph mapping [K09] | GMapping / RBPF [K09] |
|---|---|---|---|---|
| intel | **1.50 cm / 0.26°** | 2.29 cm / 0.45° | 3.1 cm / 1.3° | 7.0 cm / 3.0° |
| aces | **3.51 cm / 0.32°** | 3.75 cm / 0.37° | 4.4 cm / 0.40° | 6.0 cm / 1.2° |
| mit-killian | **2.74 cm / 0.32°** | 3.95 cm / 0.35° | 5.0 cm / 0.50° | 12.2 cm / 0.8° |
| mit-csail | 2.97 cm / 0.37° | 3.19 cm / 0.37° | **0.4 cm / 0.05°** | 4.9 cm / 0.6° |
| fr079 | **4.33 cm / 0.47°** | 4.52 cm / 0.54° | 5.6 cm / 0.60° | 6.1 cm / 0.6° |

[K09]: Kümmerle et al., *On Measuring the Accuracy of SLAM Algorithms*, Autonomous Robots 2009, where the graph mapping and
RBPF results used scan matching as a preprocessing step for the odometry. [H16]: Hess et al., *Real-Time Loop Closure in
2D LIDAR SLAM*, ICRA 2016, tuned per data set by its authors. Our settings were developed on these logs, so this is not a
held-out test. Method, worst cases, our own GMapping and Cartographer runs and the open issues:
[docs/benchmark.md](docs/benchmark.md).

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
