# slam-dev

2-D lidar SLAM development: a C++ front end and keyframe-map SLAM (`cpp_frontend/ct_frontend`), Cartographer without
ROS as a baseline, a live web viewer, and the evaluation on the Freiburg benchmark logs (relations of Kümmerle et al.
2009). Split out of ir-sim's `usage/27_slam_comparison` (its git history comes along).

On the five Freiburg logs with one configuration, the mean relation error is below the published Cartographer and graph
mapping results on four of them (aces 3.56 cm, intel 1.59 cm, mit-killian 2.73 cm, fr079 4.14 cm); mit-csail with its
original odometry is the open case. See [docs/RESULTS_2026-12.md](docs/RESULTS_2026-12.md).

## Layout

| path | what |
|---|---|
| `cpp_frontend/ct_frontend.cpp`, `ct_kfmap.hpp` | the front end (continuous-time scan-to-map registration, odometry prior) and `--slam`: keyframes, submaps, pose graph, loop search and checks, optimiser, free space, the viewer's event stream |
| `cpp_frontend/carto_offline.cc` | Cartographer 2-D without ROS (`CARTO_EVENTS`: the same live event stream; `CARTO_MIN_DT`) |
| `cpp_frontend/map_clean.cc`, `loc_eval.cc`, `map_sim*.cc`, `matcher_bench.cc` | map cleaning, localisation evaluation, simulation, matcher benchmark |
| `slam_viewer/` | the live viewer (WebGL, stdlib server): start / stop / score runs, watch them; also the run manager used by the viser viewer |
| `eval_relations.py`, `map_verify.py`, `map_quality.py`, `verify_all.sh`, `plot_*.py` | scoring (Freiburg relations, ground truth), map checks, plots |
| `freiburg_reader.py`, `stata_reader.py`, `sim_generate.py` | data readers and the simulator |
| `tools/analysis/` | this round's analysis scripts (loop-event ground truth, pairing replay, heading drift, free-space check, benchmark comparison) |
| `docs/` | notes and reports; `docs/papers/` the reading list |

The viser-based viewer (3-D view, panel with run / replay / performance / loop editor tabs) is the example of
[viser-webui](https://github.com/waxz/viser-webui) (`examples/slam_viewer`); it uses `slam_viewer/server.py` here as its
run manager.

## Build and run

```
cmake -S cpp_frontend -B cpp_frontend/build -DCMAKE_BUILD_TYPE=Release && cmake --build cpp_frontend/build -j
cpp_frontend/build/ct_frontend <scans_odom_imu_bt.bin> out.tum --slam --lc-adaptive \
    --odom-tau 0.06 --rot-search 1 --rescue 3 --kp g_sig_turn=0.03 [--free-space] [--events events.jsonl]
python slam_viewer/server.py --port 8095        # http://127.0.0.1:8095
```

Inputs are the binaries `freiburg_reader.py` writes from the CARMEN logs (`scans_odom_imu_bt.bin`, `data.npz`);
`eval_relations.py` scores a TUM trajectory against a `.relations` file.

Options worth knowing (all off by default; the default output is unchanged by each):

| option | what |
|---|---|
| `--lc-adaptive` | loop search that grows with the uncertainty; overlap and place (intersection) triggers |
| `--odom-tau 0.06 --rot-search 1 --rescue 3` | front-end fixes: odometry timing jitter in the prior, heading search when the prior is uncertain, rescue of lost scans |
| `--kp g_sig_turn=0.03` | chain edges soften with turning (corrections land in turns, not in straight corridors) |
| `--lc-degenerate --lc-free-side` | corridor matches (across + heading only), free-side wall check |
| `--lc-pair-info` | corridor-aware loop checks (normals ratio; big corridor corrections paired on across + heading) |
| `--free-space` | laser beams clear ghost points, per submap and across overlapping submaps |
| `--realtime S --realtime-mode step\|latest\|queue` | a live sensor at S x the log's pace; perf events (cycle time vs budget) |
| `--segments a:b,c:d [--seg-init traj.tum]` | only these scan ranges (a short test of one place) |
| `--dump-graph graph.txt` | the pose graph (for the interactive loop editor) |
| `--shadow-filter DEG`, `--graze-min DEG` | mixed-pixel / grazing return filters (measured: no accuracy gain) |
