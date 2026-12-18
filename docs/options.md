# `ct_frontend` options

```
ct_frontend <scans_odom_imu_bt.bin> <out.tum> [options]
```

Without `--slam` it runs the front end alone (scan-to-map tracking). Every option below is off by default, and the
default output does not change when an option is added to the code. The benchmark configuration is in
[benchmark.md](benchmark.md).

## SLAM and loop closure

| option | what it does | measured |
|---|---|---|
| `--slam` | keyframes, submaps, a pose graph, loop search and optimisation | |
| `--lc-adaptive` | loop search that grows with the pose uncertainty; submap-overlap and place (intersection) triggers; big corrections held until a second match agrees | killian 408 → 6.4 cm, aces 18.5 → 3.6 cm |
| `--lc-degenerate` | corridor matches kept, with information across the corridor and in heading only | |
| `--lc-free-side` | a match must put walls on the side the sensor saw them from | with `--lc-degenerate`: killian 6.4 → 3.2 cm |
| `--lc-pair-info` | corridor classification from line normals (not the regularised GICP information); big corridor corrections paired on their across-corridor offset and heading | a corner confirmed 80 s earlier; whole-log check pending |
| `--kp g_sig_turn=0.03` | chain edges' heading sigma grows with the turning between keyframes: heading corrections land in turns, not in straight corridors | aces live heading change across a spin +6.6° → −2.0° |
| `--free-space` | laser beams clear ghost points (people, misplaced scans) per submap and across overlapping submaps at the current poses | aces 3.56 → 3.43 cm, 46 k ghost points removed |
| `--kp name=value` | any loop-closure parameter (`KfParams` in `ct_kfmap.hpp`); `--control FILE` changes them while running | |

## Front end

| option | what it does | measured |
|---|---|---|
| `--odom-tau 0.06` | the odometry prior's heading sigma includes timing jitter: 60 ms × turn rate (CARMEN logs carry odometry 50–180 ms stale) | |
| `--rot-search 1` | when that sigma exceeds 1°, a 1-D correlative heading search seeds the registration | |
| `--rescue 3` | a scan whose residual scale exceeds 3× the running noise is re-registered from rotated seeds | the three together: killian 6.40 → 2.87 cm; failed scans 58 → 8 |
| `--odom-stall 2` | a frozen odometry increment and the catch-up after ≥ 2 frozen ones get a weak prior (the scan match decides), heading search ±30° | mit-csail (with the loop options) 19.9 → 2.97 cm |
| `--shadow-filter DEG`, `--graze-min DEG` | mixed-pixel (scan shadows) and grazing-return filters | no accuracy gain; not used |

## Running and inspecting

| option | what it does |
|---|---|
| `--realtime S --realtime-mode step\|latest\|queue` | frames arrive at their log time × S. `step`: every frame, the clock waits for SLAM; `latest`: the newest frame (older ones dropped); `queue`: every frame, the lag grows. Writes `perf` events (cycle time against the budget = sensor period / S) |
| `--segments a:b,c:d [--seg-init traj.tum]` | only these scan ranges; later segments start from dead-reckoned odometry or from a trajectory's pose (a short test of one place) |
| `--events FILE` | the live event stream for the viewers (progress, submaps, poses, loops, counters, perf) |
| `--dump-graph FILE` | the pose graph (keyframes, edges, each scan's keyframe) for the interactive loop editor |
| `--diag FILE` | per-scan registration diagnostics (correspondences, residual scale, information ratios) |
