# `ct_frontend` options

```
ct_frontend <scans_odom_imu_bt.bin> <out.tum> [options]
```

The input can also be **sensor topics** (`ct_frontend fastmq:PREFIX out.tum ...`): what `data_loader in.bin --prefix
PREFIX --speed s` (or a driver) publishes over fastmq ([process_split.md](process_split.md), `sensor_topics.hpp`). The
loader replays the file at its stamps × speed (0: as fast as SLAM takes it), with back-pressure; the front end then
gives the same trajectory as the file run (aces, the front end at both speeds: byte-identical). Both are built when
fastmq's headers are found (`FASTMQ_INCLUDE_DIR`, default: a fastmq checkout next to this repository).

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
| `--lc-bnb` | the wide loop search by branch and bound over max-pooled grid pyramids (cached per submap, `--kp lc_bnb_cache_mb=256`), started at the minimum acceptance score; the ambiguity test searches exhaustively outside 0.5 m / 5° of the best | same accuracy on all five logs; loop search 1.2–10× faster (mit-csail 1622 → 166 s) |
| `--async` | loop search (fixed or adaptive) and optimisation on a worker thread; results applied at a later keyframe. Not reproducible (timing-dependent): for live runs, not for scoring | mit-csail repaired, live 10×: 1.5 s → 2 ms per cycle, 2.83 cm |
| `--lc-detectors LIST` | loop candidate sources, any of `radius,overlap,place,sc` (`--lc-adaptive` = the first three). `sc`: Scan Context for planar scans (our implementation of Kim and Kim, IROS 2018: a 20 × 60 binary ring × sector occupancy of the last 8 m of path within 12 m; ring-key nearest neighbours, sector-key alignment, 1 − mean column cosine below `--kp sc_thr=0.35`; verified by the wide search around the matched keyframe turned by the descriptor's yaw) | see the back-end comparison in [benchmark.md](benchmark.md) |
| `--solver NAME` | the pose-graph solver: `ceres` (sparse Cholesky; the default when built with Ceres, which CMake enables when it finds it), `gn-pcg` (Gauss-Newton, block-Jacobi PCG; the default otherwise), `lm-pcg` (Levenberg-Marquardt on the same linear solver, a step kept only when the robust cost falls), All minimise the same graph (one edge model: information, Cauchy-weighted untrusted loops, map-optimisation unary factors) | same accuracy on all logs; optimisation time Ceres against Gauss-Newton: intel 327 → 23 s, killian 1055 → 55 s, fr079 53 → 4 s, mit-csail 7.0 → 0.6 s |
| `--kp lc_merge=1` | local submap merging for loop matching: a submap's cloud gets the previous submap's points visible from its keyframes (rays through its occupancy, first hit kept); for 180° sensors | 35–50 % more accepted loops; final scores unchanged (± 0.05 cm), online error lower on mit-killian (22.3 → 17.3 cm) and aces (5.3 → 5.0 cm) |
| `--kp lc_indep=1` | a held big correction is also confirmed by a match against another submap or one seen after turning > 30° | no measurable effect |
| `--kp name=value` | any loop-closure parameter (`KfParams` in `ct_kfmap.hpp`); `--control FILE` changes them while running | |

## Front end

| option | what it does | measured |
|---|---|---|
| `--odom-tau 0.06` | the odometry prior's heading sigma includes timing jitter: 60 ms × turn rate (CARMEN logs carry odometry 50–180 ms stale) | |
| `--rot-search 1` | when that sigma exceeds 1°, a 1-D correlative heading search seeds the registration | |
| `--rescue 3` | a scan whose residual scale exceeds 3× the running noise is re-registered from rotated seeds | the three together: killian 6.40 → 2.87 cm; failed scans 58 → 8 |
| `--odom-stall 2` | a frozen odometry increment (exactly no motion; `--odom-stall-xy 1`: also a frozen translation while the heading updates, which a robot turning in place also reports) and the catch-up after ≥ 2 frozen ones get a weak prior (the scan match decides), heading search ±30° | mit-csail (with the loop options) 19.9 → 2.97 cm |
| `--odom-seed 0.1` | when the odometry step differs from the constant-velocity step by more than 0.1 m (or `--odom-seed-deg` 15°), the next scan is registered from both end poses and its fit to the map (share of points within 3 cm) decides; a tie does not believe a sudden speed-up | catches odometry catch-ups the freeze test misses; mit-csail front end without `--odom-stall` 155 cm → 7.2 cm; full SLAM mit-csail 2.97 → 2.83 cm |
| `--degen-remap r` (default: automatic) | when the scan's translation information ratio is below r (a corridor), its information along the weak direction is dropped and the wheel odometry decides the motion there. Automatic: 0.05 when the odometry is timely and used (no `--odom-tau`, no `--no-odom`), 0 otherwise. Without it, corridors come out short, the same way on every pass, and loop closure cannot see it | full SLAM, sim office_ring 177 → 5.6 cm, hub 94.5 → 6.2 cm, corridor 17.0 → 15.8 cm; rooms and OpenLORIS cafe unchanged. On the CARMEN logs (late, freezing odometry) forcing 0.05 is slightly worse (intel 1.52 → 1.76 cm), hence off with `--odom-tau` |
| odometry stream (input with an `ODS1` block; `--no-odom-stream` ignores it) | the odometry messages with their own stamps (`freiburg_reader.py` writes the CARMEN ODOM lines, `run_cpp.export` the block). Each sweep's odometry is built at run time from the messages that have arrived by its end (+ `--odom-wait s`): interpolated at scan stamp + τ, extrapolated past the newest message. Each increment gets a full 3×3 covariance (motion model or the messages' own covariance; timing `--odom-sig-time 0.02` s × velocity; bracketing a G²/24 and extrapolation a h²/6 with `--odom-accel 1 2` m/s², rad/s²), and the ct matcher weighs the odometry by its inverse: a doubtful increment (a log gap, a stall) is wide, not dropped. A stalled reading keeps its mean with a wider covariance. The heading search uses the stream's heading sigma Past the newest message the mean extrapolates at most `--odom-extrap-max 0.5` s; when a late message arrives, the next sweep re-reads its start pose and moves the prediction and its continuity anchor by the difference (late correction) | aces, front end alone: 6.8 → 5.9 cm (max 91 → 65 cm); scan 2945 after the 3 s log gap registers (138 correspondences; 0 before). Without the late correction the stream made it worse: the 2.8 s extrapolation put scan 2945 about 170° off and the SLAM run failed (2.7 m) |
| `--decouple` | **with D2:** keyframes are handed to the back end once they leave the refinement window; the back end processes them in order on a keyframe-counted schedule, inline (synchronous) or on its own thread (`--async`), with the same result; the tracker never waits for it. Earlier (Q2 prototype): the back end's results never enter the front end: every keyframe keeps its local pose (tracking map, window refinement, odometry edges), the back end keeps a correction per keyframe (global = correction ∘ local), the output uses the global poses, and no correction is handed to the tracker ([decoupled_backend.md](decoupled_backend.md), Q2 prototype) | five Freiburg logs: accuracy unchanged (all within 0.01 cm / 0.01°); synchronous = `--async` byte-identical on all five; mit-killian at 10× with the viewer's options: worst frame 56 ms (252 ms with `--async-delay 3`) |
| `--async-delay D` | deterministic `--async`: the back-end step is launched on the fixed keyframe schedule and applied exactly D keyframes later (the tracker waits there if the worker is not done); one step at a time, nothing dropped. The result depends on D only; synchronous, `--async-delay D` and `--async` run the same step function (`KeyframeMap::step`) | benchmark options: aces sync = `--async-delay 0` byte-identical (3.5 cm), two `--async-delay 3` runs byte-identical (3.5 cm); fr079, mit-csail unified sync byte-identical to the old code. Built with `-ffp-contract=off`, the old and unified synchronous back ends are byte-identical on aces too (with the default FMA contraction they differ in the last bits: same score). Free `--async`, viewer options, original aces input: 1.2 m in 2 of 3 runs |
| `--odom-plausible 2 4 0.05` | the odometry stream's stamps checked at load: message pairs implying more than 2 m/s or 4 rad/s are implausible; above 5 % of pairs the stream is rejected and the per-scan odometry used (`odom_stream_rejected` in the summary) | intel 59 % (stamped on arrival in bursts): stream run 608 cm → 1.51 cm (= original input); aces, fr079, mit-killian 0 % |
| `--odom-offset τ`, `--no-odom-sync` | the odometry-to-scan time offset (odometry stamp = scan stamp + τ): starts at τ and is estimated online from the last 400 well-registered scan-to-scan heading increments (every 25 scans, ±0.3 s around the current value, damped) | online τ: aces −0.100 s (offline estimate from lidar odometry −0.10, confirmed on the relations) |
| `--matcher NAME` | the scan matcher (`cpp_frontend/matchers.hpp`): `ct` (default), `ct-p2l`, `ct-gicp`, `icp-p2l`, `icp-symm`, `icp-p2c`, `csm+ct` (`--csm-win/--csm-deg/--csm-step/--csm-gain`), `ceres-p2l` (built with `-DWITH_CERES=ON`) | front end only: `ct` best on four logs; `csm+ct` best on mit-csail (5.7 cm against 7.2) at 20× the cost |
| `--shadow-filter DEG`, `--graze-min DEG` | mixed-pixel (scan shadows) and grazing-return filters | no accuracy gain; not used |

## Running and inspecting

| option | what it does |
|---|---|
| `--realtime S --realtime-mode step\|latest\|queue` | frames arrive at their log time × S. `step`: every frame, the clock waits for SLAM; `latest`: the newest frame (older ones dropped); `queue`: every frame, the lag grows. Writes `perf` events (cycle time against the budget = sensor period / S) |
| `--segments a:b,c:d [--seg-init traj.tum]` | only these scan ranges; later segments start from dead-reckoned odometry or from a trajectory's pose (a short test of one place) |
| `--events FILE` | the live event stream for the viewers (progress, submaps, poses, loops, counters, perf) |
| `--dump-graph FILE` | the pose graph (keyframes, edges, each scan's keyframe) for the interactive loop editor |
| `--diag FILE` | per-scan registration diagnostics (correspondences, residual scale, information ratios) |
