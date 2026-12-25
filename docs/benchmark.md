# Benchmark: the Freiburg logs

## Method

- **Data.** The five classic 2-D logs with manually verified relations (Kümmerle et al. 2009): intel, aces, mit-killian,
  mit-csail, fr079. Each CARMEN log is read with `scripts/freiburg_reader.py` and exported with `cpp_frontend/run_cpp.py`
  (`export`); the relations come with the logs.
- **Metric.** Eq. 4 of Kümmerle et al.: for each relation (i, j), the error δᵢⱼ ⊖ δ*ᵢⱼ between the estimated and the true
  relative pose, split into translation (norm, m) and rotation (absolute, deg), averaged over all relations. This is the
  metric the published results use, on the same relation files. `scripts/eval_relations.py`;
  `tools/analysis/compare.py` prints the comparison tables (with standard deviations, squared errors and maxima).
- **Configuration.** One for every log:
  `--slam --lc-adaptive --lc-degenerate --lc-free-side --odom-tau 0.06 --rot-search 1 --rescue 3 --odom-stall 2
  --kp g_sig_turn=0.03` (see [options.md](options.md)). Deterministic: one run per log.

## Results

> The current numbers (rerun 2026-12-20, commit `17a7607`), the datasets with a ground-truth trajectory, the error
> definitions and the figures are in the [README](../README.md#benchmark-2-d-slam). The table below is the earlier published one.

Translation (cm) / rotation (deg), mean over all relations; the worst relation in brackets where known.

| log | relations | ours | Cartographer [H16] | graph mapping [K09] | RBPF, 50 particles [K09] | scan matching [K09] |
|---|---|---|---|---|---|---|
| intel | 2984 | **1.50 / 0.26** (9.7 cm) | 2.29 / 0.45 | 3.1 / 1.3 (22.9 cm) | 7.0 / 3.0 | 22.0 / 1.7 |
| aces | 1279 | **3.51 / 0.32** (37.1 cm) | 3.75 / 0.37 | 4.4 / 0.40 (34.7 cm) | 6.0 / 1.2 | 17.3 / 1.2 |
| mit-killian | 4677 | **2.74 / 0.32** (76.4 cm) | 3.95 / 0.35 | 5.0 / 0.50 (76.5 cm) | 12.2 / 0.8 | 165 / 2.3 |
| mit-csail | 1172 | 2.97 / 0.37 (56.8 cm) | 3.19 / 0.37 | **0.4 / 0.05** (9.6 cm) | 4.9 / 0.6 | 10.6 / 1.4 |
| fr079 | 1685 | **4.33 / 0.47** (22.2 cm) | 4.52 / 0.54 | 5.6 / 0.60 (45.9 cm) | 6.1 / 0.6 | 25.8 / 1.7 |

[K09] Kümmerle, Steder, Dornhege, Ruhnke, Grisetti, Stachniss, Kleiner: *On Measuring the Accuracy of SLAM Algorithms*,
Autonomous Robots 27(4), 2009, Tables 1–2. Their graph mapping and RBPF used scan matching as a preprocessing step to
improve the odometry (Table 1, footnote 1). [H16] Hess, Kohler, Rapp, Andor: *Real-Time Loop Closure in 2D LIDAR SLAM*,
ICRA 2016, Table II; tuned per data set by its authors ("various algorithmic parameters needed to be adapted").

## Caveats

- **Not a held-out test.** Our settings were developed while looking at these logs and their relations.
- **Their tuning, not ours.** The published baselines were configured by their authors; we did not re-run them under
  equal conditions (see below for our own runs).
- **Speed.** Cartographer reports 7–40× real time; ours runs at 1–6× real time on a desktop CPU with synchronous loop
  search. Worst cycles (100–600 ms) come from the loop search and the optimiser in the tracking thread.

## Back-end variants

Synchronous runs, the configuration above with `--odom-seed 0.1 --lc-bnb` (cm / deg):

| variant | intel | aces | mit-killian | mit-csail | fr079 |
|---|---|---|---|---|---|
| radius + overlap + place, Gauss-Newton | 1.49 / 0.26 | 3.50 / 0.32 | 2.76 / 0.32 | 2.81 / 0.37 | 4.31 / 0.46 |
| Scan Context only (`--lc-detectors sc`) | 1.75 / 0.28 | 7.12 / 0.35 | 3.86 / 0.35 | 3.10 / 0.36 | 4.44 / 0.48 |
| all four detectors | 1.51 / 0.25 | 3.50 / 0.32 | 2.75 / 0.32 | 2.81 / 0.37 | 4.30 / 0.46 |
| `--solver lm-pcg` | 1.50 / 0.26 | 3.51 / 0.32 | 2.81 / 0.32 | 2.83 / 0.36 | 4.29 / 0.46 |
| `--solver ceres` | 1.50 / 0.26 | 3.49 / 0.32 | 2.78 / 0.32 | 2.80 / 0.35 | 4.29 / 0.47 |

Scan Context (planar, our implementation) alone finds far fewer loops (none on aces); next to the uncertainty-driven
search it adds 23 of about 5100 accepted loops (21 on mit-killian: 2.76 → 2.75 cm). It would matter where drift outgrows the adaptive window or for
relocalisation, which these logs do not test. Ceres matches Gauss-Newton's accuracy with 10–20× less optimisation time.

## OpenLORIS-Scene (2-D laser, wheel odometry, ground truth)

cafe1-1 **4.8 cm**, cafe1-2 **5.5 cm** (trajectory error RMSE after a rigid fit; front end 5.5 / 6.6 cm, odometry
12.0 / 34.4 cm), without `--odom-tau`. Published "cafe" numbers (2DLIW-SLAM, Cartographer, GMapping: 17.0–17.6 cm)
use another protocol. Details, the ground truth's frame and the download: [openloris.md](openloris.md).

## Our own baseline runs

### GMapping (OpenSLAM source, `gfs_nogui`)

fr079, 50 particles; the best particle's path at every scan (`tools/analysis/gmap2tum.py`: the filter's pose at each
update, odometry in between):

| odometry fed to GMapping | settings | result |
|---|---|---|
| the log's wheel odometry | near the defaults (updates every 1 m / 0.5 rad) | 124.7 cm / 6.05° |
| the log's wheel odometry | updates every 0.2 m / 0.1 rad, low motion noise | 49.6 cm / 1.32° |
| our front end's scan-matched poses (`tools/analysis/clf_with_odom.py`) | as above | **4.58 cm / 0.94°** |

With scan-matched odometry, as the published RBPF used, GMapping is at the published level (6.1 cm); with the raw
wheel odometry it does not close the loops. The gap is the odometry, not the filter.

### Cartographer ([cartographer-dev](https://github.com/waxz/cartographer-dev))

Runs since December 2026, with one configuration for wheel odometry without an IMU and the odometry from our odometry module: intel
2.3, aces 3.8, fr079 5.2, mit-killian 131, mit-csail 214 cm; with online correlative matching 5.7, 12.4, 4.3, 18.4, 4.5 cm. The earlier
verdict here, "not reproducible", had causes on our side (motion filter off, memory freed at exit while still in use, unchecked
odometry, intel's scans out of order) and in Cartographer's defaults (without an IMU the predicted heading is one scan late, and
the matcher keeps it). Details are in that repository's README. The comparison uses the published numbers.

## Why mit-csail was failing, and the fix

With the same SLAM on its original odometry mit-csail scored 19.9 cm. Its odometry freezes while the robot moves
(catch-ups of up to 0.94 m and 86° after a 1.1 s freeze); on the other logs freezes happen only when the robot stops.
The front end trusted the frozen readings (the robot "not moving") and then the whole missed motion at once. With
`--odom-stall 2` a frozen increment and its catch-up get a weak prior (the scan match decides): the front end's worst
short-term heading error goes from 70° to 3.9°. A wrong big loop then remained (two matches sliding 8 m along a corridor
agreed with each other); corridor matches and the free-side check prevent it: **2.97 cm**. Graph mapping's 0.4 cm on this
log stays out of reach.

## Odometry stream, one back-end step, no FMA contraction (December 2026)

Same configuration, built with `-ffp-contract=off` and the unified back-end step, on inputs that carry the odometry
stream (`ODS1`; see [odometry_sync_and_threads.md](odometry_sync_and_threads.md)). Translation (cm) / rotation (deg).

| log | committed code | unified step, no contraction | + odometry stream |
|---|---|---|---|
| intel | 1.51 / 0.26 | 1.51 / 0.26 | 1.51 / 0.26 (stream rejected: stamped on arrival) |
| aces | 3.48 / 0.32 | 3.48 / 0.33 | **3.43 / 0.31** |
| mit-killian | 2.76 / 0.32 | 2.75 / 0.32 | **2.61 / 0.29** |
| mit-csail | 2.97 / 0.38 | 3.00 / 0.37 | 3.00 / 0.37 (no odometry messages) |
| fr079 | 4.34 / 0.46 | 4.31 / 0.46 | **4.29 / 0.45** |

intel's rows are on scans sorted by stamp, which interleaves them (its stamps are up to 2.9 s off and step back). Since 23 December 2026
`freiburg_reader.py` rebuilds that log's clock from its 10 Hz message count; the stream is then accepted (τ −0.13 s), and the
result is 1.5 cm / 0.25° (worst 11 cm, 3.0°): the same.

The "committed code" column is the Dec 18 binary rerun now. The table above has the earlier published values, which
differ in the last digit.

## Reproduce

```
for ds in intel aces mit-killian mit-csail fr079; do
  cpp_frontend/build/ct_frontend data/$ds/scans_odom_imu_bt.bin $ds.tum --slam --lc-adaptive --lc-degenerate \
      --lc-free-side --odom-tau 0.06 --rot-search 1 --rescue 3 --odom-stall 2 --kp g_sig_turn=0.03
done
python tools/analysis/compare.py "ours:intel=intel.tum" "ours:aces=aces.tum" "ours:mit-killian=mit-killian.tum" \
    "ours:mit-csail=mit-csail.tum" "ours:fr079=fr079.tum"
```

`compare.py` expects the relation files under `/mnt/disk-1/datasets/freiburg/raw/` (edit `RAW` at its top).
