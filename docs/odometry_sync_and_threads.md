# Real-time odometry and a deterministic back end

> **Update (December 2026):** the coupled back-end modes described in section 3 (free `--async` and `--async-delay D`) are retired. The back end is now decoupled ([decoupled_backend.md](decoupled_backend.md)): synchronous and `--async` give the same result, and the tracker never waits for it. Section 3 records how we got there.

December 2026. This note covers two changes to `ct_frontend`, the reason for each, how each was validated, and what we learned
along the way.

1. **Odometry stream.** Each scan's odometry is built at run time from the stamped odometry messages. The pose is
   interpolated at the scan stamp plus an online time offset, and every increment carries a full covariance.
2. **One back-end step.** Synchronous and asynchronous runs execute the same step function. With
   `--async-delay D`, the asynchronous run gives the same result every time; with D = 0 it gives the synchronous
   result.

Options: [options.md](options.md). Benchmark: [benchmark.md](benchmark.md).

> **intel (23 December 2026):** the text below rejects intel's odometry stream. Its messages are regular (10 Hz) and only the stamps are
> wrong; `freiburg_reader.py` now rebuilds the clock from the message count, and the stream is used.

## 1. How it started: a "random drift" in the viewer

In the replay of an aces run, the red live scan at the west end of the bottom corridor jumped off the map. The viewer
was showing correctly what the front end sent; the front end was wrong:

- Scan 2945 had zero correspondences, so its pose was the odometry prediction. That prediction was 54° off.
- The CARMEN `FLASER` line carries the last `ODOM` message received **before** the scan, not the pose at the scan
  stamp. The log also has a 3.0 s gap there (2944 → 2945) while the robot turns on the spot. So the scan at
  613.04 s carried odometry stamped 610.13 s, and the next scan carried the whole turn (−61° in 0.16 s).

How stale the scan-embedded odometry is in each log (`scripts/odom_sync.py`; the age is the scan stamp minus the stamp of
the `ODOM` message it carries):

| log | embedded odometry | age at the scan | stamp-offset estimate τ from lidar odometry |
|---|---|---|---|
| aces | the last `ODOM` before the scan | 80 ms typical, 2.9 s maximum | −0.10 s |
| fr079 | already interpolated by the logger | ±10 ms | −0.14 s |
| intel | the last `ODOM` before the scan; the stream is bursty (602 out-of-order stamps) | up to 1.1 s | 0 |
| mit-killian | an `ODOM` stamped about 0.6 s **after** the scan | −0.6 s | −0.02 s |
| mit-csail | no `ODOM` messages | — | — |

Scored on the relations, interpolating at the scan stamp plus τ halves the odometry's heading error (mean per relation):

| log | embedded | interpolated at t + τ | lidar odometry (no odometry used) |
|---|---|---|---|
| aces | 0.85° | 0.45° | 2.3° |
| mit-killian | 1.19° | 0.47° | 1.3° |
| fr079 | 2.29° | 0.95° | 10.3° |
| intel | **1.37°** | 1.61° | 5.0° |

On intel, interpolation is worse because its stream is bursty. Lidar odometry on its own is too noisy to judge
single scans. Averaged over hundreds of turns, though, it finds τ.

## 2. The odometry stream

### Input

The scan file can carry an optional `ODS1` block after the per-scan odometry: every odometry message with its own
stamp, the laser's pose in the odometry frame, and an optional covariance per message.

- Files without the block read as before.
- `freiburg_reader.py` keeps the `ODOM` lines (carried to the laser by the `FLASER` laser offset), and
  `run_cpp.export` writes them.
- `--no-odom-stream` ignores the block.
- **Plausibility check at load.** Consecutive messages that imply more than 2 m/s or 4 rad/s (1 cm / 0.01 rad slack)
  have stamps that cannot be when the poses were taken. Above 5 % of such pairs, the stream is rejected and the
  per-scan odometry used; the run summary reports `odom_stream_rejected` (`--odom-plausible vmax wmax fraction`).

### Causal query (what a live system knows)

For the sweep from tᵢ to tᵢ₊₁, only messages stamped up to tᵢ₊₁ + τ + `--odom-wait` have arrived. `OdomStream::at`
returns the pose at tᵢ + τ and at tᵢ₊₁ + τ:

- **interpolated** between the two messages that bracket the stamp;
- **extrapolated** past the newest message at constant velocity, for at most `--odom-extrap-max` (0.5 s).

With `--odom-wait 0` nearly every sweep end is extrapolated, because the next odometry message has not arrived yet.
That is the honest live case.

### Covariance (no data dropped)

Each increment's 3×3 covariance (body frame: along, sideways, heading) is the sum of four terms:

| term | value |
|---|---|
| motion | the noise model (`sig_lon`, `sig_lat`, `sig_rot`), or the messages' own covariances summed over the messages spanned |
| timing | σ_τ² (v_a v_aᵀ + v_b v_bᵀ), with `--odom-sig-time` 0.02 s and the velocity at both ends |
| bracketing | (a G² / 24)² per end. G is the interval between the bracketing messages, and a the acceleration bound (`--odom-accel` 1 m/s², 2 rad/s², taken as 3σ). Small at the stream's own rate, large across a log gap |
| extrapolation | (a h² / 6)² per end, where h is the time past the newest message |

The ct matcher weighs the odometry residual by the inverse of this matrix (`MatchReq::odom_info`). The heading
search uses its heading σ.

A stalled reading (`--odom-stall`) keeps its mean and gets a wider covariance. The old code replaced it with the last
motion. Across aces' 3 s gap the heading σ reaches about 150°, so the scan match decides that step.

### Late correction

When a message arrives late, the next sweep re-reads its start pose with the newer messages. The prediction and its
continuity anchor then move by the difference from what was predicted (`os_corr`).

Without this, the stream made aces fail outright: 2.7 m mean error, 95 m maximum. The 2.8 s extrapolation across the
gap had put scan 2945 about 170° off, and the late message never corrected it. With the correction, scan 2945
registers (138 correspondences). Front end alone: 6.8 → 5.9 cm, maximum 91 → 65 cm.

### Online time offset

Every 25 scans, the front end looks for the τ that best matches the odometry's heading increments to the registered
scan-to-scan increments over the last 400 well-registered scans:

- the search covers ±0.3 s around the current τ, with a damped update;
- it uses only messages that have arrived by then;
- it needs at least 1 rad of turning in the window.

Result on aces: τ = −0.087 to −0.10 s against the offline −0.10.

One pitfall here: Freiburg beams carry no time, so a sweep's end pose follows the odometry prior exactly. The registered
motion is therefore between consecutive scans' **start** poses (`b[i] − b[i−1]`), not `e − b`. The first version
compared `e − b`, and its cost was zero for every τ.

## 3. The back end: one step, three ways to run it

### What other frameworks do

| framework | front end ↔ back end | deterministic? |
|---|---|---|
| Cartographer | FIFO work queue on a thread pool; optimise every N nodes; nodes added during a solve are moved by the old-to-new correction | no: a new node reads the current correction when it is added, which depends on whether the solve has finished |
| ORB-SLAM3 | tracking, local mapping and loop closing are free-running threads that poll queues with sleeps and stop each other with abort flags | no, and there is no sequential mode |
| slam_toolbox | "sync": every scan is queued and processed; "async": scans are dropped when busy | neither mode makes the thread hand-off deterministic |

### Ours before

`--async` applied a job at the first keyframe after the worker happened to finish (`wait_for(0)`). It launched the
next job when the worker happened to be free, and dropped old due keyframes when behind (`lc_async_batch`). All three
depend on timing.

The asynchronous job had also drifted from the synchronous code:

- it checked the optimisation rule only at launch;
- after a big loop it optimised a second time.

On aces with the viewer's options, free `--async` failed in 2 of 3 runs (1.2 m mean error, 42 m maximum).

### Now

`KeyframeMap::step` takes a snapshot and does the loop search at each due keyframe, the spreading of big loops, and the
optimisation rule. `apply()` writes its result back. A step is due when the search is scheduled (`cur % lc_every == 0`),
or when an optimisation is pending and `opt_every` keyframes have passed.

| mode | where the step runs | when its result is applied |
|---|---|---|
| synchronous | inline | at once |
| `--async-delay D` | on the worker | exactly D keyframes later; the tracker waits there if the worker is not done. One step at a time, nothing dropped |
| `--async` (free) | on the worker | when it happens to finish (kept for comparison; timing-dependent) |

The step reads only its snapshot, plus keyframe records that do not change after they are written. The loop search's
scratch map is `reset()` (its buckets released), so its result does not depend on the map's history.

### Validated (benchmark options, aces unless noted)

| check | result |
|---|---|
| sync vs `--async-delay 0` | byte-identical |
| `--async-delay 3`, run 1 vs run 2 | byte-identical (3.5 cm) |
| new sync vs old sync: fr079, mit-csail | byte-identical |
| new sync vs old sync: aces | byte-identical once built with `-ffp-contract=off` (now the default) |
| OpenMP 12 vs 2 threads | byte-identical |

## 4. Benchmark

Synchronous, benchmark options, 2 OpenMP threads per process. Translation (cm) / rotation (deg), mean over all
relations; the worst relation in brackets.

| log | before (committed code) | now: unified step, `-ffp-contract=off` | now + odometry stream | stream |
|---|---|---|---|---|
| intel | 1.51 / 0.26 (9.8 cm, 3.0°) | 1.51 / 0.26 (10.2 cm, 3.3°) | 1.51 / 0.26: stream rejected, per-scan odometry | 59 % implausible pairs |
| aces | 3.48 / 0.32 (37.1 cm, 3.4°) | 3.48 / 0.33 (37.1 cm, 3.5°) | **3.43 / 0.31** (41.3 cm, **2.0°**) | τ −0.090 s |
| mit-killian | 2.76 / 0.32 (76.1 cm, 5.2°) | 2.75 / 0.32 (76.8 cm, 4.9°) | **2.61 / 0.29** (75.7 cm, **3.0°**) | τ −0.015 s |
| mit-csail | 2.97 / 0.38 (56.4 cm, 4.6°) | 3.00 / 0.37 (56.4 cm, 4.6°) | 3.00 / 0.37: no `ODOM` lines | — |
| fr079 | 4.34 / 0.46 (22.5 cm, 5.1°) | 4.31 / 0.46 (21.3 cm, 5.5°) | **4.29 / 0.45** (22.6 cm, 5.3°) | τ −0.135 s |

- **Unified step and `-ffp-contract=off`:** the same results to within last-bit effects (≤ 0.03 cm mean).
- **Odometry stream, where the log has usable stamps:** better on all three logs.
  - mit-killian improves most: 2.75 → 2.61 cm, and the worst heading 4.9 → 3.0°.
  - aces: 3.48 → 3.43 cm, worst heading 3.5 → 2.0°.
  - fr079: 4.31 → 4.29 cm.
- **Cost:** stream runs take 10–60 % longer (intel's rejected stream run included).
- **Async** (the viewer's mode) is where the stream matters most. On aces with the viewer's options, the original
  input failed in 2 of 3 free `--async` runs, while the stream gave 3.3 cm in 3 of 3.
- **intel's stream failed before the plausibility check:** 608 cm mean, 166° worst. Its `ODOM` messages are stamped on
  arrival in bursts (61 % of consecutive messages under 5 ms apart while moving). Interpolating between them puts poses
  at the wrong times. The check now rejects that stream at load (`--odom-plausible`), and the run falls back to the
  per-scan odometry; the trajectory is byte-identical to the original input's.

## 5. Lessons learned

1. **Check the producer's data before blaming the display.** The viewer drew what the front end sent; the recorded
   event already held the bad scan. Comparing the event's pose with the front end's own trajectory (scan end vs scan
   start) found the cause in minutes.
2. **"Odometry at the scan" is a claim to verify.** The same log format meant three different things in three logs:
   sample-and-hold, interpolated, and 0.6 s in the future. Read the raw stamps.
3. **A covariance is not enough when the mean is wrong.** Extrapolating 2.8 s across a gap produced a 170° wrong mean.
   The large covariance did not save the run, because the continuity anchor pinned the next scan to the wrong
   prediction. A live system has to correct the prediction when the late message arrives, and cap how far the mean
   extrapolates.
4. **Validate against the configuration that matters.** The stream passed with the viewer's options (async, more
   detectors), then failed the synchronous benchmark options. A claim in `options.md` ("scan 2945 fixed") was written
   from one configuration and was wrong for another; it was corrected after the check.
5. **Async is not inherently non-deterministic; free-running hand-offs are.** Polling for readiness makes results
   depend on CPU load. Fixed launch and apply points, with the tracker waiting at the apply point, make them depend on
   D only. Cartographer and ORB-SLAM3 accept the non-determinism; we did not need to.
6. **One step function, not two copies.** The two copies had drifted: optimisation timing, and a double optimisation
   after big loops. Running sync as "the step, applied at once" makes divergence impossible.
7. **`unordered_map::clear()` keeps the bucket count.** Iteration order, and so floating-point summation order, then
   depends on the map's history. Scratch maps that must give history-free results need `reset()`.
8. **Floating-point contraction breaks byte-level comparisons.** GCC fuses `a*b + c` into FMA by default, depending on
   inlining. The same arithmetic in `spread()` and `spread_on()` gave last-bit differences, which SLAM amplified to
   2.7 cm and one optimisation fewer. `-ffp-contract=off` removes this. A hypothesis that looked right (the scratch
   map) was tested with a probe build and rejected before this was found.
9. **Check the stamps, not just the values.** intel's odometry messages are stamped on arrival in bursts. Their poses
   are fine, but their times are not, and interpolating made the run fail (6 m). A load-time plausibility test (implied
   speed and turn rate between consecutive messages) separates it cleanly: 59 % implausible against 0 % on the other
   logs. Rejecting the stream and saying so beats using it with a covariance.
10. **Oversubscription hides as "slow".** Each process starts one OpenMP thread per core. Six processes on 12 cores made
   a 70 load average, and runs took 45–90 minutes instead of 2–10. Set `OMP_NUM_THREADS` when running several jobs.
11. **`pkill -f pattern` can kill its own shell** when the pattern appears in its own command line (twice in this
    work). Kill by PID from a filtered listing.

## Reproduce

```
python3 scripts/freiburg_reader.py raw/aces.clf aces          # data.npz with the odometry stream
python3 -c "import sys; sys.path.insert(0,'cpp_frontend'); from run_cpp import export; from pathlib import Path; export(Path('aces'))"
OMP_NUM_THREADS=2 cpp_frontend/build_ceres/ct_frontend aces/scans_odom_imu_bt.bin aces.tum <benchmark options> [--async-delay 3]
python3 scripts/eval_relations.py raw/aces.relations aces.tum:ours
python3 scripts/odom_sync.py raw/aces.clf lidar.tum lidar.diag  # offline: τ and odometry sources against lidar odometry
```

## Open

- Per-message covariance from real sensors (the `ODS1` block supports it; the Freiburg logs have none).
- IMU and wheel encoders as further stamped streams, through the same causal query.
- `--odom-wait` > 0: wait briefly for the bracketing message instead of extrapolating (trades latency for accuracy).
- The viewer still runs free `--async`. Switching it to `--async-delay` gives reproducible live runs.
