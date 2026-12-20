# A shared odometry module for SLAM and localization (design and prototype, December 2026)

**Proposal.** One module owns the robot's motion sensors. It reads the wheel odometry and, when present, an IMU. It
checks them, fuses them, and answers one question for every consumer: *how did the robot move between t₀ and t₁,
how sure are we, and is anything wrong?* The SLAM front end, our localizer, the GICP / ICP / AMCL baselines and the
viewer all use the same answer.

Prototype: `scripts/odometry.py` (Python, tested: `tests/test_odometry.py`), used by `localize.py --odom module`.

## Why

| problem seen | where it lives today |
|---|---|
| CARMEN scans carry stale odometry (aces: 80 ms typical, 2.9 s at a log gap) | `ct_frontend` reads the stamped stream (`ODS1`, [odometry_sync_and_threads.md](odometry_sync_and_threads.md)); the localization baselines read the stale per-scan pose |
| odometry freezes and catch-ups (mit-csail), timing jitter in fast turns (aces) | `ct_frontend` options `--odom-stall`, `--odom-tau`, `--odom-seed`: C++ inside the SLAM front end only |
| the IMU is used only through a recording's own EKF (Stata `/robot_pose_ekf`) or the simulator's fusion | `stata_reader.py`, `map_sim.py`: offline, per dataset |
| Stata's IMU mounting rotation from tf has the wrong sign for yaw | nowhere: nothing checked it |
| GICP lost the robot in an aces spin and slid 5.7 m along a corridor | the baselines have no odometry checks and no motion prior |

Each consumer re-solves the same problems, or does not solve them at all.

## Measured: the odometry the localizers get

The motion over 1 s compared with a reference: heading error (p50 / p95 / max in degrees), translation error
(p50 / p95 in cm), and heading drift per metre. The reference is the ground truth (Stata) or our SLAM trajectory
(aces, which has no ground truth).

| data | source | heading 1 s | translation 1 s | °/m |
|---|---|---|---|---|
| aces | pose embedded in each scan (what GICP / ICP / AMCL used) | 0.145 / 2.58 / 15.8 | 1.24 / 6.89 | 1.84 |
| aces | module: stream at the scan stamp | 0.231 / 3.04 / 56.9 | 1.09 / 6.56 | 2.42 |
| aces | **module: stream at t + τ (τ = −0.10 s)** | **0.110 / 1.02** / 54.1 | **1.01 / 5.73** | **1.04** |
| Stata real | wheels | 0.216 / 0.66 / 1.3 | 0.91 / 2.26 | 0.54 |
| Stata real | the robot's EKF (`robot_pose_ekf`, wheels + IMU) | 0.155 / 0.39 / 2.0 | 0.90 / 2.19 | 0.37 |
| Stata real | **module: wheels + gyro** | **0.078 / 0.35** / 2.1 | **0.88 / 2.16** | **0.25** |
| Stata sim | wheels | 0.165 / 0.58 / 1.1 | 1.10 / 7.64 | 0.50 |
| Stata sim | the simulator's wheels + IMU | 0.149 / 0.38 / 0.7 | 1.09 / 7.52 | 0.39 |
| Stata sim | module: wheels + gyro | 0.150 / 0.41 / 0.8 | 1.09 / 7.63 | 0.40 |

- **Timing is half the error on aces.** Interpolating the stream at the scan stamp plus the time offset τ cuts the
  p95 heading error by 2.5×. Without τ it is *worse* than the embedded pose. So τ has to be known: it is part of the
  module, not an afterthought. The 54° maximum is the 3 s log gap, and the module flags it as a gap.
- **The gyro beats the robot's own EKF** on real Stata: 0.25 against 0.37 °/m. That holds only after the module's
  check found the gyro's sign wrong. The tf gives `body_R_imu = diag(−1, 1, −1)` (IMU upside down), but the raw z rate
  matches the wheels: gain −0.998 against the wheels with the tf applied. Taken as given, the fusion was 16 °/m. The
  check compares the gyro's turn with the wheels' over 1 s windows and corrects a sign error.
- **Gyro bias** is measured whenever the wheels report no motion for ≥ 1 s: 0.0026 rad/s on real Stata (9°/hour).

## Measured: localization with the module (aces, your map, against the SLAM trajectory)

| method | odometry | p50 | p95 | max | > 30 cm |
|---|---|---|---|---|---|
| GICP | embedded | 1.14 cm | 10.7 cm | 571 cm | 1.98 % |
| GICP | module (τ = −0.10) | 1.09 | 9.7 | 571 | 2.22 % |
| GICP | module + corridor remap (`--degen-ratio 0.02`, now the default) | 1.08 | 14.1 | **40** | **0.42 %** |
| ICP | embedded | 1.18 | 5.97 | 96 | 0.22 % |
| ICP | module + corridor remap | 1.14 | 5.86 | 96 | 0.20 % |
| AMCL, tuned | embedded | 3.91 | 11.8 | 50 | 0.03 % |
| AMCL, tuned | module | 3.82 | 11.9 | **21** | 0.00 % |

The simulated Stata world is unchanged (GICP / ICP 0.32 cm p50).

- **Better odometry alone helps little** when scans are good. GICP and ICP needed fewer heading rescues (6 → 0,
  3 → 1), and AMCL's worst error halved.
- **Where odometry decides is where scans cannot.** The 5.7 m slide was a corridor: the scan fits well anywhere along
  it (fit 0.83). The match's translation information has a weak / strong ratio of 0.008 there, against a median of
  0.17. Taking the along-corridor position from the odometry (what `ct_frontend --degen-remap` does) cuts the worst
  error from 571 to 40 cm. The cost is p95 10.7 → 14.1 cm, because along corridors the result now follows the
  odometry's drift. With a proper prior (the module's covariance in the match) instead of a hard switch, both would
  improve; that is the next step for the baselines.

## Architecture

```
 wheel driver ──► sensor.odom  (stamped pose or ticks)  ┐
 IMU driver   ──► sensor.imu   (stamped gyro, accel)    ├──►  ODOMETRY MODULE  ──►  odom.motion (broadcast)
                                                         ┘    checks, fusion,        stamped pose, 3x3 covariance,
                                                              τ, bias, flags          flags; odom.health (1 Hz)
                                                                   │
                     ┌──────────────────────┬─────────────────────┼──────────────────────┐
                     ▼                      ▼                     ▼                      ▼
              SLAM front end         our localizer          GICP / ICP / AMCL        web UI (Odometry
           (motion prior, deskew,   (--loc-map)              (prediction, prior,      panel: rates, gaps,
            degeneracy remap)                                 rescue on flags)        τ, bias, slip, gain)
```

- **One library, two front doors.** A header-only C++ library (`odometry.hpp`: the same algorithms as the prototype)
  is linked into `ct_frontend` (SLAM and `--loc-map`). The fastmq odometry node (`process_split.md`) is the same
  library in a small process. Python consumers use the node's topic, or the prototype offline.
- **The query is causal.** `motion(t0, t1)` uses only messages that have arrived (as the stream code in `ct_frontend`
  does today). A late message corrects the next query and does not rewrite the past.
- **What moves out of `ct_frontend`:** the stream interpolation, the covariance model, `--odom-tau`, `--odom-stall`,
  the freeze and catch-up logic. The registration-specific parts stay: `--odom-seed` (re-register from both end
  poses) and `--degen-remap` (they need the scan).
- **Inputs it should accept:** an odometry pose (what our datasets have), wheel encoder ticks with the kinematic
  parameters (left / right wheel radius and track, estimated online from the gyro and the scans when they are
  wrong), and an IMU (yaw rate now; acceleration for slip detection later).

## Checks (prototype: `Odometry.report()` and per-interval flags)

| check | rule | on our data |
|---|---|---|
| stream | rate, gaps > max(0.5 s, 3 × median), out-of-order stamps | aces: 5.6 Hz, 2 gaps; intel: 602 out of order (from `odom_sync.py`) |
| frozen | zero increment while the gyro turns, or before a catch-up | mit-csail freezes |
| catch-up | > 2 m/s or > 3 rad/s | aces gap, mit-csail releases |
| slip | wheel and gyro turn rate differ by > 0.3 rad/s | Stata with the wrong gyro sign: 1,442 intervals; after the correction: none |
| gyro gain | regression of the wheels' turn on the gyro's over 1 s windows | Stata real −0.998 (sign error, corrected), sim +0.994 |
| gyro bias | median rate while still for ≥ 1 s | Stata real 0.0026 rad/s |

Flagged increments get 25× the variance (wide, never dropped) and, in GICP / ICP, start a heading rescue.

## C++ port (`cpp_frontend/odometry.hpp`, December 2026)

Header only, no dependencies. `ct_frontend` (SLAM and `--loc-map`) uses it in place of its private odometry stream;
`odom_tool` runs it on a scan file (report and per-scan odometry with covariance); scan files can carry the gyro as
an `IMU1` block (`run_cpp.export(..., imu=True)`).

- **Same results without a gyro.** The benchmark configuration gives byte-identical trajectories before and after on
  aces, intel, fr079, mit-killian and Stata.
- **Full 3×3 covariance per increment.** It keeps the stream model's terms (motion or the messages' own covariance,
  timing, bracketing, extrapolation) and, with the gyro, its heading term and the heading–translation correlation
  the fusion introduces. Against exact truth (simulated Stata) it is conservative: the median one-scan NEES is 0.5,
  where a calibrated covariance gives 2.37.
- **Online estimation, causal.** The gyro's gain and sign come from 1 s windows; the gyro is used once 10 windows
  agree (real Stata: the first ~600 of 8,141 increments are wheel only). The bias comes from still periods (trimmed
  by 0.2 s at each end), else from the regression on the wheels; the latter is biased when the wheels drift
  (simulation: −0.0007 found against −0.0027 rad/s true).
- **Agrees with the prototype:** real Stata gain −0.998 (sign corrected), heading error 0.35° p95 over 1 s,
  0.25 °/m.

SLAM on Stata (median error after a rigid fit to the ground truth):

| real Stata | median |
|---|---|
| robot EKF, per scan (as before) | **3.86 cm** |
| robot EKF, stream model | 5.29 cm |
| wheels, stream model | 5.11 cm |
| wheels + gyro, stream model | 4.97 cm |

Within the stream model the gyro is the best source. The stream model itself costs about 1.4 cm on Stata: its
covariance is the matcher's odometry prior, and Stata's dense scans are better than the odometry, whose errors are
correlated over time. Making that prior weaker for dense scans (or estimating the gyro bias against the matcher) is
the next step before the gyro is on by default.

## Next steps

1. **τ inside the module.** Estimate it online against the gyro (when there is one) or the scan matcher's heading
   increments (as `odom_sync.py` does offline, and the online time offset in `ct_frontend`). The embedded pose is
   better than the stream until τ is known.
2. **C++ port** (`odometry.hpp`) and `ct_frontend` on it, which removes its private copy. Validate that the Freiburg
   relation scores do not change, and that Stata improves with the gyro.
3. **A motion prior in the baselines** from the module's covariance (one information-weighted step after the match)
   instead of the hard corridor switch.
4. **The viewer:** an Odometry panel (the report and the flags along the trajectory), and the Loc tab's choice of
   odometry source.
5. **Encoder input** and online calibration of the wheel parameters, for robots that publish ticks.

## Reproduce

```
python scripts/odometry.py <scans_odom_imu_bt.bin> [--data data.npz] [--tau -0.10] [--ref ref.tum]
python scripts/localize.py <scans.bin> <map_dir> out.tum --method gicp --init 0 0 0 --odom module --odom-tau -0.10 \
    [--odom-data data.npz] [--degen-ratio 0.02]
```
