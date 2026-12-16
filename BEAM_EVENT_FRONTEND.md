# Beam-event local mapping front end: idea and feasibility

## Idea, restated

Today the front end consumes a *scan*: 1 080–1 440 beams are bundled, assigned one pose (or one
constant-velocity deskew) and matched as a batch. The proposal is to treat each beam as an **observation
event** `e = (t, angle, range, valid)` and make everything downstream event-driven:

1. **State.** A continuous-time pose (here SE(2) plus velocity) with covariance, propagated to
   each beam's own timestamp. No scan boundary, no deskew step, no "scan pose".
2. **Update.** Each beam is a scalar constraint (endpoint on the map surface) with its own gate and
   noise model; sequential Kalman updates are equivalent to a batch update for the linear case, so
   cost is O(1) per beam.
3. **Map.** Each beam writes two kinds of evidence: the endpoint (occupied) and the ray segment (free
   space), weighted by the *current pose covariance*, so uncertain beams blur the map instead of
   corrupting it. The submap is a probabilistic field (grid / distance field / Gaussians).
4. **Output to the back end.** Each submap carries its pose covariance, and keeps the ray evidence,
   so a loop closure can be checked against free space as well as against endpoints.

Why: it removes the deskew approximation, lets noisy beams be gated individually, and gives the
back end the free-space evidence it currently lacks (the bottleneck found in this folder is false loop
closures, which are endpoint matches shifted by one rack pitch).

## What exists already (not novel by itself)

Search results (abstract-level only, not full papers; arXiv IDs from search snippets):
- Per-point continuous-time estimation in 3-D: [CTE-MLO](https://arxiv.org/html/2408.04901v1) (each point queries a GP trajectory at its timestamp, with a Kalman filter), [RESPLE](https://arxiv.org/pdf/2504.11580v2) (B-spline + iterated EKF), a [point-wise LIO](https://isprs-archives.copernicus.org/articles/XLVIII-4-W10-2024/29/2024/isprs-archives-XLVIII-4-W10-2024-29-2024.pdf) using an iterated EKF, [asynchronous multi-LiDAR with per-point uncertainty](https://arxiv.org/pdf/2305.16792).
- GP motion priors and continuous-time distance fields: [Burnett et al.](https://arxiv.org/pdf/2402.06174), [2Fast-2Lamaa](https://arxiv.org/pdf/2410.05433), GPTR, a [spline/GP survey](https://arxiv.org/html/2411.03951v2).
- Ray-free or Gaussian map representations: [D-Map](https://arxiv.org/pdf/2307.08493), [GMMap](https://arxiv.org/pdf/2306.03740), [Splat-LOAM](https://arxiv.org/pdf/2503.17491).
- Reference discrete design: [FAST-LIO2](https://arxiv.org/pdf/2107.06829) (one iterated Kalman update per scan).

I found none that targets **2-D** lidar with per-beam updates for ground-robot fleets, or that uses the
beam/ray evidence to verify loop closures in repetitive scenes. That is the open space, but the
searches were shallow (a few queries, snippets only) and could miss a paper.

## Feasibility experiment 1: does per-beam updating work, and what does it cost?

`beam_event_feasibility.py`. Localisation in the known warehouse/rooms map (isolates the front end),
no IMU or odometry, start at the true pose, 1 500 scans (75 s), 1 440 beams at 20 Hz, true beam timing
(beam `j` measured at `t + j/N * dt`). Per-beam EKF (state x, y, θ, vx, vy, ω; constant-velocity model;
distance-field residual; per-beam χ² gate) versus scan-batch Gauss–Newton with Huber weights, with and
without constant-velocity deskew.

| noise level | scan batch, no deskew | scan batch + CV deskew | **per-beam EKF** |
|---|---|---|---|
| L1 skew, σ 2 cm | 2.70 cm (max 7.2) | 0.95 cm (max 8.6) | **0.26 cm (max 0.8)** |
| L2 σ 5 cm + 2 % outliers | 2.78 cm | 0.98 cm | **0.57 cm** |
| L3 σ 10 cm + 5 % outliers | 2.98 cm | 1.27 cm | **1.24 cm** (max 3.5 vs 9.2) |
| L0 (scan cast from one pose) | 0.31 cm | 2.64 cm | 4.15 cm |
| cost, python, 1 core | 3–5 ms/scan | 3–5 ms/scan | 25–35 ms/scan |

Reading: with the beam timestamps right, the event filter is 4–10× more accurate than un-deskewed
batch matching and about as accurate as deskewed batch at heavy noise, with much smaller peaks (the
deskewed batch is jerky because it feeds on its own noisy velocity estimate). On L0 it is worse, because
that data has no sweep, which shows the method depends on correct per-beam timestamps. The cost
(25–35 ms/scan, 1 440 scalar updates in Python) is above the 50 ms/scan budget only marginally; a
compiled implementation should be one to two orders of magnitude faster, but this was **not measured**.

Not shown: mapping (the map is given), loop closure, speed above 1 m/s, a real sensor timestamp model,
real data. The result says only that the estimator half is sound.

## Feasibility experiment 2: do ray (free-space) constraints help verify loop closures?

`freespace_check.py`. For 300 true and 300 false loop closures of the default run on the full
warehouse, the node's scan is placed at the pose each constraint implies, in the **true** map:

| | endpoint fit (share within 8 cm of a wall) | rays that cross an obstacle |
|---|---|---|
| true loop closures | median 1.00 | median 0.9 %, p90 2.2 % |
| false loop closures (4 m / 8 m shifts) | median 0.93, p10 0.67 | median 3.5 %, p90 10.9 % |

A test using both, set to keep 90 % of true loop closures, rejects 87 % of false ones. This is an
optimistic bound: it scores against the true map rather than the (noisy) submap, and it is one world.
It does show the aliased matches are *not* perfect (rack ends and the outer wall break the periodicity),
and that the free-space term adds separation beyond hits. It does not replace the odometry-based
gate (which reached 0.042 m ATE) when drift is small, but it is the piece that works without a good
prior.

## Risks

- **Timestamps.** Per-beam timing must be calibrated (real lidars give time-increment per beam; our sim
  supplies it exactly). Errors of a few ms translate to centimetres at 1 m/s.
- **Linearisation.** One beam has no curvature information; a single-pass EKF needs a good prior and
  may need iteration or a short window (fixed-lag smoother) when the robot turns fast.
- **Map consistency.** In the experiment the map is given. An online map written by the same estimator
  risks self-confirmation; this is exactly what the back end must catch.
- **Compute at fleet scale.** Tens of thousands of updates/s per robot; needs compiled code (C++/Rust or
  vectorised blocks of beams between which the state is not reordered).
- **Novelty.** The per-beam estimator exists in 3-D. The defensible contribution is the 2-D
  ground-fleet setting plus ray evidence feeding loop-closure verification and submap covariance.

## Verdict

Feasible and worth a staged build, with the contribution aimed at the back-end interface rather than the
filter itself:

1. Port the per-beam EKF to a compiled implementation and measure latency (target < 5 ms/scan).
2. Build the map online (endpoint + ray evidence, covariance-weighted) and compare with Cartographer's
   local SLAM on rooms, warehouse and the real museum bag; metrics: ATE, wall thickness, ghost fraction.
3. Add ray-based verification to loop closure and test on the aliased warehouse against the gate and the oracle.
4. Test at 1.5–2 m/s, with timestamp errors, and on real data.

Stop criterion: if step 2 does not beat Cartographer's front end on wall thickness and ghost fraction
under skew and heavy noise, the front end gains nothing and only step 3 is worth keeping.

## Update: Cython implementation with odometry as the motion input

`beam_ekf/beam_ekf.pyx` (build: `cd beam_ekf && python3 setup.py build_ext --inplace`), test
`beam_ekf_test.py`. The state is now (x, y, θ) only; between beams the pose is propagated with the
causal odometry velocity (from consecutive odometry poses), then each beam is one gated scalar update
against the distance field. A scan whose odometry speed is below 2 cm/s and 0.02 rad/s skips the
per-beam propagation (static scan, no deskew). Same data as before (known map, 2 800 scans = 140 s,
rooms, start at the true pose), parameters qv = qw = 0.1, σ = 0.1, gate 6:

| level | dead-reckoning odometry error | per-beam EKF RMSE (max) | time |
|---|---|---|---|
| L1 skew, σ 2 cm | 27.6 m wheel / 1.7 m wheel+gyro | 0.24 cm (4.2) | 0.12 ms/scan |
| L2 σ 5 cm + outliers | same | 0.50 cm (4.3) | 0.12 ms/scan |
| L3 σ 10 cm + outliers | same | 0.98 cm (4.3) | 0.14 ms/scan |

- **Speed:** 0.12–0.15 ms per scan of 1 440 beams (about 90 ns per beam), versus 25–35 ms for the Python
  version: roughly 200× faster, and 350–400× below the 50 ms scan period. Taking every 2nd or 4th beam
  halves/quarters the time (L3: 3.16 / 3.41 cm vs 3.30 cm with the first, untuned parameters).
- **Odometry quality hardly matters** here: wheel-only and wheel+gyro inputs give the same result
  (their dead-reckoning errors differ by 16×), because the map updates absorb the bias. This is with
  a known map, which is the easy case.
- **Static skip:** for a parked robot (400 identical scans) the skip gives 1.0 cm drift versus 3.1 cm
  when per-beam propagation stays on, since process noise is injected on every beam otherwise. The
  speed difference is small (0.10 vs 0.11 ms/scan); the gain is stability, not time.
- **Tuning caveat:** the first parameters (qv = qw = 0.3, σ = 0.05) gave 0.52 / 1.47 / 3.3 cm (max 43 cm at
  L3); the table uses parameters chosen on this same data, so treat it as an upper bound. A process noise of
  1.0 or more, or a gate that is too loose, makes the filter lose lock for good (errors of 20–40 m): it
  has no recovery step, so a real system needs a relocalisation or a fallback to batch matching.
- **Still not tested:** an online map, loop closure, speeds above 1 m/s, real data, timestamp errors.
