# Root-cause analysis of lidar-inertial estimates (December 2026)

A workflow that turns "this estimate fails" into a measured cause, from the outside: it needs the recording, the
ground truth and the runs, not the estimator's internals. It is one command and writes a report:

```
python lio/tools/analyze.py lio/cases/ncd_stairs.json --out <dir>     # <dir>/report.md, report.json, figures
```

It grew out of one failure (GLIM on Newer College stairs, [glim_lessons.md](glim_lessons.md)). Configuration,
extrinsic, clock and data-path checks took a day and missed the cause. Two estimator-independent measurements found it
in seconds:
- **error by component:** it is vertical;
- **the scene's geometry:** almost no vertical information in the stairwell.

This note makes those steps systematic and evaluates them on the GLIM and FAST-LIO2 failures.

> **Two working systems a centimetre apart?** This workflow explains *failures*. For a gap use `lio/tools/gap.py` ([case](cases/gap_math_hard.md), [method](../cookbook/27-diagnosing-a-gap.md)).
>
> **Correction, 24 December 2026.** Drift per window was expressed in the ground truth's own orientation, which on Newer College is tilted by 0.5-1 deg and noisy. Vertical drifts of a few
> centimetres in reports before that date are the reference's, not the system's. The failures explained here (tens of centimetres) stand. `decompose()` now estimates the tilt and averages the noise.

> **New sensor or recording?** First `python lio/tools/checkup.py REC.lid`, then the [troubleshooting guide](../cookbook/30-troubleshooting.md).

## The workflow

| stage | question | how |
|---|---|---|
| 0 error gap | is there anything to explain? | **first, and cheap.** Each estimate's distance to the best one on the recording (m, ratio, and in units of the noise: the larger run-to-run spread, at least 3 % of the best ATE), and to its published value when the estimate gives `reference_ate_m`. A gap inside the noise is not a failure and is not diagnosed; a published value that is not reproduced points at the protocol (lever arm, alignment) before the estimator |
| 1 audit | is the recording sound? | timing, IMU coverage and saturation; the IMU-lidar clock offset and rotation **measured from the lidar's own rotation** (scan-to-scan GICP), each with a bootstrap precision; the ground truth's clock. Controls alongside |
| 2 accuracy | how bad, and is it real? | ATE over every run. The spread between runs is the estimator's own noise. Status: ok, degraded (1.5× the best), failed (3× and 0.1 m), diverged (20 % of the path). Differences beyond the spread among ok estimates are listed too |
| 3 localise | when, and in which component? | drift over 2 s windows, split into horizontal, vertical (world z), heading, tilt; failing windows above 3× the calm first 20 s |
| 4 describe | what is the scene doing there? | per frame, without any estimator: ranges and their shares, planar points, the translation information of the normals (Σ n nᵀ): weakest/strongest, vertical share. Motion and IMU jolt from the ground truth and the IMU. The front end's own counts (`state.csv`) when recorded. The controls' medians give "normal" |
| 5 attribute | what differs where it fails? | descriptors ranked by standardised difference (failing windows vs the rest), with correlation and the controls' value |
| 6 configuration against the data | is a setting wrong for this data? | each estimate's effective configuration (YAML / GLIM's JSON, the recording's extrinsic, extra arguments): the range cut-off's share of returns removed; matching resolution relative to the median range; the configured clock shift against the measured one; the rotation against the measured one |
| 7 differential | what did a change do? | pairs of one system's estimates: the configuration keys that differ (a swapped module is one change) and the outcome. **Each failure against its nearest better run** (fewest changes). **Each configuration flag tested**: the run that differs only there |
| 8 conclude | the causes, per system | descriptor → mechanism → knobs (a rule table, `RULES`). **Confirmed:** a run acting on a knob changed the outcome a lot, and no run acted on it without effect. **Supported:** shared by systems of different design, or the configuration contradicts the data. **Suspected:** otherwise. Causes confirmed by the same runs are merged into one, measured several ways |

Inputs: a case file (`lio/cases/*.json`) names the recording, the ground truth, the controls (recordings where the
systems work) and the estimates (folders written by `eval_ref.py`). Each such folder holds:
- `result.json`: the configuration and arguments;
- `run<k>/`: the trajectories;
- GLIM's effective configuration copy, and lio_ref's `state.csv`.

Cost: the first run computes the audits and per-frame scenes of the recording and the controls (about 4 min for three
Newer College sequences, cached). Every later report takes 2–5 s.

## Evaluation on the case studies

Three cases, 23 estimates, 69 runs: [stairs](#stairs) (13 estimates: every GLIM and FAST-LIO2 variant we ran) and two
negative controls. Is the automatic report what we concluded by hand?

| failure | manual conclusion | the report | match |
|---|---|---|---|
| GLIM on stairs, 7 failing variants (odometry GPU/CPU, full, paper-era settings, other extrinsic, IMU shift, near cut-off) | weak vertical constraint: steps smaller than the voxels | GLIM, cause 1, **confirmed**: `vertical_info_share` 0.072 where it fails (controls 0.325). Shared with FAST-LIO2: a property of the scene. Merged with degeneracy and few planar points. Confirmed by stock → fine voxels (2.19 → 0.05 m) and stock → adaptive (2.19 → 0.15 m) | yes |
| FAST-LIO2 stock on stairs (diverged) | its 4 m blind zone starves it | FAST-LIO2, cause 1, **confirmed**: matched points 46 where it fails. The range cut-off "removes 97 % of returns". Nearest better run: only `preprocess.blind` 4 → 1 differs; the flag test calls it decisive | yes |
| FAST-LIO2, `blind` 1 m (0.42 m, the best FAST-LIO2) | the same vertical weakness, survived | FAST-LIO2, cause 2: vertical information, shared with GLIM | yes |
| FAST-LIO2 with the dataset file's extrinsic (diverged) | knife edge: a 2–3 cm lever-arm change | nearest better run: only `mapping.extrinsic_T` differs | yes (as a differential; the mechanism "sensitivity to the lever arm" is not named) |
| FAST-LIO2 with the IMU shifted −56 ms (diverged) | a wrong clock correction | configuration against the data: the IMU is +8 ms off the lidar, −48 ms after the shift. Nearest better run: only the offset differs; the flag test calls it decisive | yes |
| GLIM with the IMU shifted −56 ms | the clock is wrong, but not the cause | the same flag, tested against the run without the shift (2.19 m against 2.01): **not what makes it fail** | yes |
| GLIM with a 1 m near cut-off | helps (0.7–1.7 m), not the cause | range flag tested: not what makes it fail | yes |
| stairs ground truth | stamped 50 ms early | audit: "ground truth stamped −50 ms off the lidar (scoring only)" | yes |
| quad-easy (negative control, 5 estimates) | nothing fails | 5 ok, no cause invented. Audit: IMU +22 ± 2 ms, under the threshold; ground truth +30 ms (scoring only) | yes |
| math-hard (negative control, 5 estimates) | nothing fails; adaptive voxels a little better, fine voxels a little worse | 5 ok. Differences beyond the run-to-run spread: adaptive (0.052–0.053) and stock better than fine voxels (0.068–0.072), with the keys that differ | yes |

**Against hand analysis:**
- The workflow reproduces every manual conclusion, including the two that need care:
  - a flag that is real but not the cause: GLIM's wrong IMU shift;
  - a scene property shared by two systems.
- It invents no cause where nothing fails.
- It finds in seconds what took a day by hand. Its first version found the cause too, but listed one cause three times,
  read GLIM configurations wrongly, counted contrary evidence backwards, and flagged a clock within its own noise. The
  evaluation on these cases is what fixed that.

### What it does not do (yet)

- **Confirmation needs the runs.** It confirms a cause only if someone ran the change. The next step closes the loop:
  for the top cause, generate configuration variants along its knobs (e.g. a finer voxel resolution), run them with
  `eval_ref.py`, re-analyse.
- **Mechanisms come from a small rule table.** A failure with a cause outside it is localised and described, and its
  differentials listed, but not named. Example: the dataset-extrinsic divergence is explained by "only
  `extrinsic_T` differs", without the words "lever-arm sensitivity". Each new case should add its rule.
- **Heuristic thresholds:** 3× the calm drift, 0.15 resolution / range ratio, 25 ms. They are stated in the report, and
  the precision of every measured quantity is shown. No correction is made for testing many descriptors; the effect
  sizes here (−1.4 to −3.5) are far from the margin.
- **No estimator internals beyond `state.csv`.** LioDiag (published live by lio_ref) would add the information
  eigenvalues the estimator itself saw.
- **Translation extrinsics are not measurable** from rotation rates. They are judged by differential runs only, and the
  report says so.

## Stairs

<a id="stairs"></a>Report: `<data>/eval/analysis/stairs/report.md` (made by the command above; figures beside it). Its
summary:

- 13 estimates: 1 ok, 1 degraded, 8 failed, 3 diverged.
- **Recording:** the ground truth is stamped −50 ms off the lidar (scoring only).
- **FAST-LIO2:** the front end matched few points; its input filters leave it starved. *Confirmed*: `preprocess.blind`
  4 → 1 m, ATE 3,470 → 0.42 m. Also: the scene constrains height weakly (shared).
- **GLIM:** the scene constrains height weakly. The surfaces seen are mostly vertical, and the steps are smaller than
  the matching resolution. *Confirmed*: voxels 0.25 → 0.1 m, ATE 2.19 → 0.05 m. Shared with FAST-LIO2: a property of the
  scene.

Files: `lio/tools/analyze.py` (the workflow), `lio/tools/diagnose.py` (audit, scene, explain), `lio/cases/` (the three
cases), `lio/tests/test_analyze.py` and `lio/tests/test_diagnose.py` (synthetic cases with known answers).

## Events and the web UI (an application of the tools)

`lio/tools/events.py` lists the moments worth looking at in a recording and a run on it, rather than explaining a
failure. Every detector compares a signal with itself: the median plus k times its MAD, with a floor. So a calm
recording gives few events, and a rough one is judged against its own roughness.

| source | events |
|---|---|
| IMU | jolt, fast turn, gap, saturation |
| lidar | frame gap, point drop, scene change, weak geometry (from `diagnose.py scene`) |
| wheel odometry | jump, stall while the IMU turns, gap |
| the estimate | pose jump off the constant-velocity prediction, rotation the gyro does not allow, speed spike, the front end's own flags, σ jump |
| against the ground truth | drift onset by component |

On the case studies:
- stairs with FAST-LIO2: 55 events. The stairwell's weak geometry (30.6–96.5 s) overlaps the front end's degenerate and
  few-matches flags, and the vertical drift starts at 21.6 s.
- the same recording with GLIM: the same weak geometry, with the vertical-drift onsets inside it. There are no estimate
  events: its trajectory has no jumps and it raises no flags.
- math-hard: the shaking at 146–160 s as six fast turns (190–270°/s), and the walks into smaller spaces.
- the MOLA fragment: two impacts and a wheel-odometry stall while turning.

**The viser-webui LIO tab** applies this:
- it runs FAST-LIO2, GLIM odometry or GLIM with its back end on a replay;
- it shows the ground truth from the start, and colours the live trajectory by its distance error;
- it scores every run.

**The Events tab** detects the events of a recording, optionally with one of its runs, and shows them on a timeline with
one lane per source:
- **Go to** moves the shown run's cursor to the event's scan;
- **Replay** plays the recording from a few seconds before it (`loader3d --start`), with any front end, and marks where
  the replay is on the timeline.
