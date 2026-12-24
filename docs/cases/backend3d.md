# Case: a 3-D back end that matches GLIM's global mapping

Follows [research_workflow.md](../research_workflow.md). Opened 24 December 2026. **State: stages 1–3 measured; milestone M1 failed, so the
stop rule applies: a new back end alone will not reach the target** (section "Result of stages 1–3"). Sections 0 to 5 are as planned before the
measurements; their numbers come from earlier runs ([lidar3d_slam/README.md](../../lidar3d_slam/README.md), [glim_lessons.md](../glim_lessons.md)).

## 0. Frame

**Question:** can our back end bring slam3d to the accuracy of GLIM with global mapping, on the same recordings and machine?

### Headroom (ATE RMSE, m)

| | our odometry | + our back end | GLIM, run here | GLIM, published | gap to close (run here) |
|---|---|---|---|---|---|
| quad-easy | 0.0703 | 0.0699 | 0.069 | 0.070 | about 1 mm |
| quad-medium | 0.0620 | 0.0608 | 0.0580–0.0582 | 0.059 | 3 mm |
| quad-hard | 0.0496 | 0.0498 | 0.0468–0.0484 | 0.043 | 1–3 mm |
| math-hard | 0.0543 | 0.0560 | 0.048 | 0.048 | **8 mm** |
| stairs | 0.074 (jittered runs: median 0.083) | 0.077 | 1.8–2.3 (stock settings) | 0.046 | 31 mm to the published value |

What this says before any work:
- **The room is on math-hard and stairs.** On quad-easy every system scores 0.068–0.070, which suggests an error they share (ground truth or
  scoring), not one a back end can remove.
- **The stairs target is not reproduced.** Stock GLIM fails there. Its global mapping on top of the adaptive-voxel odometry has to be
  measured before 0.046 m can be a target.
- **Our back end makes math-hard, quad-hard and stairs slightly worse** than our odometry alone. The first goal is to do no harm.

### Earlier attempts (do not repeat)
- 2-D, registering every overlapping sub-map pair once and adding the result as an edge: neutral at best, corridors up to 91 % worse. The
  pairs were biased along the corridor and their information did not say so.
- 3-D, a finer verification voxel (0.2 and 0.3 against 0.4 m): no change.
- 3-D, loop sigma 4 times wider: less harm (math-hard 0.0605 → 0.0563 with GLIM odometry), still worse than no loops (0.0517).

## 1. Audit: open checks
- [ ] Published accuracy of the ground truth for these recordings, from the dataset's paper.
- [ ] How much of the error our result shares with GLIM's, pose by pose. This gives the floor for each recording.
- [ ] GLIM's settings as run (GPU, 0.5–1.0 m voxels, 2 levels, minimum overlap 0.2), and its spread over 5 runs.

## 2. Observe: what to log
- Error over time and by component, before and after the back end, with the loop times marked.
- Per loop: error against the truth, our sigma, weakest-direction information, and the odometry's own error over the same span.
- Known so far: loops are off by 3–8 cm (median). The odometry over the same spans is off by 3–9 cm with GLIM's or FAST-LIO2's odometry
  (37 cm for GLIM on stairs). **Not yet measured for slam3d's own odometry.**

## 3. Attribute

### The swap test (the first experiment)

ATE after the back end, m. "Input" is the odometry alone.

| math-hard | input | our back end | GLIM's global mapping |
|---|---|---|---|
| GLIM odometry | 0.052 (adaptive voxels) | 0.0605 | 0.048 (stock odometry) |
| slam3d odometry | 0.0543 | 0.0560 | **unknown** |

The unknown cell decides the case:
- **about 0.048:** GLIM's global mapping carries the gain, and its idea is worth having;
- **about 0.054:** the gain comes from its odometry or sub-maps, and a new back end alone will not reach the target.

Then the perfect-part test: true relative poses as loop edges in our own graph. That is the most our present design can gain.

### Hypotheses (none tested)

| | hypothesis | how our code differs from GLIM | refuted if |
|---|---|---|---|
| H1 | Loop edges are frozen at one registration, so their error enters the graph | GLIM re-evaluates the matching cost as the poses move | true-pose edges gain little, or repeated registration changes nothing |
| H2 | Edge weights are wrong: fixed sigmas (0.01 rad, 0.03 m), scaled only by the residual | GLIM's weights come from the matched points, by direction | weights from the measured errors do not help |
| H3 | Too few constraints, and only on revisits (at most 3 candidates, over 40 m of path apart) | GLIM links every pair of sub-maps with at least 20 % overlap | adding overlap pairs does not help |
| H4 | The error lies inside the sub-maps, which the graph cannot change | GLIM builds its sub-maps from its own smoothed odometry | per-sub-map error is far below the loop error |
| H5 | No IMU in the graph: height and tilt are held only by the edges | GLIM adds IMU factors between sub-maps | the paper's own ablation already speaks against it: without them 0.048 → 0.048 on math-hard, 0.046 → 0.054 on stairs |

## 4. Survey: where to look
Final keywords follow from stage 3. Starting points by hypothesis; **apart from GLIM, the names are from memory and unread**:

| hypothesis | keywords | first names to check |
|---|---|---|
| H1, H3 | registration error factor, matching cost factor, global registration error minimisation | GLIM and its predecessors by the same author |
| H1, H4 | lidar bundle adjustment, plane adjustment, hierarchical map refinement | BALM, HBA |
| H2 | registration covariance, degeneracy, localizability, robust pose graph | to be searched |
| H5 | IMU preintegration between sub-maps | GLIM |

Options to compare, cheapest first: (1) weights and gates of the present back end; (2) GLIM's global mapping fed with slam3d's odometry;
(3) matching-cost factors in our own optimiser, on the CPU; (4) a final bundle adjustment on top of the pose graph.
Option 2 brings GTSAM, gtsam_points and CUDA as dependencies; check licences and the CPU variant's accuracy.

## 5. Plan: proposal, to be frozen after stages 1–4

**Data**

| role | recordings |
|---|---|
| development | math-hard, stairs |
| control (must not get worse) | quad-easy |
| validation | quad-medium, quad-hard (scored already, so no longer held out) |
| held out, used once | cloister (15.9 GB, a different kind of place, not downloaded) |

**Milestones**

| | result | pass | if missed |
|---|---|---|---|
| M1 | swap test and perfect-loop test | the back end is shown to carry the gap on math-hard | work on the odometry or sub-maps instead |
| M2 | do no harm | with back end ≤ odometry + 0.5 mm on all five recordings | keep it off by default |
| M3 | proof of concept, levels A to C | injected drift removed to within the registration noise; a correct input moves by less than 1 mm | back to stage 3 |
| M4 | full development data | math-hard ≤ 0.050 m; stairs median better than odometry alone, over 10 runs | next option of stage 4 |
| M5 | validation | quad-medium and quad-hard within 1 mm of GLIM run here; quad-easy unchanged | report as partial |
| M6 | held out | cloister: better than our odometry, and within 10 % of GLIM run here | reported as it is, no tuning |

- **Cost limits:** the front end's poses stay bit-identical; the back end finishes within the recording's duration on this machine; at most
  8 GB of memory.
- **Runs:** ours with 5 small input changes (10 on stairs), GLIM 5 times.
- **Stop rule:** if M1 shows less than 3 mm to gain on math-hard from a perfect back end, close the case.

**Test data for the proof of concept:** stored keyframes and poses of the full recordings, so that only the back end runs. A short clip will
not do, because it holds no revisit. Known drift is injected into the poses; the uncorrupted set is the control.

## Result of stages 1–3 (24 December 2026)

**The swap test: GLIM's own global mapping does not improve our odometry either.** ATE (m); `glim_fastmq --odom-poses`, 3 runs (quad-easy 2):

| recording (GLIM configuration) | odometry given to GLIM's mapping | before | after |
|---|---|---|---|
| math-hard (`gpu`) | GLIM's, normal run | 0.050–0.065 | 0.046 / 0.046 / 0.050 |
| | GLIM's, fed back through the option (control) | 0.063 | 0.054 / 0.052 / 0.047 |
| | **ours** | 0.0545 | **0.058 / 0.057 / 0.056** (our back end: 0.0560) |
| quad-easy (`gpu`) | GLIM's / **ours** | 0.0703 / 0.0703 | 0.069 / **0.069** |
| stairs (`gpu_adaptive`) | GLIM's, normal run | 0.158 / 0.440 / 0.082 | 0.154 / 0.413 / 0.078 |
| | GLIM's with fine voxels | 0.0434 | 0.042 |
| | **ours** | 0.0743 | **0.074** |

**Where the gap is.** On math-hard our error differs from GLIM's between 120 and 220 s and is mostly vertical (20 s means of +6.4, -2.9, -6.1, +1.6, +3.9 cm;
GLIM with global mapping about +3, 0, -1, -1, +2). It is the same under seven of eight small changes of our settings, FAST-LIO2 has it too, and neither back end
removes it. GLIM's odometry does not have the -6 cm part. So the next target is the **odometry** there, not the graph.

**Perfect loops.** With smooth reference poses built from our odometry and the ground truth's positions, perfect loop edges leave math-hard at 0.055 m.

**Two corrections to earlier statements**
- The ground truth's *orientation* is noisy (0.4–0.7 deg between poses 0.1 s apart) and its body frame is tilted by about 0.5 deg (math-hard) and 0.8 deg
  (quad-easy) against the IMU. Relative poses taken from it are wrong by several cm. The "loops are off by 3–8 cm" of section 2 mostly measured this.
  Positions are smooth (under 1 cm), so ATE stays valid.
- On quad-easy our error and GLIM's correlate at 0.99 and the estimates differ by 1.2 cm: the 0.07 m is shared, not ours to remove.

**Limits:** one odometry run of ours as input; the control loses about 4 mm against normal GLIM runs (3 runs each), so the option is not entirely neutral.

Tools: `lio/tools/l3d_backend_audit.py`; scripts and runs in `~/datasets/backend3d_case/`.

## 6–8. Prove, build, conclude
Not started. Closed; continued in [gap_math_hard.md](gap_math_hard.md): the vertical error is a tilt error of 0.2–0.3°.
