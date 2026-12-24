# Case: the gap to the baseline on math-hard

Follows [research_workflow.md](../research_workflow.md). 24 December 2026. **State: stages 0–3 done, one proof of concept failed; a stage 5 plan is proposed at the end.**
Tool made for it: [`lio/tools/gap.py`](../../lio/tools/gap.py); the method is explained in [chapter 27](../../cookbook/27-diagnosing-a-gap.md) of the cookbook.

```bash
python lio/tools/gap.py lio/cases/gap_ncd_math_hard.json --out DIR      # also: gap_ncd_quad_{easy,medium,hard}
```

## 0. Frame: is there a gap? (ATE, cm; mean over runs, min to max)

| | slam3d odometry | GLIM with global mapping | gap | larger than the noise? |
|---|---|---|---|---|
| math-hard | 5.4 (5.4–5.5) | 4.8 (4.6–5.0) | 0.7 | **yes** |
| quad-medium | 6.2 | 5.8 | 0.4 | **yes**, barely |
| quad-hard | 4.9 | 4.8 (4.7–4.8) | 0.2 | no |
| quad-easy | 7.0 | 6.9 | 0.1 | no |

Against GLIM's *odometry* there is no gap: its five to six runs on math-hard spread from 4.8 to 6.4.

## 1. Audit: most of the score is not ours

- **Shared error.** On the three quads our error is almost entirely shared with all other systems: 6.9 of 7.0, 5.8 of 6.2, 5.5 of 4.9 cm. Our *own* part is 1.3, 2.2, 2.5 cm (math-hard 3.3; GLIM full 2.1). The shared part
  comes from the ground truth or the common sensor. At 104 s of math-hard all five systems jump by 8 cm in the same instant: the reference jumps.
- **Three faults in our own diagnosis**, each as large as the gap:
  1. `diagnose.py` expressed drift in the *truth's* orientation, which is tilted by 0.5–1.0° and scatters by 0.3–0.4°. An estimate with **exact positions** scored 8.4 cm of vertical drift per 5 s on quad-easy; ours scored 8.3. Fixed
     (`decompose(..., smooth=10)`), tested.
  2. Our poses belong to mid-sweep. Interpolating them linearly to the truth's stamps raised our horizontal drift from 4.1 to 6.0 cm per 5 s. `gap.py` uses the gyro between poses. ATE changes by less than 0.05 cm.
  3. Splicing relative motions to "repair" a stretch tilts everything after it. The first version of the tool reported that repairing everything would make us 29 cm worse. Now positions are exchanged.
- With these fixed, our **local drift equals GLIM's** (3.7 / 3.1 against 3.8 / 3.0 cm per 5 s, horizontal / vertical).

## 2. Observe

Two vertical episodes hold 84 % of the gap; repairing them removes all of it (0.87 of 0.83 cm).

| time | our height against GLIM's | in FAST-LIO2 | in GLIM's odometry (stock, adaptive) |
|---|---|---|---|
| 138–177 s | −8.8 cm | **+1.0** (the same) | 0.0, 0.0 |
| 184–212 s | +6.7 cm | +0.5 | +0.1, +0.3 |

They begin where the walk leaves the mapped courtyard (13–26 m from any earlier path) and end when it returns.

## 3. Attribute

| hypothesis | test | result |
|---|---|---|
| a wrong setting | 22 variants, one change each | no variant removes both episodes. The total stays at 5.3–5.5 cm for 11 of them while the episodes move between 1.7 and 9.1 cm: **the total score cannot guide this** |
| random drift | mean over the 17 runs (16 variants and the default) with ATE under 6.5 cm | −7.8 ± 1.8 cm at 160 s: a common **bias**, not scatter. Four of the six worse variants (`k16`, `plan0.01`, `plan0.03`, `res0.2`) do not have the first episode, but pay with larger errors elsewhere (6.8–10.5 cm); why is open |
| the matching lifts the pose | split the height change | no: −7.3 cm by tilt, +0.9 by matching; +4.9 and −0.3 |
| **a tilt error of 0.2–0.3°** | give our steps GLIM's tilt | 5.45 → **4.64 cm**, GLIM's level; opposite sign 7.26. **Confirmed** |
| warped map (quad-medium) | the same place again | the 3 cm horizontal offset returns on the second visit: a warp of the map, a different cause. Open |

Controls: on the quads the tilt differs by 0.01–0.06° and swapping it changes little.

**Why GLIM holds its tilt and FAST-LIO2 and we do not** is not proven. All three see the same points. GLIM keeps 5 s of states free and matches against several keyframes; the other two fix each pose at once against the newest map.

## Can the accelerometer repair it?

`slam3d` ignores the accelerometer. Its 20 s means follow our real tilt error (correlation 0.78 and 0.71), with a noise of 0.10–0.12°.

| ATE, cm | math-hard | quad-medium | quad-hard | quad-easy |
|---|---|---|---|---|
| as it is | 5.45 | 6.16 | 4.94 | 7.03 |
| accelerometer tilt, offline, bias fitted on the whole run | **4.79** | 5.96 | 4.72 | 7.77 |
| causal filter on top of the odometry, best of 12 settings per recording | 5.65 | 5.41 | 5.02 | 6.53 |

- The information is there.
- **The simple filter failed:** no single setting helps everywhere, and math-hard is worse in all twelve. (The best-of-12 row is optimistic, and still not good.)
- Noise budget, simulated: tilt known to 0.05° gives 4.8 cm, to 0.10° 5.2, to 0.13° 5.6. The accelerometer alone sits at the edge; it must be weighed against the lidar inside the estimator, together with its bias.

## 5. Proposed plan (needs approval)

Gravity as a factor in the estimator, not as a correction after it.

| | step | pass | if missed |
|---|---|---|---|
| P1 | synthetic walk with known tilt drift and bias | tilt error under 0.05° | stop |
| P2 | iterated filter: attitude, velocity, biases, gravity + our matcher; NEES checked | consistent (NEES 0.7–1.3 of its dimension) | fix before going on |
| P3 | math-hard | episodes under half; 5 jittered runs | look at multi-keyframe matching instead |
| P4 | quads, stairs | none worse by more than its noise | off by default |
| P5 | unseen place (cloister, ask before download) | better than now | report |

The alternative is GLIM's way: match against several keyframes and delay the decision. P3's result decides.

## Limits
- "The truth" for tilt is GLIM full itself: the argument is that its positions fit the ground truth better, and that our error closes to its level.
- One recording carries the tilt story.
- `also in` compares deviations from GLIM; a deviation of GLIM would appear in all others.
