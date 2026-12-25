# Case: the gap to the baseline on math-hard

Follows [research_workflow.md](../research_workflow.md). 24 December 2026. **State: closed. A late tilt correction repairs math-hard (4.69 cm) and helps all five recordings; on an unseen sixth it does not (section 6).**
Tool made for it: [`lio/tools/gap.py`](../../lio/tools/gap.py); the method is explained in [chapter 27](../cookbook/27-diagnosing-a-gap.md) of the cookbook.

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

## 6. What came of it (25 December 2026): built, better on five recordings, **not confirmed on the sixth**

**P2 was not built as planned.** FAST-LIO2 *is* the filter it describes, and has the same episodes. Tested first, on saved poses: a small linear filter with place, velocity, gravity as a vector in the lidar's map, and accelerometer bias.
Gravity's slow turning is our tilt drift.

| step | result |
|---|---|
| P1, made-up walk | tilt known to 0.06–0.07° on line, 0.04° looking back; uncertainty honest (NEES 0.8–1.2). The 0.05° asked for: missed on line, met looking back |
| on line, real data | **no** setting of 36 helps more than three of the five recordings |
| looking back over everything | 34 of 36 settings help four or five of the five |
| how late? | 2 s and 5 s: math-hard still worse than without. 10 s: about even. **20 s: all five better** |
| which IMU | the camera's. The Ouster's own is seven times noisier: math-hard better, two quads worse |

So the information is there and comes late: a correction for the back end, not for the filter. This is also what GLIM does by keeping 5 s open, and why neither FAST-LIO2 nor our first causal filter could.

**In the program:** `include/l3d/level.hpp`, `slam3d --level IMU_TOPIC|REC.cam --level-rig REC.json --out-opt POSES`; 0.01 ms per sweep; off unless asked for. Noise of the accelerometer as in the visual SLAM (not chosen here); the drift rate and the 20 s were chosen with the results in view.

ATE in cm, median of three runs that differ a little, all systems scored alike (body as in the camera work; differs from the tables above by up to 0.4 cm):

| | quad-easy | quad-medium | quad-hard | math-hard | stairs | *cloister, unseen* |
|---|---|---|---|---|---|---|
| slam3d odometry | 6.94 | 6.11 | 5.36 | 5.18 | 7.07 | **5.53** |
| slam3d levelled | **6.79** | **5.60** | 5.07 | **4.69** | 6.74 | 5.62 |
| FAST-LIO2 | **6.79** | 5.62 | 7.76 | 5.55 | 42.7 (`blind` 1 m) | – |
| FAST-LIVO2, with camera (3 runs) | 7.06 | 6.02 (crashed 6 s before the end) | 4.65 | 5.62 | 4.80 | 5.72 |
| FAST-LIVO2, camera off | 7.05 | 6.02 (crashed likewise) | 4.63 | 6.16 | **4.78** | 6.03 |
| Voxel-SLAM live, Hilti settings | 6.90 | 5.71 | **4.55** | started 104 s late | 6.79 | 5.97 |
| … after its global adjustment | 6.83 | **5.58** | 4.58 | – | 7.58 | 6.04 |
| Voxel-SLAM live, Newer College settings | 6.80 | 5.63 | 5.32 | started 29 s late | failed (65 resets) | 6.77 |
| … after its global adjustment | **6.78** | 5.59 | 4.86 | – | failed | 6.23 |

- P3 met: math-hard 4.69 (asked: 4.8). P4 met: no quad worse, stairs better.
- **P5 missed.** The rules were written down first; on cloister levelling is worse by 0.05 to 0.17 cm in all three runs. Little harm, no gain: the five recordings were not proof. Perhaps cloister has no tilt drift to repair (its map turns by 0.15°, as others do); not studied, since cloister is spent now.
- FAST-LIVO2 is better than ours on stairs and quad-hard with *and* without its camera: the difference is its lidar and IMU part. Its planes with uncertainty are the likely reason, not yet tested alone. The camera helps it by 0.5 cm on math-hard and 0.3 cm on cloister, and not on the other three that finished.
- **Voxel-SLAM** ([voxelslam-dev](https://github.com/waxz/voxelslam-dev), the authors' two settings, nothing tuned, rules written before the scores): three runs each, equal to 0.01 cm. On math-hard over the 88 % that its Newer College settings cover: live 4.95, adjusted 4.38; `slam3d` 5.07, levelled **4.01**; FAST-LIVO2 5.77, camera off 6.35.
  It accepted 23 to 116 loops per recording (none on stairs) and moved the map for none (drift under its 10 cm); its final adjustment does not use them either. So "adjusted" shows its lidar bundle adjustment alone: up to 0.6 cm better, on stairs 0.8 worse.
  Late starts: it wants measured gravity within 9.6 to 10.0 m/s², this IMU gives 9.53 to 9.55. Time per sweep 22 to 51 ms (Newer College), 19 to 111 (Hilti: not real time on quad-easy), two runs side by side.
- **Systems with planes that carry uncertainty agree on quad-hard:** 4.55 and 4.63 against our 5.36. Not on stairs (6.79 and 4.78, ours 7.07) and not on cloister (5.97 and 6.03, ours 5.53). They share authors and ideas, so they are not independent.
- FAST-LIVO2 with camera is not repeatable: two runs of one program differ by up to 0.17 m in place on the first 40 s of stairs. Over whole recordings three runs agree within 0.03 cm, on stairs 4.44 to 5.08. (An earlier version of this table had 6.41 on quad-medium: a broken last line, written as the program crashed, had been scored too.)
- *This table is from before `pre.voxel=0.5`; today's numbers: [benchmark_3d.md](../benchmark_3d.md).*
- FAST-LIVO2 without camera is one run each, with its authors' values (camera part from their Hilti file, lidar part from their NTU file); 110 to 260 ms per update on this PC while other work ran, about 70 with less beside it (cloister; with camera 72, without 70).

## Limits
- "The truth" for tilt is GLIM full itself: the argument is that its positions fit the ground truth better, and that our error closes to its level.
- One recording carries the tilt story.
- `also in` compares deviations from GLIM; a deviation of GLIM would appear in all others.
