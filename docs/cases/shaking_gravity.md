# Case: the gravity that shakes

Follows [research_workflow.md](../research_workflow.md). Found in [smooth_pose.md](smooth_pose.md): `vslam`'s estimate of gravity turns by up to 4.8° from one keyframe to the next. 26 December 2026.

## Audit
In the window adjustment (`vslam/cpp/include/vs/map.hpp`) the variances of velocity, both biases and gravity are passed on from window to window **8 times larger** (`keep`), because neighbouring windows use the same data about eight times. That is right for the velocity. Gravity and the biases are nearly constant, and forget with it.

| per keyframe (about 0.5 s), after second 20 | quad-easy | quad-medium | quad-hard | math-hard | cloister | stairs |
|---|---|---|---|---|---|---|
| gravity turns by (rms) | 0.29° | 0.35° | 0.52° | 0.49° | 0.75° | 0.32° |
| accelerometer bias changes by (rms), m/s² | 0.05 | 0.06 | 0.09 | 0.09 | 0.13 | 0.05 |
| largest bias, m/s² | 0.27 | 0.69 | 0.68 | 0.62 | **1.40** | 0.35 |
| correlation of the two changes | **0.97** | 0.95 | 0.87 | 0.83 | 0.96 | 0.93 |

In a window of a few seconds a tilted gravity and a wrong bias are nearly the same thing. Each window solves the riddle anew.

## Hypothesis
With a memory for both (forget little; let the bias wander as such a sensor does, gravity as the map tilts) the shaking goes, and the map gets better, because the IMU then says something about tilt and scale.

## Rules (written before any run)
- Two settings: `keep_b` for the biases, `keep_g` for gravity (today both 8), and `g_walk`, how fast the map's tilt may drift. With today's values the result must be the same byte for byte.
- Chosen on quad-easy and math-hard. Then all six recordings, three runs each (`max_points` 280, 300, 320), against today's.
- **Adopted if** the final ATE (median) is at least 5 % better on four of six and nowhere more than 5 % worse, the live ATE nowhere more than 10 % worse, and the fault tests stay within their limits.
- If only the shaking goes and the accuracy stays: adopted too, if nothing is worse by more than 3 %, for the sake of the smooth pose.
- None of these recordings is new. What is found here waits for one that is.

## Result (26 December 2026): the cause is right, the gain is not where we looked. **Not adopted**
**Choice** (one run each; final ATE in cm, largest turn of gravity at a keyframe):

| `keep_b`, `keep_g`, `g_walk` | quad-easy | math-hard |
|---|---|---|
| 8, 8, 0 (today; same bytes as before) | 9.0, 1.0° | 47.5, 4.1° |
| **2, 2, 0** | **8.3**, 0.3° | **46.8**, 0.6° |
| 1, 1, 0 | 8.7, 0.0° | 45.4, 0.0° (gravity never moves again: too sure of itself) |
| 1, 1, 3e-4 | 9.0, 0.1° | 50.9, 0.0° |
| 1, 1, 1e-3 | 8.3, 0.2° | 50.6, 0.2° |
| 1, 8, 0 (biases only) | 8.5, 0.4° | 47.9, 0.8° |
| 8, 1, 1e-3 (gravity only) | 8.7, 0.1° | 49.5, 0.2° |

One of the two remembered is enough to calm the other: the riddle has only one unknown too many.

**Six recordings, three runs each**, today → 2, 2:

| | quad-easy | quad-medium | quad-hard | math-hard | cloister | stairs |
|---|---|---|---|---|---|---|
| largest turn of gravity at a keyframe | 1.0 → 0.3° | 1.5 → 0.1° | 2.6 → 0.5° | 2.9 → 0.6° | **4.8 → 0.8°** | 1.0 → 0.1° |
| largest accelerometer bias, m/s² | 0.39 → 0.26 | 0.87 → 0.27 | 0.82 → 0.38 | 0.62 → 0.35 | **1.45 → 0.21** | 0.33 → 0.26 |
| final ATE, cm | 9.0 → 8.8 | 10.9 → 10.4 | 11.5 → **12.0** | 46.3 → 46.8 | 6.9 → 7.0 | 8.0 → 7.8 |
| change of the final ATE | −2.3 % | −4.7 % | **+4.6 %** | +1.1 % | +1.6 % | −2.5 % |
| change of the live ATE | −8 % | +6 % | 0 | −5 % | −12 % | +2 % |

- **Against the rules:** no 5 % on four of six; and quad-hard is 4.6 % worse where 3 % was allowed. So it stays off. (Its three runs, 11.1 to 12.4, overlap today's, 10.5 to 11.6: it may be chance. Deciding that needs more runs, not another look at these.)
- **Why the map does not care:** the wrong gravity and the wrong bias cancel. What the IMU says about the motion between two keyframes is their sum, and that was right all along. The map's tilt is held by the images.

**The smooth pose does care** (one run each; looked at *after* the result, so a hint, not a pass):

| today → 2, 2 | quad-easy | quad-medium | quad-hard | math-hard | cloister | stairs |
|---|---|---|---|---|---|---|
| tilt against the truth, 95 % | 0.56 → 0.49° | 0.94 → 0.76° | 1.29 → 1.26° | 1.07 → 0.89° | **1.33 → 0.61°** | 1.13 → 1.13° |
| odometry's error over the whole path, m | 0.50 → 0.41 | 0.37 → 0.22 | 0.32 → 0.22 | 0.93 → 0.91 | 0.53 → 0.48 | 0.06 → 0.06 |

## What is left
- The settings are there, off: `--set keep_b=2 --set keep_g=2`.
- Is quad-hard's 4.6 % real? Ten runs of both, the rule written first, would tell.
- `keep = 8` for the velocity was not touched.

## Second test: is quad-hard really worse? (rule written before the runs)
- quad-hard, ten new values of `max_points` (265, 270, 275, 285, 290, 295, 305, 310, 315, 325; none used so far), today's settings against 2, 2, in pairs. The three old runs do not count.
- **The harm is chance** if the median final ATE of 2, 2 is at most 3 % above today's. Then 2, 2 becomes the default, *if* also: (a) in the same ten pairs the smooth pose is not worse (tilt 95 %, error over the whole path; medians); (b) unit tests and the fault runs of [smooth_pose.md](smooth_pose.md) stay within their limits.
- **The harm is real** if it is more than 3 %: the settings stay off, and the case is closed.

### Result: the harm was chance, and the settings stay off all the same
quad-hard, ten pairs, today → 2, 2; medians:

| | today | 2, 2 | |
|---|---|---|---|
| final ATE | 11.9 cm | 11.4 cm | −4 %; worse in 3 of 10 pairs; mean of the pairs −1.3 ± 3.5 %: **no difference** |
| live ATE | 17.2 cm | 18.8 cm | from 14 to 25 in both |
| smooth pose, whole path | 0.32 m | **0.27 m** | better in **10 of 10** pairs |
| smooth pose, tilt 95 % | 1.24° | 1.26° | condition (a) says "not worse": missed by 0.02° |

Condition (b), with 2, 2 (the unit tests pass; faults at second 60, one run each):

| quad-hard / quad-easy | largest step, mm | final ATE of the 90 s, m |
|---|---|---|
| none | 13 → 12 / 12 → 6 | 0.072 → 0.072 / 0.232 → 0.231 |
| dark 3 s | 51 → 18 / 85 → 44 | 0.087 → 0.104 / 0.206 → 0.221 |
| dark 10 s | 305 → 196 / 43 → 23 | **0.158 → 0.246** / 0.187 → 0.199 |
| frozen 3 s | 31 → 18 / 9 → 34 | 0.073 → 0.104 / 0.202 → 0.221 |
| no images 3 s | 32 → 18 / 7 → 31 | 0.072 → 0.104 / 0.200 → 0.221 |
| no IMU 3 s | 14 → 18 / 15 → 15 | 0.068 → 0.074 / 0.225 → 0.235 |

- The 0.02° alone would be nothing. But **after damage the final path is a little worse in all ten cases**, by 1 to 9 cm. One run each, and not one of the numbers the rule asked for; still, ten of ten is not what chance looks like. (Not independent: three of them end at the same 0.104 and three at the same 0.221.)
- The rule asked for everything, and not everything holds. **Off. Case closed.** Who needs the odometry more than the map can switch it on: 16 % less drift on quad-hard, ten of ten.
- *For next time:* "not worse" needs a tolerance, written down beforehand.
