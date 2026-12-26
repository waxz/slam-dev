# Case: a pose a robot can use (step R1)

Follows [research_workflow.md](../research_workflow.md); design: [realtime_design.md](../realtime_design.md), section 3; theory: [chapter 33](../cookbook/33-slam-in-real-time.md). Begun 26 December 2026.

## Audit
| | `vslam` | `slam3d` |
|---|---|---|
| does a loop move the live pose? | **yes**: `after_move(D)`, called by the loop (`correct`) and by the whole-map adjustment (`merge`) | no: the back end keeps its `correction` to itself |
| `map -> odom` | mixed into the pose | exists, is not given out |
| what a pose at IMU rate needs | all there: velocity, biases, gravity | gyro bias and the last velocity; no accelerometer |

Other causes of a step in `vslam`, not corrections of the map: each image corrects the IMU's prediction; the window adjustment after a keyframe moves the newest pose; after a loop the old points pull.

## Plan (written before any result)
1. `map -> odom` is the product of all $D$: $F\leftarrow D\,F$. The odometry's pose is $F^{-1}\,T_{map\leftarrow body}$. Nothing inside the estimator changes: live and final poses must stay the same **bit for bit**.
2. **Follower:** takes every IMU sample, and every image's result when it arrives, 50 ms late here; puts the result at its own time and replays the samples after it.
3. A step left by a correction is not shown at once but fades out.

**Measured on** the five recordings and cloister, results 50 ms late. *Step:* how far the pose given out moves at the moment a result arrives.

**Passes if**
- (a) at loops and whole-map merges the step in `odom` is at most 2 cm (before: up to 1.7 m);
- (b) the follower gives out a pose for every IMU sample (200 Hz) in under 1 ms, worst case under 1 ms;
- (c) with fading, no step above 5 mm anywhere, in health;
- (d) drift: over 10 m pieces the smooth path is not worse than the live path by more than 10 %;
- (e) live and final poses as before, bit for bit.

## Result (26 December 2026): passed
`vslam`, results 50 ms late (simulated: the recording is played, the result is held back). One run each; live and final poses as before, byte for byte (e).

| | quad-easy | quad-medium | quad-hard | math-hard | cloister | stairs |
|---|---|---|---|---|---|---|
| loops and whole-map merges | 102 | 82 | 51 | 40 | 27 | 0 |
| the live pose jumps by up to | **1.56 m** | 0.34 m | 0.36 m | 1.27 m | 0.57 m | – |
| (a) step of the odometry at these, largest | 15 mm | 9 mm | 14 mm | 12 mm | 5 mm | – |
| step at any result, largest (over 2 cm: 18 of 36 400) | 30 mm | 26 mm | 30 mm | 24 mm | 17 mm | 12 mm |
| (c) step seen in what is given out | 0 | 0 | 0 | 0 | 0 | 0 |
| (b) time per IMU sample: mean, worst | 0.8, 23 µs | 0.7, 24 | 0.7, 28 | 0.7, 25 | 0.9, 26 | 0.8, 26 |
| (d) error in 10 m pieces, live → odometry | 3.9 → **1.8** cm | 3.7 → 2.2 | 4.9 → 2.6 | 5.9 → 5.3 | 2.1 → 1.7 | 2.8 → 2.7 |
| error over the whole path, live → odometry | 0.36 → 0.50 m | 0.20 → 0.37 | 0.16 → 0.32 | 0.72 → 0.93 | 0.37 → 0.53 | 0.07 → 0.06 |

As it should be: better nearby, worse far away. The choices below were made on quad-easy and math-hard; the others confirm them.

## What was wrong on the way
1. **A loop does not end with the loop.** The first version took out what loop and merge move, and passed (a). Yet steps of up to 57 cm remained, 0.4 s after each correction: the *next window adjustment* pulls the newest keyframes the rest of the way. Now the frame hangs on the keyframe before the newest (`odom_ref=1`): what moves that one is a correction of the map, whoever does it. (2, 4, 7 keyframes back: largest steps of 35, 75, 140 mm.)
2. **Down is estimated badly from moment to moment.** "Gravity stays fixed in the odometry's frame" sounded right, and turned the pose by up to 4.7° at one keyframe. The estimate of gravity in the window adjustment shakes by that much; the map's orientation does not (0.2°). Now the frame turns with the map and leans towards gravity in 10 s (`odom_level`). Turn by one result: at most 0.4°. Against the truth's roll and pitch: median 0.2 to 0.7° on all six, better than before the change on every one.
3. **A silent IMU.** After 3 s without samples the follower made one step of 3 s from two samples: 22 m/s. Healthy recordings cannot show this. Now it goes on straight over a gap.
4. **Fading that starts anew with each result** never ends at 30 results per second. The remainder has its own speed and is critically damped.

## With faults (second 60, quad-hard / quad-easy; speed given out never above 1.9 m/s)
| fault | largest step, mm | without a pose, s |
|---|---|---|
| dark 3 s | 51 / 85 | 0 / 0.5 |
| dark 10 s | **305** / 43 | 5.4 / 7.5: called lost, rightly |
| frozen image 3 s | 31 / 9 | 0 / 0.2 |
| no images 3 s | 32 / 7 | 2.1 / 2.1 |
| no IMU 3 s | 14 / 15 | 0 / 0.1 |

A place found again after a time without images (an image that moves it by over 10 cm) goes into `map -> odom` too. The 305 mm are not explained.

## Limits
- The delay is simulated and constant. No live driver yet: the reader gives images and samples together.
- `slam3d`: its odometry never jumped by loops; the correction is now given out (`--map-odom FILE`, `SlamPipeline::map_odom()`; cloister: 229 changes, at most 4 cm each). **No pose at IMU rate:** it has no velocity and gravity state. That comes with step R4.
- The web UI does not show the two frames.
- The shaking estimate of gravity in `vslam` is a finding of its own: up to 4.8° between keyframes. Does a steadier one improve the map? *Answered: no; the smooth pose, perhaps* ([shaking_gravity.md](shaking_gravity.md)).
