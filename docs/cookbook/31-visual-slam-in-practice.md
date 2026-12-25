# 31. Visual SLAM in practice: from a bag to a baseline

*Level: advanced. Needs: chapters 15, 16, 18. Code: [`code/ch31_stereo_calib.py`](code/ch31_stereo_calib.py) (simulation), [`code/ch31_stereo_vo.py`](code/ch31_stereo_vo.py) (real data, needs OpenCV).*

Chapters 15 to 19 give the theory. This one is the week before your first good trajectory: check the images, check the calibration, make something small run, and make the famous system run *fairly* next to it. Everything here
happened to us on 24 December 2026, with the Newer College handheld rig: two fisheye cameras 11 cm apart, 720×540, 30 Hz, an IMU at 200 Hz, five recordings.

## Step 1. Are the images fit?

| test | ours | bad sign |
|---|---|---|
| frame period, largest gap | 33.3 ms, no gap | drops: tracking has to jump |
| do both cameras fire together? | stamps equal | 10 ms at 1 rad/s and $f=353$: 3.5 px of false disparity |
| brightness, saturated share | 73–81 of 255; 3–8 % (sky) | above 20 %, or jumping |
| cells of a 10×8 grid with corners | 0.62 outdoors, **0.34 on the stairs**, worst 0.07 | few cells: pose from one side of the image |
| sharpness (variance of the Laplacian) | 440 outdoors, 140 stairs, worst 20 | blur |
| **look at twenty of them** | a hand on a door, white walls, a lamp | |

Two numbers already predicted the result below: the stairs would be hard.

## Step 2. Is the calibration right? Do not believe the report

The dataset's file promises 0.13 px. We matched corners between left and right and measured how far each lies from its epipolar line (chapter 15):

| | median distance |
|---|---|
| quad-easy, quad-medium, quad-hard, stairs, with *their* file | **2.1 px** |
| the same, with only the rotation corrected | 0.10–0.22 px (on matches not used for the fit) |
| math-hard, with its own file | 0.2 px |

The correction is −0.30° about the horizontal axis, the same within 0.003° on four recordings: a fact about the rig, not noise. (The dataset's own calibration of 30 July confirms it: −0.33° between the cameras; our corrected 1 July −0.34°; the published 1 July −0.04°.) What it costs, same program, same images, quad-hard:

| | ATE | frames without a pose |
|---|---|---|
| calibration as published | 9.84 m | 70 % |
| corrected | **0.96 m** | 0.4 % |

*No parameter in a visual SLAM is worth a factor of ten. A calibration is.*

### Which angles can you see?
One of the three angles between the cameras is wrong. From the simulation:

| wrong by | epipolar error at 0.30° | depth error at 10 m, for only 0.06° |
|---|---|---|
| x: one camera looks higher | 2.2 px: obvious | −2 % |
| z: one is rolled | 0.9 px | −1 % |
| **y: they squint** | **0.36 px**: nearly hidden | **−12 %** |

The reason in one line. A turn $\delta$ about the vertical axis moves a pixel $(x,y)$ (in units of $f$) by

$$\Delta u=f\,\delta\,(1+x^2),\qquad \Delta v=f\,\delta\,xy .$$

The large part goes *along* the epipolar line, where a match may lie anywhere: it looks like depth. Only the small part $xy$ can be seen, and other errors have the same shape: a lens tilted by a hair, 0.3 px in the image corner, moves the estimate by 0.06°. On our
data the matches alone were wrong by 0.05 and 0.15° about this axis.

**So the squint needs another witness.** We compared stereo depth with the lidar at 17 000 to 117 000 corners per recording, using only lidar points measured within 12 ms of the image, so that no motion correction is needed. In disparity:

| quad-easy | quad-medium | quad-hard | stairs | math-hard |
|---|---|---|---|---|
| −0.04 px | −0.03 | −0.07 | −0.06 | **+0.47** |

The July file is right about this axis, the April file is 0.076° off: depths 10 % short. No lidar? A wall at a measured distance, or the scale of a path you know.

The same table says something for later: lidar and camera agree to a tenth of a pixel. Their mutual calibration is good enough for chapter 13's filter with images added.

The tool that came out of this step, for checking, repairing and making calibrations: [chapter 32](32-camera-calibration.md).

## Step 3. Something small that runs

`ch31_stereo_vo.py` is the pipeline of chapter 16 without its second half: track, PnP, new keyframe when fewer than 120 corners are left. No map, no bundle adjustment, no loops.

```bash
python ch31_stereo_vo.py quad-hard.cam --calib camchain-imucam.yaml --fix -0.302 -0.007 0.009 --gyro --gt gt-nc-quad-hard.csv
```

| | path | ATE, no IMU | ATE, rotation predicted by the gyro | within 10 m pieces | frames lost |
|---|---|---|---|---|---|
| quad-easy | 246 m | 2.4 m | 2.3 m | 0.05 m | 0 |
| quad-medium | 259 m | 2.4 m | 2.5 m | 0.05 m | 0 |
| quad-hard | 233 m | 3.5 m | 1.0 m | 0.05 m | 0.4 % |
| math-hard | 319 m | 13.4 m | 8.0 m | 0.12 m | 2.2 % |
| stairs | 56 m | 1.5 m | 0.9 m | 0.23 m | 4.6 % |

Read it like this:
- **Locally good, globally bent.** 5 cm in 10 m, metres in 250: small heading errors add up. That is *drift*, and shows what each missing part is for: mid-term association and bundle adjustment against slow drift, loops for the rest.
- **The gyro changes nothing on the two calm quads and helps on the three hard recordings.** It only predicts here; the image still decides.
- **Stairs: a new keyframe at nearly every image.** Too few corners survive. That is where features end and an IMU with velocity must carry.
- 14 to 29 ms per frame in Python. Speed is not the problem.

**A trap inside a library.** The first clean version lost 16 % of the frames on the stairs, a rougher draft 4.5 %, with *the same* points. Frame by frame: `solvePnPRansac` (OpenCV 5.1) found 78 correct inliers of 81, and returned a position $10^9$ m away. Our check on the step threw the frame out and blamed the image.
Now only its *inliers* are used, and our own refinement starts from the prediction. That uncovered the next one: poses chained from frame to frame, and rounding errors in $R$ grew until they exploded. Cure: make $R$ a rotation again after each update (chapter 5). *A solver's answer is a proposal: check it, and say which check refused it.*

Why write it, when better programs exist? In one evening it found the wrong calibration, the swapped cameras of step 4, and the scale of what is possible. A big system would only have said "Fail to track local map!".

## Step 4. The baseline, set up fairly

ORB-SLAM3 (chapter 18), in [orbslam3-dev](https://github.com/waxz/orbslam3-dev): headless, no ROS, its SLAM code unchanged, live in our web UI's Visual tab next to the program of step 3. Three hours, and each trap is worth knowing:

| what we saw | cause |
|---|---|
| 35 stereo points, track lost at once | *our* mistake: this rig's `cam0` is the **right** camera |
| still 24 points | its fisheye stereo mode drops points with less than 1.15° between the rays (`cosParallaxRays > 0.9998`). With 11 cm that is everything beyond **5.5 m** |
| crash while printing the settings | in rectified mode the second camera is never set, but is printed |
| 533 points, the whole path tracked | rectified images |

$$Z_{max}=\frac{b}{\alpha}=\frac{0.11}{0.02}=5.5\ \text{m}.$$

A constant that is right for one rig (small, indoors) silently removes the world for another. Look for such numbers in every system, and in your own.

**The result.** Three runs each, played at real time; settings of its TUM-VI example, not tuned. ATE in metres, median (smallest to largest); path length as in step 3.

| | stereo: final | covers | live | stereo + IMU: final | covers | live |
|---|---|---|---|---|---|---|
| quad-easy | 0.21 (0.20–0.23) | 100 % | 0.41 | **0.17** (0.12–0.23) | 98 % | 1.34 |
| quad-medium | 0.86 (0.82–1.06) | 100 % | 1.41 | **0.32** (0.25–0.38) | 99 % | 5.60 |
| quad-hard | **0.29** (0.22–0.31) | 100 % | 0.31 | 0.47 (0.45–0.49) | 99 % | 1.09 |
| math-hard | *0.27* | **29 %** | 19.6 | **0.92** (0.88–1.21) | 98 % | 1.40 |
| stairs | *0.06* | **27 %** | 4.7 | 0.08, **one run; two crashed** | 90 % | 1.40 |

For comparison, lidar and gyro (`slam3d`): 0.07, 0.06, 0.05, 0.05, 0.07 m, all of the path.

- Outdoors the better of the two is two to six times less accurate than the lidar.
- The IMU helps where vision breaks, not everywhere: on quad-hard it is worse. Its noise settings are the example's, not this sensor's.
- Its large live errors come from the first 15 s, when the map is turned (chapter 19).
- *These are the numbers to beat:* same images, same calibration, three runs, coverage above 95 %, no crash.

**What "final" and "live" mean.** A SLAM rewrites its past. The *final* file is the path after all corrections; *live* is what the robot was told at each moment. A planner drives on the second. Most papers print the first.

**Coverage.** When tracking breaks, ORB-SLAM3 starts a new map, and its trajectory file holds only the largest one. A small error over a quarter of the path is a failure, not a success (chapter 29).

**Is our baseline fair?** Check against somebody else's: VILENS-MC reports for ORB-SLAM3 on this rig 0.23 m over 10 m on the quad, lost tracking on the stairs, and failure at the maths institute. We see the same picture, with somewhat smaller errors on the quads: a slightly different measure,
and a corrected calibration.

## Step 5. A local map, and a scale that crept

The next version (C++, `vslam/cpp`) keeps points. Each carries a 10 × 10 **patch** of the keyframe that first saw it, and is a direction there with an inverse distance (chapter 16). Per image:

1. predict the pose: gyro for the turn, constant velocity for the place;
2. bend each patch to the predicted view and slide it until it fits (small images first), a hundred points, then up to 300; accept above a correlation of 0.8;
3. solve the pose: Huber, outliers out, uncertain distances count less along the line on which they move the pixel;
4. when points run low or the view has changed: a keyframe with new corners, stereo by a search along the epipolar line, and a bundle adjustment over the last 8 keyframes.

**The first complete run** was good on two quads (0.46 and 0.29 m) and bad on the easiest (1.05 m). Distances over the true ones, in quad-easy, every 32 s:

| from second | 0 | 32 | 64 | 96 | 128 | 160 |
|---|---|---|---|---|---|---|
| older keyframes fixed | 1.00 | 1.00 | 1.02 | 1.04 | 1.06 | 1.07 |
| ORB-SLAM3 stereo | 0.98 | 0.99 | 0.99 | 0.99 | 1.00 | 0.99 |
| step 3's program, stereo only | 0.99 | 0.98 | 1.00 | 0.99 | 0.98 | 0.99 |

A stereo pair measures scale in every image, and still the map grew. How it was found:

| suspicion | test | result |
|---|---|---|
| points of earlier rounds pull | use none | same drift: no |
| stereo matches are thrown away once they disagree | keep them | same drift: no |
| the cameras really move against each other | two programs that share no code | both flat: no |
| the map overrules stereo | compare each new stereo match with the map's distance | near points disagree by up to **0.3 px**, more and more |
| who holds the map? | 16 or 30 free keyframes instead of 8 | 6.8 % and 5.3 % at the worst instead of 7.8 %: less, not cured |

**Cause: the fixed keyframes** of PTAM's recipe (chapter 16). Fixed means "known exactly". If the last keyframes are 5 % too far apart, the new ones must fit them, to the pixel, and a few tenths of a pixel of stereo cannot win. Each window hands its error to the next.

**Remedy: hold them softly.** The older keyframes that share points (up to 20) may move too, tied to their place with 5 cm and 0.005 rad. In a made-up world, 5 % too large, after *one* adjustment (`tests/test_odometry.cc`): held firmly 3.9 % are left, softly 0.2 %. On quad-easy the creep is about halved, not gone: the distances still range from 0.98 to 1.02 over the run (before: 0.99 to 1.08). ORB-SLAM3 stays flat because it goes on using the map of its first round, and closes loops.

ATE in metres of the live path, median (smallest to largest) of three runs that differ a little in the number of points; `L`: images without a pose:

| | step 3, with gyro | fixed | soft | soft, and the search along the epipolar line (now) | ORB-SLAM3 stereo, live |
|---|---|---|---|---|---|
| quad-easy | 2.3 | 1.08 (1.05–1.11) | 0.71 (0.60–0.75) | **0.61** (0.55–0.71) | 0.41 |
| quad-medium | 2.5 | 0.49 (0.46–0.50) | 0.39 (0.34–0.69) | **0.48** (0.32–0.68) | 1.41 |
| quad-hard | 1.0 | 0.29 (0.25–0.40) | 0.27 (0.17–0.32) | **0.46** (0.31–0.50) | 0.31 |
| math-hard | 8.0 | 1.36 (1.35–1.38), L 13 | 1.05 (1.01–1.13), L 13 | **1.02** (1.01–1.11), L 14 | 19.6 |
| stairs | 0.9 | 0.54 (0.50–0.56), L 32 | 0.43 (0.42–0.54), L 34 | **0.94** (0.47–0.95), L 25 | 4.7 |

Time: 6 ms per image on average, 95 % within about 20 ms, at most 37 (the keyframes).

- The gain of the soft hold is certain on quad-easy and math-hard (the ranges do not touch), not on the others: there the runs of one setting differ as much as the settings do.
- The search was made for math-hard and did not help there. It stays because it is cheaper.
- **Stairs is not better than step 3.** Two different reasons to get lost, seen by *looking at the images*: on the stairs, bare walls without a corner; in math-hard, a wall so near that the two cameras see different pieces of it (a search over the full width finds nothing above a correlation of 0.5). Neither is
  a matter of matching better. Something else must carry the pose: the IMU.
- Tried and not better: refusing patches seen much larger or smaller than in their keyframe (more images lost), a stricter correlation (0.9: worse on all five).
- Also explained: step 3's distances on quad-medium looked 5 % short, whatever the calibration. In pieces of 16 s it is **one** failure (0.71 from second 64 to 80), and 0.97 to 1.01 elsewhere. A mean over a run invents a bias out of an accident. Look at pieces first.

## Step 6. The IMU carries the pose

Step 5 lost the pose where there is nothing to match. Now each image *corrects an inertial state* (place, turn, velocity, two biases; `vslam/cpp/include/vs/imu.hpp`) instead of solving a pose from nothing:

- between images the IMU moves the state, and its covariance grows;
- the matched points are measurements on it: five points cannot give a pose, but they still correct one;
- without points it goes on, and says how uncertain its place is. Over 0.3 m it reports the image as lost;
- the bundle adjustment gets the IMU's turn, velocity and way between keyframes, the biases, and the direction of gravity as one more unknown of the map.

**Starting is easy with stereo.** Scale is known, so one second of vision is enough: a parabola through the places gives the acceleration; what the accelerometer shows beyond it is gravity. The map is not turned afterwards: no jump as in chapter 19.

**Tested alone first.** Derivatives against finite differences; 300 simulated seconds blind: error over predicted error (NEES) 0.99, honest is 1. In a made-up room, 1.3 s of darkness: 66 mm off at most, gravity within 0.3°. On the real sensor it finds an accelerometer bias of 0.2 m/s² upwards, which the raw data show too (9.6 at rest).

ATE of the live path in metres, median (smallest to largest) of three runs:

| | step 5 | with the IMU | now | ORB-SLAM3 stereo + IMU: live | final |
|---|---|---|---|---|---|
| quad-easy | 0.61 | 0.57 | **0.42** (0.39–0.43) | 1.34 | 0.17 |
| quad-medium | 0.48 | 0.36 | **0.46** (0.26–0.68) | 5.60 | 0.32 |
| quad-hard | 0.46 | 0.39 | **0.38** (0.31–0.45) | 1.09 | 0.47 |
| math-hard | 1.02, 14 lost | 0.67 | **0.66** (0.49–0.87) | 1.40 | 0.92 |
| stairs | 0.94, 25 lost | 0.12 | **0.09** (0.08–0.09) | 1.40 | 0.08, two of three crashed |

No image without a pose in any run; 17 and 49 were bridged by the IMU alone. 6 ms per image, keyframes up to 52.

"Now" adds three things. What each did:

**1. More of the old map: the one that counts.** Points of 0, 10, 30 earlier keyframes near the camera: quad-easy 0.66, 0.57, 0.40 m; the other two follow the same order. Every point seen again is a small loop closure. The creep of step 5 is gone with it: on quad-easy distances stay between 0.98 and 1.01 of the truth for the
whole run, around the level that stereo alone gives. ORB-SLAM3 was flat for the same reason.

**2. Patches that lie on their surface.** A patch was bent as if its surface *faced* the camera that first saw it. In the made-up room, where the right pixel is known, points were off by 0.07 px after one keyframe and **0.47 px** after eight: not noise, the images there have none, but geometry. On a plane
$n\cdot x=1$ the inverse distance along a ray $r$ is $n\cdot r$, linear: the neighbours in the image give $n$ by least squares; where they disagree, the patch stays as it was. The error fell to 0.25 px. On the recordings no gain can be told from chance (quad-easy 0.40 → 0.36, quad-medium 0.34 → 0.47,
quad-hard 0.33 → 0.29, math-hard 0.84 → 1.05). Kept because it is right where the truth is known, not because of these numbers.

**3. The gyro's noise as measured** (3·10⁻⁴ instead of a cautious 10⁻³): helps math-hard perhaps, the others not.

- *The soft hold is still needed.* With all of this, but the older keyframes held firmly again, quad-easy is back at 0.99 m, distances 3.5 % too long.
- *A wrong story, almost printed:* the first run with slanted patches showed the creep gone, and a cause was at hand. But the same run also reused more old keyframes. The control, flat patches *with* that reuse, had no creep either. Change one thing at a time, or run the control before explaining.
- *Tried, no difference beyond chance:* trusting the accelerometer more, a longer window, a firmer hold, twice the weight for the right image.
- **What is left on the quads** is heading, about 1° now and then, and it is mostly chance: quad-medium gives 0.26 to 0.68 m with 280, 300 and 320 points. The worst stretch (64 to 75 s) is the one where step 3 failed: the camera looks across a lawn, every good corner is 40 m away, and only grass is near.
  A better front end does not cure that. Recognising the place on the next round does: loops.

## Step 7. Loops, and the whole map at once

**Finding an old place** (`vslam/cpp/include/vs/place.hpp`). Each keyframe gets 800 ORB descriptors. They are turned to *gravity* instead of to the corner's own brightness: a tilted head does not matter, and lying and standing structures stay different. Six 16-bit pieces of each descriptor are keys of hash tables; whoever shares a piece and differs in at most 45 of 256 bits gives a vote. No vocabulary to train or to ship.

**Three tests before the map is touched** (chapter 14: a false loop is worse than none):

1. corners alike in both images, with depth from the pair, give one pose (P3P, RANSAC, at least 10 and 30 %);
2. the *old map's patches* are aligned in the *new image* from that pose, as in tracking: at least 40 must fit, and half of those found;
3. the camera would have to stand upright as the accelerometer says, within 2°.

On four recordings, three runs each: 630 loops accepted, compared with the ground truth afterwards: **none false** (relative place off by 0.1 m typically, 0.5 m at most).

**Correcting.** A pose graph in place and heading only; roll and pitch are measured (`graph.hpp`, chapter 9). Points hang on their keyframes as direction and distance, so they come along by themselves. Then the old points seen now are entered as observations of the new keyframe: from here on bundle adjustment holds the two visits together.

**Is a global bundle adjustment worth it?** Asked cheaply first: by brute force, once, after the last image.

| final path, m (within 10 m, cm) | pose graph only | + whole map adjusted |
|---|---|---|
| quad-easy | 0.24 (5.1) | **0.08** (1.4) |
| quad-hard | 0.20 (7.3) | **0.12** (2.6) |

The pose graph spreads an error over the path; the pixels say where it belongs. So it was built properly: on a copy of the map, in the background, 1.7 s for 400 keyframes, 7 s for 640 while the tracking runs. The result is merged at a moment of the *recording* that is fixed when it starts, and waited for if need be. So the same recording gives the same path, bit for bit, on a slow or a fast computer. (ORB-SLAM3 merges when it happens to be ready: no two of our runs of it were alike.)

**Result.** ATE in metres, median (smallest to largest) of three runs, all of the path covered:

| | step 6, live | now, live | now, **final** | ORB-SLAM3, final, better variant |
|---|---|---|---|---|
| quad-easy | 0.42 | 0.32 (0.26–0.36) | **0.09** (0.08–0.09) | 0.17 |
| quad-medium | 0.46 | 0.17 (0.17–0.20) | **0.11** (0.10–0.11) | 0.32 |
| quad-hard | 0.38 | 0.16 (0.15–0.21) | **0.12** (0.10–0.12) | 0.29 |
| math-hard | 0.66 | 0.58 (0.57–0.68) | **0.48** (0.47–0.53) | 0.92 |
| stairs | 0.09 | 0.07 (0.07–0.10) | 0.08 (0.07–0.10) | 0.08 (two of three crashed) |

The lidar (`slam3d`) has 0.05 to 0.07. About 9 ms per image, 95 % within about 40 ms, single images up to 90; once, at the start, 0.2 s. Played faster than real time, it may also wait for the background.

- **These settings were chosen on these five recordings.** What they are worth elsewhere, a recording never used must show.
- *Live and final are different promises.* On quad-easy the live path is up to 1.7 m from the final one before second 100. That is the first time the camera comes back to an old view, and the loop is found then. No program can close a loop before there is one.
- *Tried and dropped:* the *oldest* place that looks right instead of the best looking (less drift in it, one would think): quads the same, math-hard live 1.10 instead of 0.58 m.
- *Keep the old map's shape.* Until here each older keyframe could move by itself in the local bundle adjustment, and corrected paths were rougher than live ones (7 to 10 cm within 10 m against 4 to 6). Neighbours are now tied to each other (3 mm + 1 % of the way, 1 mrad).
- **Lost and found:** in the made-up room the camera is carried on in the dark, no accelerometer: 2.60 m off without loops, 0.01 m with one (`tests/test_loop.cc`). There is no separate relocalisation: the odometry goes on, and the first place it knows pulls it back.
- Math-hard's distances stay 2 % too long. Every version shows it, there and only there: a hint at that day's calibration, not yet followed.

## Step 8. Break it on purpose

A clean recording says nothing about faults (chapter 25, case 13). `vslam/tools/faults.py` puts eleven kinds of damage into a recording, at chosen moments and lengths, and compares with the healthy run and the truth. **It was run on step 7's program before anything was built for it.** Dark, blurred, glaring, noisy, half covered, missing images, for 1 to 3 s: hardly a trace. What failed, nobody had guessed:

| fault (quad-hard, from second 60) | final path before, m | why | now, m |
|---|---|---|---|
| the driver repeats one image for 3 s | 3.66 | 250 perfect matches say "we stand still" | 0.13 |
| no IMU samples for 1 s | 5.14 | the last sample was held as if measured | 0.12 |

(Healthy: 0.12.)

**The cures**
- *The very same image, bit for bit, is not a measurement.* No real camera repeats its noise.
- *A silent IMU:* go on as the images last showed the motion, and call it a guess, with an uncertainty to match.
- *One camera dead:* use the one that sees. Each keyframe remembers whose image it is. New points get no stereo partner; they start at their neighbours' distance and are not believed until the way walked has measured them. Error while one is dead for 10 s: 0.1 m, before 4 to 5.
- *Nothing seen for 10 s:* the link between the keyframes on both sides was trusted like any other, and bent the corrected map: quad-easy 0.76 m. The IMU's error grows with the square of the time; now the link says so: 0.09.

**After it** (largest live error meanwhile, and final path; m; healthy final 0.09, 0.12, 0.48, 0.07):

| | quad-easy | quad-hard | math-hard | stairs |
|---|---|---|---|---|
| any fault, up to 3 s | 0.2; 0.09 | 0.3; 0.13 | 0.4; 0.50 | 0.2; 0.15 |
| 10 s one camera dead | 0.2; 0.10 | 0.1; 0.11 | 0.2; 0.49 | – |
| 10 s without IMU | 0.1; 0.09 | 0.04; 0.10 | 0.1; 0.58 | – |
| 10 s without any image | **2.3**; 0.09 | **4.1**; 0.13 | **6.6**; 0.64 | – |

The largest values of 1 or 2 moments; math-hard and stairs partly from the build before the last two cures. Over 120 runs, no crash. One camera for *two minutes*: final 0.19 or 0.54 m, depending on which; loops wait until both see again.

Ten blind seconds cost metres, and no program changes that with this IMU: 0.05 m/s² of bias are 2.5 m after 10 s. What it can do is say so (the images count as lost once the place is uncertain by 0.3 m), and find back.

**Three mistakes of our own on the way**
- The background copy of the map did not take along *which camera* a keyframe came from: 73 000 observations thrown away, 6.4 m. Our simulated rig had two *equal* cameras, so no test could see it. Now they differ, as real ones do.
- The rewritten reader fell one image out of step on the one recording that begins with a single image of camera 1, and split every pair after it. Found by its memory: 10 GB instead of 1.
- The longest faults were tried last. They found the last bug.

## Step 9. A place it has never seen

Steps 5 to 8 were tuned on five recordings; good numbers on them prove little. *Cloister* (another day, another place, another calibration file, 426 m) had been kept aside. Before its images were opened, these were written down: the program and its checksum, default settings, the published calibration, three runs, what counts as passed, and that the truth is for scoring only.

ATE in metres, median (smallest to largest) of three runs; same images and calibration for all:

| | ours | ORB-SLAM3 stereo + IMU | ORB-SLAM3 stereo |
|---|---|---|---|
| **final** | **0.07** (0.066–0.069) | 0.13 (0.12–0.17) | 1.23 (0.34–1.92) |
| **live** | **0.32** (0.15–0.37) | 1.74 (0.89–2.74) | 1.59 (0.97–2.36) |
| covered | 100 % | 99–100 % | 100 % |

**Passed**, and better than on any quad: no sign that the settings fit only the five. The calibration was checked too, without the truth: matches 0.14 px from the epipolar line; no correction needed or made.

*What it does not show:* it is the same rig. Another camera pair, another way of moving, another light are open. And cloister is used up now: whoever tunes on it needs the next one.

**No copy needed.** The program reads the bags directly (`vs/bag.hpp`): the compressed chunks hold all topics, a few threads unpack them ahead of time. Bit-identical to the extracted file on all four recordings tried; from the disk 7.8 ms per pair where 33 are allowed.

## Step 10. What this says about a design

- **Outdoors, stereo with 11 cm is a compass with a poor range finder:** $\sigma_Z=Z^2\sigma_d/(fb)$ is 0.5 m at 10 m for 0.2 px. Far points give rotation, near points translation. Keep both, weigh them by their uncertainty, throw none away by a fixed angle.
- **Failure is the main opponent, not precision:** stairs and shaking. An IMU state with velocity bridges seconds, and must be honest about it.
- **The map matters more than the front end.** Our 170 lines drift by 2.4 m where ORB-SLAM3 with its map, bundle adjustment and one loop has 0.2.
- **With a lidar in the rig, depth is free:** no triangulation, no scale, no squint. That is FAST-LIVO2's idea: lidar points carry image patches, and the image corrects the pose by brightness (chapter 17). It needs exactly what steps 1 and 2 checked: common triggering, and lidar and camera
  aligned to a fraction of a pixel.

## A checklist
- [ ] Which camera is left? Sign of the baseline in the calibration.
- [ ] Epipolar error of real matches, per recording, below 0.3 px.
- [ ] Depth against an independent measure, near and far.
- [ ] Images: gaps, common trigger, exposure, corners per cell; look.
- [ ] A small odometry of your own runs on all recordings.
- [ ] The baseline: its example first, then your data; count the stereo points of the first image.
- [ ] Final *and* live, with coverage, three runs.
- [ ] Distances against the truth *in pieces of the run*: flat, creeping, or one accident?
- [ ] Follow points in a made-up scene without noise and compare with the *known* pixel, by age. What is left is a bug or a wrong assumption.
- [ ] Break it: repeat an image, silence the IMU, kill a camera. First 1 s, then 10.
- [ ] Every accepted loop against the truth: count the false ones.
- [ ] One recording kept shut until everything is frozen, with the rules written down first.
- [ ] A published number for the same sensor to compare the baseline with.

## Exercises
1. In `ch31_stereo_calib.py`, give the pair a baseline of 50 cm. How much depth error does 0.06° of squint now cost at 10 m?
2. Add a motion-only step to `ch31_stereo_vo.py`: match against the points of the *last three* keyframes. How much of the drift goes?
3. Derive $\Delta u,\Delta v$ above from $\dot X=-\omega\times X$. What do the same formulas say about a camera that rotates only?
4. Weigh the points in `refine` by $\sigma_Z$. Does it help more outdoors or on the stairs?
5. In `vslam/cpp/tests/test_odometry.cc`, vary the softness (`soft_p`) from 1 mm to 1 m. What goes wrong at the loose end when stereo points are few?

## Mirror
| | |
|---|---|
| project code | `vslam/`: recordings, the live stream to the web UI, stereo-inertial SLAM (`cpp/`). The baseline is in `orbslam3-dev` (GPL-3, separate) |
| experiments | the tables above; stereo pair, lidar and ground truth of five recordings |
| what it changed | chapter 15: which calibration errors can be seen; chapter 18: the hidden 5.5 m limit; chapter 25, case 14 |
| next | the inertial state for the lidar; then image patches on lidar points |
