# 18. Feature-based SLAM: from PTAM to ORB-SLAM3

*Level: advanced. Needs: chapters 9, 15, 16.*

Sources: Klein and Murray 2007 (PTAM); Mur-Artal et al. 2015, 2017; Campos et al. 2021 (arXiv 1502.00956, 1610.06475, 2007.11898); code `ORB_SLAM3` at `4452a3c`.

## PTAM: two threads

Tracking must finish in 33 ms, mapping may take longer. So separate them. **Tracking** estimates each frame against a map that it takes for granted; **mapping** works on selected keyframes with bundle adjustment. In its test, 6 mm of error against 135 mm for an EKF with 114 points. All later systems have this shape. Limits: small rooms, a user who starts it by hand, no loop closure.

## ORB-SLAM: one feature for everything

ORB = FAST corners with an orientation + a rotated 256-bit BRIEF descriptor, compared by counting different bits. The same features serve tracking, mapping, relocalisation and loops.

**The covisibility graph** makes cost independent of the map's size. Keyframes are joined if they share at least 15 points. Track and optimise only the neighbourhood. The **essential graph** (spanning tree + edges with ≥ 100 shared points + loops) is the small graph used at loop closure.

**Create generously, cull severely.** New points must be found in at least 25 % of the frames that should see them, and by 3 keyframes. A keyframe goes when 90 % of its points are seen by 3 others.

**Four kinds of data association** (the best idea to take home from the ORB-SLAM3 paper):

| | matches against | effect |
|---|---|---|
| short term | the last frames | odometry; drifts |
| **mid term** | the nearby map | *no drift* while you stay in the area |
| long term | an old place (loop, relocalisation) | removes drift |
| multi map | another session's map | merges maps |

Pure odometry (DSO, VINS-Mono) has only the first. Much of ORB-SLAM's accuracy in rooms comes from the second.

## Finding places: bags of binary words

Cluster millions of descriptors into a tree ($10^6$ words, 6 levels of 10). An image becomes a sparse histogram of words, weighted by rarity, $\ln(N/N_i)$. Similarity: $s(v,w)=1-\frac12\|v-w\|_1$, computed only over shared words through an inverted index. The first candidate is right only 50–80 % of the time; geometry must confirm. ORB-SLAM 1 demanded three consecutive detections: 100 % precision, 30–40 % recall. ORB-SLAM3 checks three *covisible* keyframes at once instead: faster, higher recall.

## ORB-SLAM3 adds
- **IMU** (chapter 19), with an initialisation that is itself a MAP problem.
- **Atlas:** lost? Start a new map, merge when a place is recognised.
- Abstract camera models (fisheye).

EuRoC, average position error (its Table II): mono 0.041 m (without the hardest sequence), stereo 0.084 (with it: 0.52 there), mono-inertial 0.043, stereo-inertial **0.035**. DSO 0.60, VINS-Mono 0.11, all as run or cited by the authors.

## Paper against code
Reading 20 000 lines so that you need not:
1. Scale refinement is described for up to 75 s. In the code the windows at 55, 65 and 75 s lie inside a block `if (mTinit < 50)`: they can never run (`LocalMapping.cc:200–237`).
2. Loop detection is off in inertial mode until the third initialisation stage, and in maps under 12 keyframes.
3. One of the two loop paths refines a similarity transform and then builds its result from the *unrefined* one (`LoopClosing.cc:556–570`).
4. The edge that ties the inertial window to the frozen past is weakened by 100 and gets a Huber kernel, "to avoid accumulating error due to fixing variables".

5. **In fisheye stereo mode, points with less than 1.15° between the two rays are dropped** (`KannalaBrandt8.cpp`, `cosParallaxRays > 0.9998`). For a pair 11 cm apart: everything beyond 5.5 m. On our first image 24 of the possible points were left; with rectified images 533. This limit is not a setting.
6. Its rectified mode crashes when it prints the settings (`Settings.cc`: the second camera is not set).

None of this makes it a bad system; it is the reference. It shows why *reproducing from the paper* gives different numbers.

## We ran it
Three runs on each of five handheld recordings, in chapter 31. In short: outdoors 0.2–1 m over 250 m; on a dark staircase and under hard shaking the stereo version loses the track and its result covers under 30 % of the path; the IMU version keeps 90 % and more, but two of three runs on the stairs crashed.

## Where it fails
Blank walls, blur, darkness (TartanAir's hard sequences: 13–25 % success), pure rotation while exploring, highways. When it fails, it stops: a failure you can see. Lidar and inertial systems drift silently.

## Exercises
1. Why does a loop closure in monocular SLAM need 7 numbers per keyframe?
2. Design the culling rule for a robot that patrols the same corridor for a year. What must grow, what must not?
3. Read `Tracking::NeedNewKeyFrame`. Write its rule as one sentence.

## Mirror
| | |
|---|---|
| our baseline | [orbslam3-dev](https://github.com/waxz/orbslam3-dev): headless, no ROS; chapter 31 |
| project code | `vslam/cpp`: places by hashed descriptors, loops proven by patches, global adjustment (chapter 31, step 7). For the lidar, the 2-D and 3-D front ends match against a *local* map: that is mid-term association; our loops are the long-term one |
| idea to test | covisibility instead of distance for choosing submap neighbours |
| licence | GPLv3: read and learn, do not copy into slam-dev (MIT) |
