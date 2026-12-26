# 25. Case studies: twenty-nine failures and what found them

*Level: all. Every case is from this project, with its numbers and its report.*

Read each as a detective story: symptom, what we believed, the test, the truth.

### 1. The robot that turned 86° between two scans
- **Symptom:** a famous 2-D system failed on a classic log. We reported that the robot turns up to 86° between scans, too fast to match.
- **Objection** by the project's owner: "it is not possible for a robot to turn that fast".
- **Truth:** the wheel odometry froze, then jumped to catch up. Real maximum: 15–26°. In another log, time stamps were written in bursts.
- **Lesson:** physical plausibility comes before statistics. (`cartographer-dev/README.md`)

### 2. The famous system that ignored the laser
- **Symptom:** Cartographer drew bent maps.
- **Truth:** the scan matcher's prior was so strong that it applied about 1 % of the needed heading correction. One weight, 1 → 20.
- **Result:** intel 2.3 cm, equal to the paper.
- **Lesson:** a residual's weight is relative to the priors beside it.

### 3. The staircase that floated
- **Symptom:** GLIM, published at 0.106 m on "stairs", gave 1.7–2.5 m.
- **Wrong turns (one day):** configuration, extrinsics, clocks, data path. All fine.
- **Test:** split the error by component (all vertical) and describe the scene without any estimator (vertical share of normals 0.06 instead of 0.33). Seconds.
- **Truth:** 25 cm voxels average 17 cm steps into a ramp. With 10 cm: 0.05–0.17 m.
- **Lesson:** *when* and *which component* first, settings later. (`docs/glim_lessons.md`)

### 4. The blind zone
- **Symptom:** FAST-LIO2 diverged by kilometres on the same stairs.
- **Truth:** it ignores points nearer than 4 m; in the stairwell the median range is 1.1 m. 842 of 1 190 scans had too few matches.
- **Lesson:** a default is an assumption about somebody else's robot.

### 5. Damping about the wrong origin
- **Symptom:** our matcher failed at random on fast motion; settings "helped" in single runs.
- **Test:** repeat each setting with tiny input changes: error from 0.98 to 26 m for one setting.
- **Truth:** steps were clamped in world coordinates (chapter 4). 2.79 → 0.056 m, all runs.
- **Lesson:** scatter points to a defect. Tuning hides it.

### 6. Half a sweep late
- **Symptom:** the gyro made the prediction hardly better than constant velocity.
- **Truth:** poses belong to the middle of the sweep; the gyro was integrated from start to start. Prediction error 1.67° → 0.20° rms per sweep.
- **Lesson:** write next to every pose *which instant* it belongs to.

### 7. The clock that was right
- **Symptom:** gyro and ground truth disagreed by 50 ms on stairs. We corrected the IMU. FAST-LIO2 then diverged by 285 m.
- **Truth:** the ground truth was early. Lidar and IMU agreed within 8 ms.
- **Lesson:** compare sensors with each other first.

### 8. The back end that was not to blame
- **Symptom:** GLIM 0.048 m, ours 0.056 m on math-hard. Plan: build GLIM's global mapping.
- **Tests:** *swap*: our odometry into GLIM's mapping: 0.056–0.058. *Perfect part*: error-free loops in our graph: 0.055.
- **Truth:** the difference is a vertical error of our odometry (+6.4, −6.1 cm) between 120 and 220 s.
- **Lesson:** measure what a perfect version of the part would gain, before building it. (`docs/cases/backend3d.md`)

### 9. The reference that lied about angles
- **Symptom:** in test 8, *true* loop constraints made the map three times worse (0.054 → 0.157 m). Impossible.
- **Truth:** the reference's orientation jumps by 0.4–0.7° within 0.1 s and its body frame is tilted by 0.5–0.8°. Relative poses over tens of metres were off by decimetres; positions were fine. An earlier statement of ours, "loops are 3–8 cm off", had measured the reference.
- **Lesson:** an impossible result is a gift. Stop and explain it.

### 10. The number nobody published
- **Symptom:** our README compared our speed with "FAST-LIO: 1.2 ms per scan".
- **Truth:** 1.16 ms is the time of the Kalman gain for 1 802 points. The scan takes 6.7–25 ms. Found while reading the paper for this book.
- **Lesson:** cite the table, not the memory.

### 11. The book's own bug
- **Symptom:** chapter 13's program scored 5.5 cm on math-hard and 5 m on the stairs.
- **What we believed:** the known stairs problem, resolution. An adaptive filter helped only a little (2–5 m).
- **Clue:** its own diagnostics: in an *open courtyard* the weakest direction held 1 % of the information.
- **Truth:** the flatness threshold accepted the floor and rejected every wall. 0.01 → 0.1: **7.7 cm**, with the adaptive filter 6.8. (math-hard paid for it: 5.5 → 9.0 cm. The real cure is a weight, not a threshold.)
- **Lesson:** a familiar symptom can have a new cause. Print a health number and believe it. (Chapter 13)

### 12. The seven millimetres
- **Symptom:** ours 5.4 cm, GLIM 4.8 cm on math-hard.
- **Wrong turns:** a better back end (case 8); then our own drift tool, which used the reference's tilted orientation and showed 8 cm of drift for *exact* positions; then parameters: 22 variants, the total hardly moved while the errors changed places.
- **Tests:** repair and spoil single episodes; ask who else has them; split height into tilt and matching; borrow the baseline's tilt.
- **Truth:** a tilt error of 0.2–0.3° during two stretches of new terrain. With GLIM's tilt: 4.64 cm.
- **Failed cure:** a simple accelerometer filter, worse in all twelve settings on this recording. Its noise is at the limit of what helps.
- **Lesson:** for a gap, first remove the errors of the measuring; then judge inside the episodes, not on the total. ([Chapter 27](27-diagnosing-a-gap.md), `docs/cases/gap_math_hard.md`)

### 13. The ghost in the map
- **Symptom:** none. No benchmark recording ever loses a sweep. Found by reading 23 systems for what they do when it happens, then by covering the sensor in simulation.
- **What we believed:** a one-line fix: do not insert a lost sweep.
- **Tests:** eight kinds of fault, several start times, distance from the healthy run.
- **Truth:** three defects. The ghost sweeps; the correction after a loss taken for a velocity (32 m); missing sweeps predicted as one. A wider search, our next idea, reached 445 m.
- **Lesson:** a clean benchmark says nothing about faults. Inject them, also into your fix. (`docs/cases/lost_sweeps.md`)

### 14. The calibration that promised 0.13 pixels
- **Symptom:** our first stereo odometry made a keyframe of every image and lost half the frames.
- **What we believed:** a bug in our 160 new lines.
- **Test:** count after each stage. 263 corners matched between left and right, none survived triangulation. Distance from the epipolar line: 2.1 px, on all four recordings that share the calibration file; 0.2 px on the one with another file.
- **Truth:** the published rotation between the cameras is 0.30° off. Corrected: 0.1 px, and 0.96 instead of 9.84 m on quad-hard.
- **Second trap:** the repair from matches alone left the depths 12 % wrong. One of the three angles hardly shows in the images; the lidar gave it.
- **Lesson:** a calibration report describes the calibration recording. Test the file on *your* data. And ask of every repair which directions its data can see. ([Chapter 31](31-visual-slam-in-practice.md))

### 15. The library that was a billion metres off
- **Symptom:** a cleaned-up copy of our stereo odometry lost 16 % of the frames on the stairs, the draft 4.5 %.
- **What we believed:** random scatter of RANSAC. *Refuted:* three runs of each were equal to the last digit.
- **Test:** both versions in step, comparing every quantity. Same points, same 78 inliers; one answer of OpenCV's was $10^9$ m away.
- **Truth:** its last refinement diverges now and then. Our plausibility check hid it: it reported "frame lost".
- **After the cure** (own refinement, started from the prediction) the pose exploded in another way: a rotation matrix that was never made a rotation again.
- **Lesson:** a check that fires must say *what* it saw. "Lost" is not a diagnosis. And before saying "scatter", run the same thing twice. ([Chapter 31](31-visual-slam-in-practice.md))

### 16. The map that grew
- **Symptom:** stereo and IMU, and still distances grew from 1.00 to 1.08 of the truth in 180 s, on the *easiest* recording.
- **What we believed:** points of earlier rounds pull; stereo matches are dropped once they disagree; the cameras bend. All refuted, one run each.
- **Test:** compare every new stereo match with the map's own distance: up to 0.3 px apart, more and more. The map overruled the sensor.
- **Truth:** in the local bundle adjustment the older keyframes were *fixed*, that is, called exact. Each window handed its scale to the next. Held softly, and with points of more old keyframes reused, the creep is gone.
- **Lesson:** "fixed" is a statement about uncertainty. Say it only of what you know exactly. ([Chapter 31](31-visual-slam-in-practice.md), step 5)

### 17. The right run with the wrong reason
- **Symptom:** none: after patches were made to lie on slanted surfaces, the creep of case 16 had vanished. A good cause was at hand, and was written down.
- **Test:** the control: the same run with the old, flat patches. No creep either. Another change had come in with it, more reuse of the old map.
- **Truth:** the slant halves an error in simulation and shows no clear gain on the recordings. The reuse did the work.
- **Lesson:** a gain needs a control before it gets an explanation, above all when the explanation is pretty. ([Chapter 31](31-visual-slam-in-practice.md), step 6)

### 18. The five per cent that were one accident
- **Symptom:** distances 5 % short on one recording, whatever the calibration.
- **What we believed:** a bias of the front end.
- **Test:** the same number in pieces of 16 s: 0.97 to 1.01 everywhere, 0.71 in one piece.
- **Truth:** one failure, where the camera looks across a lawn and every good corner is 40 m away.
- **Lesson:** a mean over a run turns an accident into a bias. Pieces first. ([Chapter 31](31-visual-slam-in-practice.md), step 5)

### 19. The corridor that shrank on every lap
- **Symptom:** a simulated ring of corridors, 177 cm of error. More loops, and only *correct* ones: 175 cm.
- **Test:** perfect loops, taken from the truth: 1.7 cm once the forward distance was right as well.
- **Truth:** between two bare walls the scan matcher reads too little forward motion, the same on every lap: 4.2 % too short. All loops between laps agree with the shrunken map.
- **Second trap:** a robust kernel took correct loops for outliers, since they began 30 to 60 sigmas off. It has to be tightened step by step (chapter 22).
- **Lesson:** loops remove drift that differs between visits, not an error that repeats. (`docs/gpu_loop_search.md`)

### 20. The run that would not repeat
- **Symptom:** the same program on the same recording, 2.7 cm apart.
- **What we believed:** scratch maps with a history (`unordered_map::clear()` keeps its buckets, and so the order of sums). True in principle, *not* the cause here.
- **Truth:** the compiler fused `a*b + c` in one of two copies of the same formula. The last bit differed; SLAM amplified it.
- **Cure:** `-ffp-contract=off`, one copy of each formula, and background work merged at a fixed moment of the *recording*. Since then two runs are equal to the last bit, and a difference means something.
- **Lesson:** repeatability is a tool for finding errors, not a luxury. (`docs/odometry_sync_and_threads.md`)

### 21. The coarser filter that made a finer map
- **Symptom:** a coarser voxel filter (0.5 instead of 0.3 m) made every outdoor recording faster and none worse, but the stairs 2 cm worse and *slower*.
- **What we believed:** too few points in narrow places. Plausible, and wrong: there the filter refines itself.
- **The hint:** slower. Fewer points cannot take longer.
- **Truth:** in narrow places the spacing of the *map* is scaled along, relative to the start value of the filter. A larger start value meant a finer map: 3 cm instead of 4. Two things had been changed with one number.
- **Test:** the map's scale tied to the old value, the filter at 0.5: 6.2 cm on the stairs instead of 9.1 (median of 7), and before the change 7.2.
- **Lesson:** a number that is used in two places is two numbers. When a change helps here and harms there, ask what *else* it moved. ([Chapter 33](33-slam-in-real-time.md), section 8)

### 22. The budget from the staircase
- **Symptom:** none. A design for a small computer promised 8 ms per sweep, and plenty of time to spare.
- **Truth:** measured on the recording that was open at the moment, a staircase. Outdoors (math-hard) eight times as many points survive the filter: 26 ms, and on one slow core more than the deadline allows.
- **Found by:** a GPU experiment that happened to use another recording.
- **Lesson:** a budget is made on the most expensive place the robot will see. Write the recording next to every time. ([Chapter 33](33-slam-in-real-time.md), section 1)

### 23. The loop that came twice
- **Symptom:** none by the rule we had written: at loop closures the smooth odometry moved by 15 mm at most, where the map jumped by 1.56 m. Passed.
- **The hint:** the same table, for *all* moments: single steps of up to 57 cm.
- **Test:** list each large step with the time since the last correction. Nearly all: 0.4 s, the next keyframe.
- **Truth:** the loop moves the map; the next window adjustment pulls the newest keyframes the rest of the way. We had taken out only the part that carried the name "loop".
- **Lesson:** measure the effect everywhere, not only where you expect the cause. And define a correction by *what it moves* (the older keyframes), not by which function did it. ([Chapter 33](33-slam-in-real-time.md), section 5)

### 24. The down that shook
- **Symptom:** after the cure of case 23, places were smooth, but one result could turn the pose by up to 4.7°. No rule of ours asked for turns; the number stood in a column nobody had wanted.
- **What we believed:** "gravity is fixed in the odometry's frame" is physics, so enforcing it is safe.
- **Test:** plot the estimate of gravity itself: up to 4.8° from one keyframe to the next. The map's orientation: 0.2°.
- **Truth:** the quantity is constant, its *estimate* from a short window is not. A hard constraint handed its noise to roll and pitch. Leaning towards it over 10 s keeps the truth and drops the noise; the tilt against the ground truth became smaller on all six recordings.
- **Why it shook:** in a window of a few seconds a tilted gravity and a wrong accelerometer bias are nearly the same; their changes correlated by 0.83 to 0.97, and the "bias" reached 1.4 m/s². Each window forgot what the last had learned. A longer memory cured both, and the map became *no* better: the two errors had cancelled all along. A quantity can be badly wrong and harmless, until somebody uses it alone. (`docs/cases/shaking_gravity.md`)
- **Lesson:** before enforcing a true statement, look at how well you know its terms. ([Chapter 12](12-imu.md))

### 25. Twenty-two metres per second
- **Symptom:** a walking person at 22 m/s, for a moment, after the IMU had been silent for 3 s.
- **Truth:** a loop over samples, "integrate from the last to this one". With a gap, that is one step of 3 s with one acceleration. Six healthy recordings and a unit test had passed.
- **Found by:** the fault runs, not by any score.
- **Lesson:** every integration over samples needs an answer to "and if the next one comes late?". Ours: go on straight, at the last speed. (`vslam/cpp/include/vs/follow.hpp`)

### 26. The crash that was scored
- **Symptom:** another team's program had 6.41 cm on one recording, and it stood in our tables. Scored again: 6.02.
- **Truth:** it had crashed while writing. The last line was half a line, and our reader made a pose of it.
- **Second trap:** now two *different* modes both had 6.02. That looked like a mix-up of files. It was chance: the paths differ by up to 17 cm.
- **Lesson:** check that a run *ended* before scoring it, and count what it covers. Equal scores do not mean equal results, nor the reverse: compare the paths. (`docs/benchmark_3d.md`)

### 27. The test that failed once
- **Symptom:** a new test of the live mode: failed once in three runs, then never in 55. "It is not repeatable by design", the comfortable explanation, was at hand.
- **Test:** make the suspected cause permanent: slow the loop search down by half a second. It failed every time, 2.5 m off *after* all loops had been accepted.
- **Truth, one:** a link across a stretch of darkness claimed 10 cm and 0.2°. The graph set the right loop aside. In time, the next window adjustment had always repaired it by chance.
- **Truth, two:** the whole-map adjustment works on a copy; a loop accepted meanwhile was overwritten when the copy came back.
- **Third trap:** the check written to find the first error used a value that no longer existed (an Eigen expression kept by `auto`), and printed nonsense that looked like a measurement.
- **Lesson:** a test that fails once has found something. Do not run it until it passes; change it until it always fails. (`docs/cases/falling_behind.md`)

### 28. The neighbours on the computer
- **Symptom:** the pose on one slow core was 0.15 s old in one run and 0.55 s in the next.
- **Truth:** three jobs ran side by side the second time. Accuracy hardly noticed; time did.
- **Lesson:** time is measured alone, accuracy may be measured in company. Write down which it was. ([Chapter 33](33-slam-in-real-time.md))

### 29. The cure that was one run
- **Symptom:** a visual map that shrinks over an hour, by 0.5 %. Retiring old keyframes early: 0.1 %, for the whole hour. Cause found, one would think, and it was written down so.
- **Test:** the same program on a slower computer: 0.8 %.
- **Truth:** the map has two states, right or too small, and falls into one of them in the second lap. One run shows one state. What decides is not known yet.
- **How it had stayed hidden:** no test was longer than five minutes. The first version *without* the change had it too.
- **Lesson:** when results come in two groups, one run per variant says nothing about the variant. Count how often each group occurs. (`docs/cases/bounded_memory.md`)

## The pattern

| what found it | cases |
|---|---|
| physical plausibility, or a health number out of range | 1, 9, 11, 21 |
| luck: a second recording | 22 |
| a number outside the rule, in the same table | 23, 24 |
| compare the estimator's belief with each new measurement | 16 |
| a control run: undo the change that gets the praise | 17 |
| localise in time and component | 3, 8, 12, 18, 23 |
| repeat with small changes, or exactly | 5, 15, 20 |
| run two versions in step | 15 |
| break the input on purpose | 13, 25 |
| slow a part down on purpose | 27 |
| swap one part, or make it perfect | 8, 12, 19 |
| compare sensors with each other | 7, 14 |
| read the source, not the summary | 2, 4, 6, 10 |

None was found by trying settings.

## Mirror
Each case's report is linked above. New failures of the project get a new entry here: symptom, wrong turns, test, truth, lesson.
