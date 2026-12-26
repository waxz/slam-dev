# 30. Troubleshooting: the complete guide

*Level: all. Needs: chapters 2, 8. For one failure in depth: `docs/diagnosis.md`. For a small gap to a baseline: chapter 27.*

It does not work. This chapter is ordered the way you meet problems: **data, calibration, first run, symptoms, tuning, operation.** It joins four sources: our own failures (chapter 25), the troubleshooting pages of ten projects, about twenty long issue threads, and papers on failure. Section 12 shows what each source had.

> **The one lesson of all sources:** most reports are not about the algorithm. The maintainers' first questions are always the same. *Is the extrinsic right? Are the sensors on one clock? Does each point have its time, in the right unit? Were messages lost?*

**Find your place**

| you are here | go to |
|---|---|
| nothing has run yet | 1, 2 |
| it does not build, crashes, or shows nothing | 3 |
| it runs, but the result is wrong | 1, then 4 (lidar), 5 (camera), 6 (2-D, wheels), 7 (loops and maps) |
| it works, but should be better | 8 |
| it works here, but must not fail there | 9 |
| two runs differ, it hangs, it is late | 10 |
| you ask somebody | 11 |

## 1. Is the data sound? One command

```bash
python lio/tools/checkup.py REC.lid        # no ground truth, no SLAM, under a minute; cannot replace looking at a sweep
```

| test | passes if | why |
|---|---|---|
| sweep and IMU stamps in order | always increasing | a clock that jumps back empties buffers |
| sweeps missing | none | the prediction spans the gap |
| time per point | spans one sweep | without it no deskewing; a factor of 1000 is a unit |
| points per sweep | steady | covered sensor, wrong decoder |
| range settings | under 85 % within 4 m | blind zones made for cars |
| IMU rate, gaps, jitter | from 100 Hz; gap under 3 periods; no bursts | Kalibr's manual shows bursts of 1 ms with holes of 6 ms: "your hardware is messed up" |
| accelerometer unit | 9.3 to 10.3 m/s² at the calmest second | 1.0 is *g* (Livox); near 0: gravity was removed |
| gyro unit | turns as fast as the lidar | 57 times: degrees |
| saturation | no flat top | hard mounting, small range |
| starts at rest | first second calm | most systems take gravity and bias from it |
| clock offset | under 20 ms | section 4, turns |
| rotation lidar to IMU | under 3° from the given one | tells also when its *inverse* fits |

**Does the check work?** We planted 17 defects in each of three good recordings: 50 of 51 found, no failure reported on the clean ones. The one missed (−30 ms) met a recording that is itself +18 ms off.

It says *cannot tell* when the recording has no turns. Then record some: the calibration of a robot that never turned is unknown, not good.

**And look.** One raw sweep: rings visible, walls straight, up is up. No program replaces this minute.

**The time field.** The most common trap with a new lidar:

| driver | field | type | meaning |
|---|---|---|---|
| Ouster | `t` | uint32 | ns after the sweep's stamp |
| Velodyne | `time` | float32 | s; sign and origin depend on the driver |
| Hesai, Livox (PointCloud2) | `timestamp` | float64 | absolute; check s or ns |
| Livox custom message | `offset_time` | uint32 | ns after the stamp |

**Recording well.** Stand still 3 s at the start and the end. Turn about all axes, gently, once. Return to the start and overlap by some metres. Sensors' own clocks, synchronised by PTP or a trigger, not arrival times. Raw data, all sweeps, disk fast enough. Write down: sensor models, mounting with a photo, what happened when.

## 2. Is the calibration sound?

| quantity | how | good enough | trap |
|---|---|---|---|
| camera intrinsics | Kalibr, Basalt; board in all corners, several distances | under 0.2–0.5 pixel reprojection (OpenVINS) | that error is measured on the *training* images: low does not mean right (DSO). Check on others |
| distortion model | try two | straight lines stay straight | a fisheye with a pinhole model |
| camera to IMU | Kalibr; at least one translation and turns about two axes, smooth, no shocks, 30–60 s | IMU residuals inside 3σ | compare with a ruler |
| any of the camera's | `vslam/tools/calib.py check REC.cam` (chapter 32) | all ok | a report of the calibration's own images; another day |
| lidar to IMU, rotation | `checkup.py` from any recording with turns | 1–2° for deskewing, better for long range | inverse, swapped axes |
| lidar to IMU, translation | drawing | a few cm | hardly visible in the data |
| IMU noise | Allan variance, hours at rest | | inflate 10–20 times for unmodelled errors (OpenVINS) |
| clock offset | from the data | under 5–10 ms, or estimated online | it can drift |

How much does it matter? For a direct method, 1.5 pixels of geometric error made the result ten times worse (DSO's authors). A clock error $\delta t$ at turn rate $\omega$ moves a point at range $r$ by

$$\Delta=r\,\omega\,\delta t,\qquad 20\,\text{m}\times2\,\text{rad/s}\times10\,\text{ms}=0.4\,\text{m}.$$

A rotation error $\epsilon$ moves it by $r\,\epsilon$: 1° at 20 m is 35 cm. In a *straight* run both hide. **Test calibration by turning.**

**Online calibration** of extrinsics and time helps when the motion shows them (chapter 23). Without that motion it wanders, and explains other errors away. Start from a good value.

## 3. It does not start

| you see | usual cause | do |
|---|---|---|
| crash when the optimiser starts | another version or build flags of GTSAM, Eigen, PCL than the program was compiled with (LIO-SAM, GLIM) | one version, one `-march` setting, rebuild all |
| "cannot load library" | paths | `ldconfig`, source the workspace |
| no output, no error | wrong topic, frame or message type; waiting for a sensor | list the topics with their rates; look for a wait without timeout (chapter 28) |
| works with the author's data only | your data: section 1 | |
| fails with the author's data too | build or machine | their container, if there is one |
| old messages after a restart | left-over topics, simulated time | clean start |
| very slow | debug build, no GPU, viewer | release build; measure without viewer |

## 4. Lidar, with or without IMU

### It flies away at once
| likely | test | cure |
|---|---|---|
| rotation to the IMU, or its inverse; gravity with the wrong sign ("jumps up and down immediately", LIO-SAM) | `checkup.py` | fix it: $T_{IL}$ takes points from lidar to IMU |
| accelerometer in *g* | `checkup.py` | scale (GLIM: `acc_scale` 9.80665) |
| started in motion | first second | wait at rest, or give the start pose |
| no first velocity: a car already at speed | first two poses | a wider first gate, or a search over speeds |
| IMU noise far too small | normalised innovations (chapter 6) | inflate |

### The whole map is tilted
Gravity was estimated while moving. Rest for the first seconds, or give the initial attitude (GLIM's FAQ says the same).

### It zigzags or jerks
Clocks of lidar and IMU differ (LIO-SAM's own first entry), or the IMU arrives in bursts.

### Straight is fine, turns are not
In this order: time per point, clock offset, extrinsic rotation, lost IMU messages, too few iterations. Then: is the turn faster than the matcher's gate? The prediction error must stay below the correspondence distance.

### It stands still, but the pose moves
One wall in view gives no information along it: detect the degeneracy, do not integrate (chapter 23). A pause in the recording: time went on, data did not. Replay with simulated time.

### It fails indoors, on stairs, in narrow places
Settings made for cars: a blind zone of 4 m removes the stairwell; a voxel of 0.5 m melts the steps. GLIM recommends 0.1–0.25 m indoors and 0.5–2 m outside; KISS-ICP's users fixed rooms by lowering the maximum range, from which it derives its voxel. *Better:* a voxel that adapts to a target number of points (chapter 11).

### It slides in corridors, tunnels, fields
The geometry is missing, not the tuning. Test: `diagnose.py scene`, weakest direction. Cures that add information: wheels, IMU with a good velocity, camera, intensity. Cures that only limit the damage: do not update weak directions.

### It drifts in height
| cause | test |
|---|---|
| tilt: 0.2° is 9 cm per 26 m walked | chapter 27, `gap.py` |
| gravity constant, accelerometer scale | norm at rest |
| the lidar's own vertical angles (0.2° on KITTI) | is a flat floor a cone? |
| few horizontal surfaces | vertical share |

A loop closes the ends, not the hill between them. Truly flat ground: add a plane constraint. Not flat: it lies.

### It is fine, then suddenly jumps
Look at the *last good* second, not at the jump.
1. **A bad sweep matched:** residual above its usual level (section 9).
2. **One bad pose entered the map** and the next sweeps matched to the ghost. FAST-LIO's maintainers describe it; we had it (case 13).
3. **Lost messages:** a gap predicted as one step.
4. **A clock that jumped back,** with half of the buffers cleared (chapter 28, trap 1).
5. **A wrong loop:** the jump coincides with an edge.

### Moving people, cars, glass
A few movers are outliers: robust kernel, map that forgets. A bus that fills the view is not: IMU or wheels must win. Do not map what moved. *Glass* returns nothing, or a mirrored room: points behind walls. A study of indoor failures names glass and moving objects first. Test: colour by range or intensity. Cure: drop returns seen through known planes, map glass by hand.

### Sparse lidar, unusual scans
16 beams: more neighbours for normals (GLIM: 15–30 instead of 10), several sweeps together. Non-repeating patterns (Livox): no ring features.

## 5. Cameras

| you see | likely | do |
|---|---|---|
| never initialises | no parallax: standing, or turning on the spot | move sideways, slowly, with things at several distances |
| initialises, then scale is wrong or drifts | mono without IMU: scale is free; with IMU: too little acceleration, constant speed (cars, wheeled robots) | stereo or wheels; vary the speed at the start |
| lost in fast turns | blur; features leave the view | shorter exposure, more light, wider lens, IMU |
| wavy walls, drift grows with speed | rolling shutter | global shutter, or a model of it. DSO's authors: do not use one, even at 60 fps |
| tracking dies when lights change | auto exposure, auto white balance | fix them, or photometric calibration |
| works, but ten times worse than the paper | intrinsics; image resized or cropped without changing $f, c$ | repeat the calibration at the size you use |
| flies away while standing | no zero-velocity update | switch it on; not while other things move past |
| large, changing biases (GLIM's sign: over 0.5) | clock or extrinsic, absorbed by the bias | section 1 |
| stereo depth wrong | left and right swapped, not one trigger, baseline in mm, cameras that squint by 0.05° | depth of a wall you measured, or a lidar (chapter 31) |
| few stereo points, though the images look good | epipolar error above 1 px; or the program drops far points (ORB-SLAM3's fisheye mode: beyond 50 baselines: 5.5 m for 11 cm) | `ch31_stereo_calib.py` explains the test; rectify the images |
| few features | white walls, night, water | light, another direction, lidar |

**Your own system, or one you can change** (all from chapter 31; test before cure):

| you see | test | likely |
|---|---|---|
| frames lost | log candidates, matched, inliers per image, *and look at that image* | candidates fall: no new points (bare wall). Candidates fine, no matches: prediction or blur. Matches, no inliers: calibration or pose solver |
| bare wall, no corners | nothing to tune | the IMU has to carry: matches correct a state, they do not make a pose |
| rich texture, but no stereo match | search the whole width: best correlation under 0.5? | nearer than about two baselines the cameras see different things |
| distances creep during the run | ratio to the truth in pieces of 16 s; new stereo matches against the map | old keyframes held as exact; too little of the old map reused (case 16) |
| distances off by a constant | another program on the same images | calibration of that day (chapter 32) |
| one bad stretch, every system has it | what is near the camera? | far corners only: motion hardly shows. Loops, not tuning |
| points slip slowly off their corner | made-up scene, known pixel, error by age | patch bent as if the surface faced the camera |
| estimated gyro bias wanders within seconds | plot it: a real one is nearly constant | vision's errors pass as bias |
| accelerometer bias of 0.2 m/s² | mean at rest against 9.81 | may be real: ours is. Estimate it |
| corrected path rougher than the live one | ATE within 10 m, both | old keyframes moved one by one; tie neighbours; then adjust the whole map |
| pose graph closes the loop, details are wrong | bundle adjustment of everything, once, offline | the graph spreads the error evenly, the pixels know where it belongs |
| live path far off, final path good | when does the camera first come *back*? | no loop can be closed before that. Odometry drift |
| it stands still while the robot moves, with many matches | the driver repeats an image: compare it with the last one, bit for bit; it is no measurement; go on with the IMU |
| everything is ruined after a short gap in the IMU | was the last sample held, or the gap bridged as if measured? | mark it as a guess, with a large uncertainty |
| the corrected map bends after a blind stretch | the weight of the link across it | IMU error grows with the square of the time |
| library returns nonsense now and then | its inliers and its pose, separately | refine yourself, from your prediction (case 15) |

Look at the *tracks*, drawn on the image, before anything else. Long, smooth, spread over the image: the front end is well.

## 6. 2-D laser and wheels

| you see | likely | do |
|---|---|---|
| map fans out while turning | wheel base wrong; wheels slip | turn ten times in place, compare with the gyro |
| scale off on a straight | wheel radius | drive a measured 10 m |
| robot "turns 80° between scans" | wheel odometry froze, then caught up (case 1) | plot it against the gyro |
| matcher ignores the laser, or the wheels | weights: only their *ratio* matters (case 2) | one weight at a time, by factors of ten |
| corridor gets shorter | laser sees two walls only | trust the wheels along it |
| scans at different heights, ramps | the world is not 2-D | IMU levelling, or 3-D |
| false walls at table height | legs, overhangs, people | mount higher or lower; a second plane |

## 7. Loops and maps

**No loop found.** Look at the candidates *before* the verifier. None: descriptor, distance limits, field of view when driving back the other way. Refused: drift is larger than the verifier's search, or its threshold too strict.

**Wrong loops.** Repeated floors and corridors. Ask for two that agree; reject a loop whose error is many standard deviations of the odometry (RTAB-Map: 3); robust kernels. RTAB-Map also warns: robust methods fail when all covariances are the identity. *One* wrong loop is enough to ruin a map.

**Correct loops, and the map stays too small.** An error that repeats on every lap (a corridor read too short) agrees with every loop. Fix the odometry (case 19).

**Doors, windows, pillars at equal distances** match one step off, as well as the truth does. Neither share of matches nor peak tells them apart; the odometry does: refuse what it could not have drifted.

**The map gets worse by loops.** Weights (chapter 9). And measure whether they can help at all: with error-free loops our map did not improve (chapter 14).

**Double walls.** Colour by time. *Within one pass:* deskewing, extrinsic between sensors. *Two visits:* drift without a loop. *Slowly bent:* tilt or bias.

**"Indeterminate system"** (GTSAM): a variable without enough constraints: sub-maps without overlap, no IMU. Add a weak odometry edge.

**Locating in an old map.** Same voxel size as the map (Cartographer's warning); a good start pose or a global search; the world has changed: accept fewer matches, watch the share that fits. If the live scan is mirrored or turned by 90°, it is a frame, not an algorithm.

## 8. Tuning, if everything above is in order

Cartographer's manual says it best: tune *for a platform, not a particular bag*.

1. **Freeze a baseline.** Save configuration, commit, scores of at least three recordings.
2. **One part at a time.** Switch the back end off; tune odometry alone. A sub-map broken by odometry stays broken.
3. **Quality first, then speed.**
4. **One change, by a factor of two or more.** Small steps measure noise.
5. **Several runs** (chapter 24). Better in one is nothing.
6. **Verify on other recordings.** In Cartographer's own example the value that cured one bag broke another; they shipped the compromise.
7. **Look where it changed,** not only at the total (chapter 27).
8. **Stop** when changes are inside the noise.

What the knobs do (lidar odometry):

| knob | larger gives | too large | too small |
|---|---|---|---|
| voxel size | speed, stability outside | steps and thin things melt | slow; fits noise |
| correspondence distance | survives fast motion | wrong partners | loses track in turns |
| minimum range | hides the robot itself | blind in narrow places | self-returns in the map |
| maximum range | more constraints outside | sparse, noisy points; coarse derived voxels | no far walls to hold the heading |
| map size, keyframes kept | less drift | slow | forgets, drifts |
| flatness threshold | more planes vote | bushes are planes | only the floor votes (case 11) |
| kernel width | uses more points | outliers pull | throws good points away |
| iterations | exact | slow | lags in turns |
| weight of the prior | smooth, survives gaps | ignores the scan (case 2) | jumps on bad scans |

*If it needs a different value in every room, the parameter is wrong, not the value:* it should depend on the scene.

**Too slow?** Coarser voxels, fewer points per sweep, shorter range, fewer loop candidates, in this order. Then profile. When the computer is late the errors look like bad tuning: check the time per sweep first.

## 9. Not failing in the field: how can a system know that it is wrong?

Convergence says nothing: ICP converges on noise. We fed a second of random points to `slam3d`; it called four of five sweeps a match, some of them metres off. What do people measure?

| idea | who | measures | weak at |
|---|---|---|---|
| number or share of matches | most systems | overlap | new places also have little |
| residual | classic | fit | its size depends on the scene; local minima fit well |
| $\lambda_{min}$ of the information, localizability | LOAM, LION, X-ICP, SuperLoc | *could* this scene fix the pose? | says nothing about whether it did |
| entropy of both clouds together, minus apart | CorAl | crispness of the union | sweeps that are not well deskewed |
| degeneracy, scaled by the scene, to place keyframes | DLIOM | onset of slipping | |
| a network that names the corruption, then a filter | Yang et al. | noise, rain, fog | training data |
| jump against the prediction | everyone | plausibility | slow drift |

Two results to remember. CorAl recognised misalignments of 10 cm and 0.57° with 98 % accuracy on known kinds of scenes and 83 % on new ones: *thresholds do not travel*. And in a benchmark of 18 synthetic corruptions, one point-to-point system went from under 0.6 % to over 80 % error through background noise alone, while a learned one hardly noticed that and suffered from most others: *every design has its own poison*.

**Our own comparison.** 9 406 healthy sweeps of five recordings, 990 sweeps with damage of eleven kinds. A match is *bad* if its pose is over 10 cm off. Each threshold is set 15 % above the worst healthy sweep.

| measure | bad matches caught | good poses of damaged sweeps refused |
|---|---|---|
| RMS residual | 15 % | 13 % |
| RMS, against its running level | 37 % | 19 % |
| share of matched points | 57 % | 25 % |
| median residual | 70 % | 12 % |
| **median residual, against its running level** | **78 %** | 16 % |

- *Median, not RMS:* a few outliers raise the RMS of a perfectly good pose.
- *Against its own level:* that removes the scene and the map resolution from the threshold, CorAl's idea in one division.
- *What it cannot see:* a wrong but well-fitting pose (repeated structure, a sweep turned by 40°: 1 in 5 caught). For that you need a second opinion: IMU, wheels, camera.

**The effect** (threshold 3; one second of noise in 40 to 100 % of the points): 13 of 27 runs ended within 20 cm of the healthy run before, 27 of 27 after; the worst went from 26 m to 0.11 m. No false alarm in 9 411 healthy sweeps. Thresholds of 2.2, 2.5 and 3 gave the same result: *a good measure has a wide plateau; if yours needs the third digit, look for another measure.*

**Refusing is only half.** A refused sweep must be handled well: out of the map, no keyframe, no velocity from the correction (case 13). Then a false alarm costs almost nothing, and the threshold may be strict.

**Alarms worth having**

| signal | says |
|---|---|
| median residual / its usual level | this match is bad |
| weakest direction of the information | this place cannot fix the pose |
| matches, points per sweep | sensor or scene |
| sweeps since the last good match | how far to trust the pose now |
| age of the newest IMU and lidar message | a sensor died |
| gyro and accelerometer bias, and how fast they change | calibration, clock |
| processing time / period; queue length | falling behind |
| two sources against each other: wheels, IMU, lidar | the only cure for a wrong pose that fits well |

**What to do with an alarm**, in stages: hold on to the prediction and keep the map clean (seconds) → slow down or stop the robot → search the place again in the map → start a new map and join it later → say so. Never go on silently.

**Test it before the field does:** `lio/tools/faults.py` drops, empties, covers and disturbs sweeps. SLAMFuse is a framework for the same idea ("fuzzing") over many systems and datasets.

## 10. When the program is the problem

An estimator can be right and its program wrong. All of these happened to us:

| you see | likely | do |
|---|---|---|
| two runs differ | threads merge "when ready"; sums in the order of a hash table; fused multiply-add | merge at fixed moments of the data; fixed parts, summed in order; `-ffp-contract=off` (case 20) |
| "it is only scatter" | nobody ran it twice unchanged | first equal input, then small changes of it |
| tests pass, the bundle adjustment "does not converge" | the *test world*: keyframes without observations | cost to zero? Then look at the test |
| simulation passes, the real rig fails | the simulated sensors are too equal, the recording too tidy | unequal cameras; a file that starts and ends in the middle |
| memory grows with every image | pairs that never meet, a queue nobody empties | plot memory against images; count what goes in and out |
| everything is still, or times jump by minutes | seconds since 1970 in 32 bits: steps of 128 s | 64 bits, or subtract the start |
| a derivative is zero or noise | step below the resolution: $10^{-8}$ s at $1.6\cdot10^9$ s | differences in relative time |
| rotation explodes after minutes | products of rotations are never made rotations again | orthonormalise at each update |
| the program ends, but does not exit | a thread waits for standard input; `fflush(NULL)` waits for it too | leave with `_Exit` after flushing your own output; test with the input kept open |
| six runs at once take ten times as long | every process starts a thread per core | limit the threads (`OMP_NUM_THREADS`) |
| the computer freezes | several runs, each with a map in memory | a memory limit per run (`systemd-run --user --scope -p MemoryMax=16G`) |
| a score changes when nothing did | the run had crashed and its last line is broken; or two evaluations share one temporary file | score only runs that ended, print what they cover; a file name per process (case 26) |
| results gone after a restart | they were in `/tmp` | a folder of their own |
| fast as a benchmark, late on the robot | mean time is fine, the slowest image is not | plot time per image; spread keyframe work over the next images |
| the pose is right, but seconds old | a queue that keeps every sweep | one item, the newest; only the IMU keeps all ([chapter 33](33-slam-in-real-time.md)) |
| fewer points make it slower | weak tracking makes more keyframes, and those are the work | save in the adjustment first ([chapter 33](33-slam-in-real-time.md), section 6) |
| a loop is accepted and changes nothing, or is undone seconds later | a link that claims too much (dark, no IMU); a result computed on an older copy of the map | print how far each loop moves the pose; slow the background down in a test (case 27) |
| a test fails now and then | a race, or a result that comes late | make the delay permanent until it always fails |
| error grows with speed, not with distance | a late result used as if it were new | put it at its own time, replay the IMU |
| the robot jerks when the map closes | the loop correction is mixed into the pose | `map → odom` apart from `odom → body` |
| it still jerks, about half a second after a loop | the next window adjustment brings the rest of the correction | hang the odometry's frame on the keyframe before the newest (case 23) |
| places are smooth, roll and pitch twitch at keyframes | the estimate of gravity shakes and is followed at once | lean towards it over seconds (case 24); plot the estimate |
| speed explodes for a moment, then all is well | one integration step over a gap in the IMU | go on straight over gaps; test with the IMU cut off for 3 s (case 25) |
| the smooth pose lags for a second | its fading starts anew with every result | give the remainder its own speed (critically damped) |
| the pose slides fast after a time in the dark | a wrong place is faded out like a small step | over 10 cm by one image: into `map → odom`, and say "lost" meanwhile |
| fast indoors, too slow outdoors | more points survive the voxel filter | measure on the largest place |
| the GPU version is hardly faster | copying, and the part left on the CPU | time the parts before porting |
| settings have no effect | the program looks for other names (Voxel-SLAM's own `ouster.yaml` has old section names, and is ignored without a word) | print every value the program *uses* |
| the display shows a jump | the program sent it | check the recorded output before the viewer |
| odometry "at the scan" does not fit | held, interpolated, or stamped on arrival: one format meant three things in three logs | implied speed between messages; refuse what no robot can do |
| large covariance, and still ruined | the mean was extrapolated over 2.8 s | limit how far the mean goes; no covariance saves a wrong mean |

## 11. Asking for help
Reports that were solved had: a short recording; the full configuration; sensor models, and the transform with its *direction in words*; the result of a data check; the first moment of failure; what the author's example does on the same machine. A picture of a broken map alone had none.

Before sending: does a *cut* of 20 s show it? Cutting often finds it. And search the *closed* issues.

## 12. What others offer, and what this guide adds

| source | strong in | we took |
|---|---|---|
| Cartographer: bag validation, tuning, evaluation | automatic data check; tuning as a method | both; our check adds units of time and gyro, clock offset and rotation, measured |
| GLIM: FAQ, IMU validator, parameters | IMU against lidar, live; values by scene | biases as a sign; tilt; voxel sizes |
| LIO-SAM: README | three symptoms, each with its cause | zigzag, jumping, crashes |
| OpenVINS, Kalibr | calibration, step by step | section 2 |
| DSO | camera honesty | reprojection error is a training error |
| RTAB-Map | wrong loops, with an example that still fails | section 7 |
| KISS-ICP, FAST-LIO, DLIO: issues | real users' data | time fields, ranges, gaps |
| Ceres: solver FAQ | reading a solver's report | when an optimisation does not converge, start with its full report |
| papers (CorAl, SuperLoc, corruptions, SLAMFuse, indoor failures) | detecting, measuring | section 9 |

*Not found in any of them:* an order of tests across all parts, a check whose own hit rate was measured, a comparison of alarms on the same data. *Better elsewhere:* calibration with a target, hands-on camera set-up, and anything about one program's options: read its own page.

## 13. One page for the wall
1. Look at raw data.
2. Run the check-up.
3. One clock. Units. Axes and signs, by turning.
4. The author's example first.
5. When, and in which component?
6. What is special there?
7. One part, one change, five runs, three recordings.
8. Break it on purpose. And before you explain a gain, take it back once.
9. Watch the alarms.
10. Write it down.

## Exercises
1. `python lio/tools/checkup.py REC.lid --plant ...`: a friend chooses the defect and hides the first column. Name it from the numbers.
2. Compute the displacement of a point at 30 m for your robot's fastest turn and a clock error of 5 ms.
3. Print the median residual of your system over a run. What is its level, and its highest value? What happened there?
4. Which of the 17 defects would *your* system report by itself?

## Sources
Guides: Cartographer [data](https://github.com/cartographer-project/cartographer_ros/blob/master/docs/source/your_bag.rst), [tuning](https://github.com/cartographer-project/cartographer_ros/blob/master/docs/source/tuning.rst); GLIM [FAQ](https://github.com/koide3/glim/wiki/FAQ), [parameters](https://koide3.github.io/glim/parameters.html), [sensors](https://github.com/koide3/glim/wiki/Sensor-setup-guide); [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM#issues);
[OpenVINS calibration](https://github.com/rpng/open_vins/blob/master/docs/gs-calibration.dox); Kalibr [camera-IMU](https://github.com/ethz-asl/kalibr/wiki/Camera-IMU-calibration), [noise](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model); [DSO](https://github.com/JakobEngel/dso); [RTAB-Map, wrong loops](https://github.com/introlab/rtabmap/wiki/Robust-Graph-Optimization); [Ceres](https://github.com/ceres-solver/ceres-solver/blob/master/docs/source/solving_faqs.rst).

Papers: CorAl ([Adolfsson et al. 2022](https://arxiv.org/abs/2205.05975)); robustness under corruptions ([Yang et al.](https://arxiv.org/abs/2409.10824)); SuperLoc ([Zhao et al.](https://arxiv.org/abs/2412.02901)); DLIOM ([Chen et al. 2023](https://arxiv.org/abs/2305.01843)); [SLAMFuse](https://arxiv.org/abs/2410.04242); [why SLAM fails indoors](https://arxiv.org/abs/2305.05313); X-ICP and the others: chapter 23.

Issues: FAST-LIO [turning on the spot, and one wrong pose in the map](https://github.com/hku-mars/FAST_LIO/issues/105), [stairs](https://github.com/hku-mars/FAST_LIO/issues/65), [no time per point](https://github.com/hku-mars/FAST_LIO/issues/71), [clock jumps back](https://github.com/hku-mars/FAST_LIO/issues/52);
LIO-SAM [clocks](https://github.com/TixiaoShan/LIO-SAM/issues/94), [height](https://github.com/TixiaoShan/LIO-SAM/issues/64), [a failed match](https://github.com/TixiaoShan/LIO-SAM/issues/116); GLIM [height and loops](https://github.com/koide3/glim/issues/108), [indeterminate system](https://github.com/koide3/glim/issues/65);
KISS-ICP [first pose](https://github.com/PRBonn/kiss-icp/issues/151), [range indoors](https://github.com/PRBonn/kiss-icp/issues/17), [different results](https://github.com/PRBonn/kiss-icp/issues/165); OpenVINS [standing still, extrinsics](https://github.com/rpng/open_vins/issues/64), [noise, distortion](https://github.com/rpng/open_vins/issues/52);
DLIO [time fields](https://github.com/vectr-ucla/direct_lidar_inertial_odometry/issues/5), [pausing a recording](https://github.com/vectr-ucla/direct_lidar_inertial_odometry/issues/47). An issue is a user's report and a maintainer's guess, not a measurement.

## Mirror
| | |
|---|---|
| project code | `lio/tools/checkup.py`, `lio/tools/diagnose.py`, `lio/tools/faults.py`, `fit_ratio` in `lidar3d_slam/cpp/include/l3d/pipeline.hpp` |
| experiments | `lio/tests/test_checkup.py`; `docs/cases/match_quality.md`, `docs/cases/lost_sweeps.md`, `docs/diagnosis.md` |
| what it changed | `slam3d` doubts its own matches; the check-up exists because the comparison with Cartographer and GLIM showed that our audit missed the simple things |
| only from reading | sections 3, most of 5 and most of 7: no experiment of ours yet |
