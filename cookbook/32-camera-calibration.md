# 32. Camera calibration: make it, check it, repair it

*Level: advanced. Needs: chapters 4, 5, 15. Tool: `vslam/tools/calib.py`. Simulation: `code/ch31_stereo_calib.py`.*

Chapter 31 lost a day to a calibration file that promised 0.13 px and was 0.30° off. This chapter is what we built so that it does not happen again: one solver, three uses.

| | needs | gives |
|---|---|---|
| **board** | an AprilGrid, 60 s | everything from nothing, but for *that day* |
| **check** | any recording with some turns | ok / warn / FAIL, or "cannot tell", in a minute |
| **refine** | an ordinary recording; better with a lidar | small repairs, without a target |

## 1. What there is to know

Per camera 8 numbers (Kannala–Brandt: $f_x,f_y,c_x,c_y,k_1\dots k_4$; chapter 15). Between the cameras: rotation (3), translation (3). To the IMU: rotation (3), translation (3), clock offset (1). And the IMU's own: bias, scale.

**How much does each matter?** For $f=352$ px, 11 cm baseline:

| wrong by | effect |
|---|---|
| focal length 1 % | depth and scale of the path 1 % |
| image centre, *both* cameras 2.5 px sideways | everything seen from a camera turned by 0.4°: harmless for stereo, *looks like a wrong rotation to the IMU* |
| image centre of *one* camera 0.4 px sideways | depth at 10 m 10 % |
| rotation between the cameras about x, 0.1° | matches 0.6 px off their line |
| ... about y (squint), 0.05° | depth at 10 m 8 to 10 % |
| clock 5 ms, turning at 1 rad/s | prediction 1.8 px off |

So: the *difference* between the two cameras must be known ten times better than each camera itself.

## 2. One solver

All data are pixels predicted from unknowns:

$$\min_{c,\;\{\text{poses, points}\}}\ \sum\rho\Big(\big\|\pi(q;c)-u\big\|^2/\sigma^2\Big)+\sum_k\Big(\frac{c_k-c_k^0}{s_k}\Big)^2 .$$

$c$ are the calibration's 30 numbers, shared by all data. Poses and points belong to one *group* (a view of the board, a short window of tracks) and are eliminated from it (chapter 4's Schur complement), so any number of groups costs one 30×30 system.

- **Board:** points known, one pose per view.
- **Window:** corners followed over 0.8 s and matched between the cameras; poses and points unknown; between the frames the gyro says how far the rig turned:
$$r=\mathrm{Log}\big(R_{gyro}(\text{clock, bias, scale})^\top R_{cam}\big)/0.03°.$$
- **Depth:** a corner whose depth the lidar measured within 12 ms of the image.

**The prior says what you believed before** ($s_k$: how far off the start may be). It has a second use: after solving, compare the precision with $s_k$. If they are alike, *the data said nothing about this number*. The tool prints "not measured". Without this line, refinement tools move what they cannot see.

## 3. Board: from nothing

Start with a round guess ($f=300$, centre of the image, no distortion), solve one camera at a time, then the pair. From the dataset's calibration recording of 30 July (435 different views):

| | our solver | Kalibr's published result |
|---|---|---|
| median error on 109 views *not used* | **0.104 px** | 0.113 px |
| baseline | 110.7 mm | 110.4 mm |
| rotation between the cameras | | 0.04° from ours |

*Judge on views that were not used.* The error on the training views is what the report of any tool shows.

**Taking the recording:** fixed board, moving rig (or the reverse), slowly, in good light; the board in every corner of the image, near and far, tilted by 30° or more; a second after each move without motion. For the IMU: turn about all three axes, *speeding up and slowing down*: at a constant rate a clock offset cannot be seen.

**A small trap:** which corner of a tag comes first depends on the detector. A wrong order gives 38 px, and still a rotation between the cameras within 0.05°! Our tool tries the four possibilities: only one makes the board flat.

## 4. Check: no target

```bash
python vslam/tools/calib.py check quad-medium.cam --lidar quad-medium.bag
```

```
  ok          stereo: height of matches       0.12 px from the epipolar line (median of 32713), signed +0.05
  ok          stereo: depth against the lidar +0.03 px of disparity (near +0.02, far +0.03): depth at 10 m -1 %
  warn        camera to IMU: rotation         0.60 deg off [-0.02, -0.6, -0.01] (precision 0.06; spread per step 0.01)
  ok          camera to IMU: clock            -0.0 ms off (precision 0.0)
  ok          turn of images / gyro           -0.61 % : the focal length is +0.61 % off, or the gyro's scale -0.61 %
```

**Reading it.** The turns of images and gyro agree to 0.01° per step: a very sharp instrument. It says 0.6° about the vertical axis, the same on five recordings. A badly mounted IMU? No: refining shows that the *image centre* is 2.5 to 4 px off, and a camera with a shifted centre looks turned. **One number can hide in another**; the measurement is right, its name may be wrong.
The last line is honest for the same reason: images and gyro disagree by half a percent, and from one ratio nobody can say who is right.

**Does the check work?** We spoiled a good calibration by 0.3°, 0.1°, 0.1°, 1 % of focal length and 5 ms:

| | before | after `refine` |
|---|---|---|
| height of matches | 1.72 px, FAIL | 0.08 px |
| depth against the lidar | −0.93 px, FAIL | 0.01 px |
| clock | −5.1 ms, warn | −0.1 ms |

## 5. Refine: what it can and cannot do

From one ordinary walk, without a target, the focal length came out as 350.2 / 349.4. The board, on another day, says 350.4 / 350.1; the published file 352.8 / 354.6. Two methods agree against the file.

*Is the better calibration also better for SLAM?* The question that counts. Stereo odometry of chapter 31 on three recordings not used for refining, with and without gyro:

| calibration | quad-medium | quad-hard | stairs |
|---|---|---|---|
| rotation corrected only | 2.4, 2.5 m | 3.5, 1.0 | 1.5, 0.9 |
| intrinsics and rotation refined | 2.5, 2.6 | 1.1, 1.8 | 1.5, 1.0 |
| the board of 30 July | **21.7, 21.7** | **12.3, 12.4** | – |

- **More numbers, no gain:** within the odometry's own scatter. We keep the simple correction. (*Not shown to be better* is not *shown to be equal*: a better odometry may tell them apart.)
- **An excellent calibration of the wrong day is useless:** 0.10 px on its own recording, 20 times the error on ours. The two cameras moved against each other by hundredths of a degree within four weeks. **A calibration belongs to a day.** So check at every start, and refine the angles between the cameras online.

## 6. For your own rig
1. Print an AprilGrid, *measure* it, glue it to something flat.
2. `board`, twice, two recordings. Compare the two results: that is the true precision.
3. `check` on the first real recording.
4. `check` again after every transport.
5. When it warns: `refine`, and look at what changed. More than 1 mm between the cameras, or a number "not measured", is not a repair.

## Traps we met
- Times of points as 32-bit numbers, added to a Unix time: rounded to 128 s. No error message, only "no lidar points".
- A step of $10^{-8}$ s for a numerical derivative by the clock, at $t=1.6\times10^9$ s: rounded away, singular matrix.
- An option "hold t10" that also matched "ro**t10**": a comparison that did not compare what its label said. Found by a test on something else.

## Exercises
1. Show that shifting the centre of both cameras by $\delta$ px is, near the axis, a turn by $\delta/f$. Where in the image does it stop being the same?
2. In `ch31_stereo_calib.py` let both focal lengths be 1 % too long. Which measure sees it?
3. Why can a rig that only turns, without moving, calibrate its focal length, but one that only moves cannot?

## Mirror
| | |
|---|---|
| project code | `vslam/tools/calib.py`, `vslam/tools/make_json.py`, `vslam/cpp/include/vs/camera.hpp` |
| experiments | `vslam/tests/test_calib.py` (simulated rigs, planted errors), `vslam/cpp/tests/test_vslam.cc`; five recordings and one board |
| what it changed | the recordings' `NAME.json` keeps the rotation correction only; the odometry's 5 % short distances on quad-medium are *not* the calibration's fault (they are one failure of 16 s: chapter 31, step 5) |
| open | online refinement of the angles; the lever arm to the IMU (now from the drawing) |
