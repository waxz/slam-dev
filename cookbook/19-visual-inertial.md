# 19. Visual-inertial odometry

*Level: advanced to PhD. Needs: chapters 6, 12, 16.*

Sources: VINS-Mono (1708.03852), VINS-Fusion (1901.03638), Basalt (1904.06504), Kimera (1910.02490), OpenVINS documentation and code. The MSCKF paper of 2007 could not be downloaded; its mathematics here follows OpenVINS.

## Why the pair fits
A camera gives direction without scale and dies in blur; an IMU gives scale and survives blur, for a second. Together: metric, robust, cheap, small. Phones and drones run on it.

**Observability.** With gravity, roll and pitch are visible; the accelerometer makes scale visible, *if you accelerate*. Four directions stay unknown: position and yaw.

| setup | unobservable |
|---|---|
| one camera | 7: pose and scale |
| stereo, depth camera, lidar | 6: pose |
| camera or lidar + IMU | 4: position, yaw |
| camera + IMU at constant velocity | also scale |

## MSCKF: a filter without landmarks

State: the IMU plus the last ~11 camera poses ("clones"). When a feature's track ends:
1. Triangulate it from all its views.
2. Linearise: $\tilde z=H_x\tilde x+H_f\tilde p_f+n$. The point's error $\tilde p_f$ is unknown and correlated with the state. Remove it: let $N$ span the left null space of $H_f$ ($N^\top H_f=0$):

$$N^\top\tilde z=N^\top H_x\tilde x+N^\top n .$$

$2n$ equations become $2n-3$ that contain only the poses.
3. Compress the stack by QR, then one EKF update.

Cost is linear in the number of features. The null-space trick *is* the Schur complement of chapter 16, done once instead of at every iteration.

OpenVINS adds FEJ, a few lasting landmarks, and online calibration of extrinsics, intrinsics and the time offset. Its FEJ covers poses and features, not the calibration.

## Sliding-window optimisation: VINS-Mono

Ten keyframes with velocities and biases, inverse depths of features, and three kinds of terms:

$$\min_{\mathcal X}\ \|r_p-H_p\mathcal X\|^2+\sum_k\|r_{IMU}\|^2+\sum\rho(\|r_{cam}\|^2).$$

The first is the **marginalisation prior**: what left states knew, kept by a Schur complement. Marginalising fills the matrix and freezes linearisation points; VINS-Mono has no FEJ and accepts the small inconsistency.

**Starting from motion.** Solve vision alone up to scale, then align: first the gyro bias from rotations; then a *linear* system for velocities, gravity and scale from preintegrated terms; then refine gravity with its known length (two unknowns). ORB-SLAM3 argues that this ignores the noise of each term, and solves an inertial-only MAP problem instead: $\min\|b\|^2_{\Sigma_b}+\sum\|r_{IMU}\|^2$ over scale, gravity direction, biases and velocities, with the vision trajectory frozen. 5 % scale error after 2 s, 1 % after 15 s.

**4-DoF pose graph.** Roll and pitch do not drift, so loops correct only $(x,y,z,\psi)$. Letting all six move would let a loop error tilt gravity.

## Basalt: passing on what the window knew

Global mapping needs the information of the high-rate odometry, but not its velocities and biases. When a keyframe leaves, its marginal is a dense Gaussian. Approximate it by simple factors (relative pose, roll–pitch) that lose the least information:

$$\min_{H_r}D_{KL}\ \Rightarrow\ H_i=\big(\{J_r\Sigma_oJ_r^\top\}_i\big)^{-1}.$$

Read: push the covariance through the factor's Jacobian, take the block, invert. The *weights* matter: with identity weights MH04 is 0.34 m, with recovered ones 0.10. The factors for position and yaw are computed and thrown away: they are the unobservable directions. The cleanest treatment of gauge in this literature.

## Tight or loose?
**Loose:** each sensor gives a pose, fuse the poses. **Tight:** raw residuals of all sensors in one problem. Tight wins when one sensor is weak: five features cannot give a pose, but they still constrain the IMU.

## Paper against code: VINS-Mono
- Loss on features: Huber in the paper, Cauchy in the code (`estimator.cpp:674–675`). The paper's printed Huber formula has its two cases exchanged.
- The check "is there enough motion to initialise?" prints a warning and continues: its `return false` is commented out (`:245–246`).
- Unit-sphere residuals, a headline of the paper, are switched off.
- Re-integration when the bias changes a lot is compiled out; only the first-order correction remains.

Basalt's Eq. 20 is printed without the $v_i\Delta t$ term. Kimera's EuRoC configuration starts from *ground truth* (`autoInitialize: 0`).

## Reading benchmark tables
VINS-Mono on EuRoC MH01 is 0.084 m in one paper, 0.15 in another, 0.18 in a third. Different settings, alignment, versions. Compare only numbers from one table, and prefer your own runs.

## Seen in our own runs
ORB-SLAM3 with IMU on the Newer College rig (chapter 31): the *live* pose jumps at 2 s and again at about 16 s, in nearly every run outdoors. These are the stages of its initialisation: gravity, biases and velocities are solved, and the whole map is turned and shifted. Seen from the later map, the first 15 s are off by 1 to 20 m, after a minute 0.1–0.6 m on the quads, as good as the final path. Nothing is *wrong* with that, but a robot that drives in the first 15 s must be told that its frame will move.

## Exercises
1. Show that $N^\top H_f=0$ together with $N^\top N=I$ leaves white noise white.
2. With constant velocity, write $\Delta v$ and $\Delta p$ of chapter 12 and show that any scale fits.
3. Which rows of the pose graph's Jacobian vanish when roll and pitch are fixed?

## Mirror
| | |
|---|---|
| project code | `vslam/cpp/include/vs/imu.hpp` (state, preintegration, derivatives), used by `odometry.hpp` (per image) and `map.hpp` (bundle adjustment). `slam3d` still lacks it (chapter 27) and can take the same file |
| experiments | `vslam/cpp/tests/test_imu.cc` (NEES), chapter 31 step 6 |
| baseline and data | chapter 31: five recordings, calibration checked, ORB-SLAM3 as baseline |
| warning from chapter 25 | first check that reference's orientation |
