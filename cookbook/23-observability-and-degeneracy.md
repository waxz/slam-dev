# 23. What the data cannot tell you

*Level: PhD. Needs: chapters 6, 7, 12, 14.*

Two different things produce a singular information matrix:
- **Gauge / unobservability:** *no* data of this kind can ever tell (global position; yaw; monocular scale). Structural, known in advance.
- **Degeneracy:** *these* data do not tell (a corridor, a wall that fills the image, constant velocity). Depends on time and place.

## One matrix
$H=\sum_iJ_i^\top\Sigma_i^{-1}J_i$ and its eigenvectors. Small eigenvalue = weak direction. Three traps:

1. **Units.** Rotation (rad) and translation (m) cannot be compared. Look at the two $3\times3$ blocks separately, or scale rotation by a typical range.
2. **Scale.** The eigenvalues grow with the number of points. Use ratios.
3. **False information.** Noise in normals gives every direction something (chapter 7: 0.005 instead of 0). Regularised covariances (GICP) do the same, by construction.

## Measuring localizability (X-ICP)
For each match with normal $n_i$ and moment $p_i\times n_i$, project onto the eigenvectors $v_j$, and count only strong contributions: $\mathcal L(j)=\sum_i|n_i^\top v_j|$ over those above a threshold. Thresholds then mean "enough points really support this direction", for any sensor. Each of six directions is *full*, *partial* or *none*.

## Acting on it

| strategy | how | used in |
|---|---|---|
| project the update | drop the component along weak eigenvectors (Zhang 2016) | LIO-SAM's code, ours |
| constrain | solve with $v_j^\top\delta=0$, or a value from the few good points | X-ICP |
| add a prior | the prediction with its covariance: weak directions follow it, strong ones ignore it | every tight filter |
| mixed cost | point-to-point where not planar, weighted by the planar share | GenZ-ICP |
| **wait** | keep the states of the last seconds free; later scans repair them | GLIM |
| another sensor | wheels, camera, radar Doppler | all serious robots |

The prior is the principled one, *if* covariances are honest. The last two are the only ones that add information.

GLIM's simulation of a few seconds of complete degeneration (its Table I, ATE at the lowest IMU noise): LIO-SAM 1.47 m, FAST-LIO2 1.29 m, GLIM 0.10 m. A filter must decide now; a smoother may change its mind.

## Consistency under marginalisation
A window that drops states freezes linearisation points. If the same state is linearised at two points, gauge directions gain false information (chapter 6). The practical test: **perturb the whole window by a gauge motion; the prior's cost must not change.** Remedies: FEJ (DSO, OpenVINS, Basalt), fixing old keyframes instead of marginalising (ORB-SLAM), recovering factors and throwing away the gauge ones (Basalt), scaling the prior down (DSO: ×0.25), weakening the link to the past (ORB-SLAM3: ×0.01).

## Which motion makes biases visible?
With a camera or lidar pose and an IMU: the gyro bias always; the accelerometer bias only when the attitude changes (at rest it is indistinguishable from tilt); scale (one camera) only under changing acceleration. A car on a flat road teaches an IMU little. Handheld data flatter every algorithm.

## Case: vertical share
On the stairs recording we computed, per sweep and *without any estimator*, how much of $\sum nn^\top$ is vertical. Isotropic is 0.33. Ground floor 0.26–0.32; in the stairwell **0.055–0.10**. GLIM's height error began exactly there. A number computed in seconds explained what a day of configuration, extrinsic and clock checks had not.

## Case: weakly held tilt
In a courtyard with good geometry our tilt still slipped by 0.2–0.3° over 30 s, and 26 m of walking turned that into 9 cm of height. No degeneracy measure fired. *Observable* does not mean *well held*: ask how much error a direction may collect before anything corrects it. Gravity would correct it; our odometry does not use it (chapter 27).

## Exercises
1. Give the null space of point-to-plane matching inside (a) an infinite cylinder, (b) a sphere, (c) between two parallel planes.
2. In `ch07_icp.py`, implement X-ICP's count for the corridor. Is it zero along the axis now?
3. Prove that a prior $N(\hat x,P)$ added to a degenerate $H$ leaves the strong directions almost unchanged. What if $P$ is ten times too small?

## Mirror
| | |
|---|---|
| project code | `degen_ratio` in `PointToPlaneICP`; `diagnose.py scene`; `weakest()` in `ch07_icp.py` |
| experiments | `docs/glim_lessons.md` (root cause), `docs/findings-2026-12.md` (corridor loops that slid by 8 m) |
| open | our ratio test sees only translation, and trusts noisy normals |
