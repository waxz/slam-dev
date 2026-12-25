# 13. Lidar-inertial odometry

*Level: advanced to PhD. Needs: chapters 5, 7, 11, 12. Code: [`code/ch13_lio3d.py`](code/ch13_lio3d.py), about 170 lines, on real data.*

## Why the pair fits
The lidar gives metric geometry ten times a second; the IMU says how the sensor moved *between* and *during* sweeps. The IMU removes the skew, predicts through fast turns and holds roll and pitch. The lidar stops the IMU's drift and finds its biases.

## A small one that works

```bash
python code/ch13_lio3d.py REC.lid --gt GT.csv --adaptive 1500
```

Gyro deskew to mid-sweep → prediction (gyro rotation, last velocity) → voxel filter, refined in narrow places → point-to-plane Gauss–Newton with Geman–McClure weights and shrinking gates → insert. No filter, no accelerometer, no loops.

![Map and path on the stairs recording](figures/ch13_stairs.png)

Position error (ATE) on Newer College 2021, one run each:

| | quad-easy (247 m) | math-hard (321 m, shaken) | stairs (57 m, 3 floors) |
|---|---|---|---|
| **this program** | 7.1 cm | 9.0 cm | **6.8 cm** |
| slam3d, the project's C++ system | 7.0 | 5.4 | 7.4 |
| FAST-LIO2, published | 6.8 | 5.8 | 132 |
| GLIM odometry, published | 7.0 | 6.4 | 10.6 |

What each part brings:

| | with | without gyro | without deskew |
|---|---|---|---|
| math-hard, first 60 s | 4.1 cm | **12 m** | 8.0 cm |
| quad-easy, first 60 s | 6.1 cm | 18.3 cm | – |
| quad-easy, whole | 7.1 cm | not finished | **39 cm** |
| stairs, whole | 6.8 cm | 7.5 cm | 5.7 cm |

On the slow staircase walk neither matters (differences of 1 cm from single runs say nothing, chapter 24); in fast motion everything depends on them. *Ablate on hard data, or you will conclude that nothing is needed.*

It is 5–30 times slower than C++, but the accuracy comes from the geometry, not from the language.

**One line decided between 7 cm and 5 m.** A neighbourhood counts as a plane if $\lambda_0<\kappa\lambda_1$. With $\kappa=0.01$ the program tracked two recordings and lost the stairs. Walls hit at right angles show the full range noise of 1–2 cm and failed the test; the floor, hit at a grazing angle, passed. Nearly all votes came from the floor, and nothing held the horizontal position. The hint was a printed number: the weakest direction had **1 %** of the information in an open courtyard. With $\kappa=0.1$: stairs 7.7 cm, and 6.8 with the adaptive filter. **Not a free win:** on math-hard the strict test gave 5.5 cm, the loose one 9.0. A threshold cannot serve both; weighting each plane by its own uncertainty (VoxelMap, chapter 11) is the principled way out. *How much does it bring in practice?* Two systems that do it, FAST-LIVO2 (camera off) and Voxel-SLAM, both beat our `slam3d` on quad-hard (4.6 against 5.4 cm) and both lose on cloister (6.0 against 5.5); on the stairs one wins clearly (4.8 against 7.1), the other hardly (6.8). Promising, not proven: other parts differ too.

## Loosely coupled: LIO-SAM
Title: "tightly coupled". The code has **two** graphs. The mapping graph holds poses, loops and GPS. A second small graph holds IMU preintegration with the lidar pose as a *prior* of fixed size (0.05 rad, 0.1 m). IMU and lidar residuals are never minimised together. GLIM's authors classify it as loosely coupled. It is still a fine design: modular, easy to extend by GPS and loops.
Also in its code: position deskew is switched off ("walking speed"); at 10 m/s that is 1 m of skew.

## Tightly coupled filter: FAST-LIO2

**State** on a manifold: rotation, position, velocity, two biases, gravity, extrinsics. $x\boxplus\delta$ from chapter 5.

**Predict** with every IMU sample: chapter 12's error-state equations, $P\leftarrow F PF^\top+F_wQF_w^\top$.

**Deskew** with those same integrated poses, to the end of the sweep.

**Correct, iterated.** Each point $j$ and its map plane give $0\approx z_j+H_j\tilde x+v_j$. The maximum a posteriori problem at iteration $\kappa$ (Eq. 17):

$$\min_{\tilde x}\ \|x\boxminus\hat x\|^2_{P^{-1}}+\sum_j\|z_j^\kappa+H_j^\kappa\tilde x\|^2_{R_j^{-1}}$$

This is Gauss–Newton with a prior: chapters 3 and 4 meet. The prior must be moved to the current tangent space, $J^\kappa=\mathrm{diag}(A(\hat R^\kappa\boxminus\hat R)^{-\top},I)$, $P\leftarrow J^{-1}PJ^{-\top}$.

**The trick that made it fast.** The usual gain inverts a matrix as large as the measurements ($m\approx1000$+):

$$K=PH^\top(HPH^\top+R)^{-1}\quad(18)\qquad\Longleftrightarrow\qquad K=(H^\top R^{-1}H+P^{-1})^{-1}H^\top R^{-1}\quad(20)$$

The right one inverts one of the state's size (18). They are **identical**, by the matrix inversion lemma; nothing is approximated. For 1 802 points: 1 621 ms against 1.16 ms (its Table II).

*Paper against code:* neighbours are searched again only after convergence, with the plane refitted in between; gravity lives on a sphere (23 error states, not 24); all points have the same variance 0.001 m²; a point is rejected if $|r|>\sqrt{range}/9$; IMU accelerations are rescaled so that their mean is $g$.

*Verify it yourself:* build random $P,H,R$ and compare the two gains. Three lines of NumPy.

## Tightly coupled smoother: GLIM's odometry
Keep all states of the last **5 s** free, joined by IMU factors. Match the newest sweep against *several* keyframes and recent frames with VGICP cost factors, re-evaluated as poses move. Old states leave by marginalisation. Its reason to exist: if a few seconds are degenerate, a filter has already fixed wrong poses into the map; the smoother repairs them when good data return (chapter 23). Needs a GPU for real time.

## An observer: DLIO
Instead of a covariance, constant gains that provably converge (deterministic case), and a deskew in closed form with constant jerk. Light and accurate; but a wrong match is trusted as much as a good one.

## Compare

| | estimator | map | decides when | degenerate for 3 s | GPU |
|---|---|---|---|---|---|
| LIO-SAM | match, then IMU graph | keyframe submap | at once | projects weak directions away | no |
| FAST-LIO2 | iterated filter | points in an ikd-Tree | at once | prior holds, then drifts into the map | no |
| VoxelMap / FAST-LIVO2 | iterated filter | planes with covariance | at once | the same, better weights | no |
| DLIO | match + observer | keyframe submap | at once | trusts the match | no |
| GLIM | fixed-lag smoother | keyframes, Gaussian voxels | after 5 s | repairs | yes |
| slam3d (ours) | match, gyro prediction | voxel hash | at once | projects; coasts when lost | no |

On easy recordings they tie: on Newer College *quad-easy* all score 0.068–0.071 m, and errors of GLIM and ours correlate at 0.99. That error is in the reference. Choose by behaviour in bad places.

## Which one should I build?
Start from the small program. Then, in this order, each with a measured reason: (1) a good flatness test and adaptive resolution; (2) gyro deskew; (3) a covariance per point and plane; (4) an iterated filter with the accelerometer; (5) a fixed-lag smoother if your robot meets long corridors.

## Exercises
1. Prove (18) = (20).
2. Add the accelerometer: use `eskf` of chapter 12 as the predictor.
3. Print the weakest direction over time on the stairs. When is it below 3 %?

## Mirror
| | |
|---|---|
| project code | `lidar3d_slam/cpp` (`slam3d`, and `slam3d_fastmq` live in the web UI) |
| references run here | `waxz/fastlio-dev`, `waxz/glim-dev` |
| experiments | `lidar3d_slam/README.md`, "Against the published results"; `docs/glim_lessons.md` |
| feedback | the book's program reaches slam3d's accuracy on two of three recordings: the C++ version's extra options need a fresh justification; and slam3d's own flatness threshold (0.1) should be tested against a per-plane uncertainty (what two such systems reach: `docs/cases/gap_math_hard.md`) |
