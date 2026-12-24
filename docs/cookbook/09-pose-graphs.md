# 9. Pose graphs and factor graphs

*Level: intermediate to advanced. Needs: chapters 4 and 5. Code: [`code/ch09_posegraph.py`](code/ch09_posegraph.py).*

Read next: Dellaert and Kaess, *Factor Graphs for Robot Perception* (2017); Kaess et al., *iSAM2* (2012).

## The picture

Keep the robot's past poses $T_1,\dots,T_n$ as unknowns (nodes). Each statement "from pose $i$, pose $j$ is at $Z_{ij}$" is a spring between them (edge), stiff if the statement is certain. Odometry gives a chain. A loop closure ties the ends together. Let the springs relax.

$$\min_{T_1\dots T_n}\ \sum_{(i,j)}\big\|\mathrm{Log}(Z_{ij}^{-1}T_i^{-1}T_j)\big\|^2_{\Sigma_{ij}}$$

The map is not in the problem: once the poses are known, put each scan where its pose says.

A simulated building, two laps, odometry with a small heading bias:

| | position error |
|---|---|
| odometry | 1.62 m |
| + 10 loop closures | **0.425 m** |
| + one *false* loop, plain least squares | 7.686 m |
| the same, with a robust kernel, starting from the good solution | 0.439 m |

One wrong statement ruins everything (chapter 22).

## Factor graphs: the general form

A **factor graph** has variables (poses, velocities, landmarks, biases) and factors (any residual on any subset). The posterior is the product of all factors; its negative logarithm is chapter 4's sum. Everything fits: IMU between two states, GPS on one pose, a scan match between two submaps, a prior.

## Solving it: elimination

Order the variables. Eliminate the first: collect the factors that touch it, express it as a function of its neighbours, and leave a new factor on those neighbours. Repeat. That *is* sparse Cholesky (or QR), seen on the graph. New factors between neighbours are the **fill-in**, and the order decides how many. Finding the best order is NP-hard; heuristics (COLAMD, nested dissection) are good: in the book of Dellaert and Kaess a reordering cuts the non-zeros of $R$ from about 2.8 million to 0.25 million.

**Marginalising** a variable is eliminating it and forgetting its conditional: the Schur complement again.

## Incremental solving: iSAM2 in four sentences

The result of elimination can be arranged as a tree of cliques, the **Bayes tree**. A new measurement changes only the cliques on the paths from its variables to the root. Take that top part off, turn it back into factors, add the new ones, eliminate again, and hang the untouched subtrees back. Relinearise a variable only when its correction exceeds a threshold (0.1 by default), and update every so many steps (10 by default).

Traps: the default threshold compares radians and metres with the same number (0.1 rad = 5.7°, 0.1 m). One `update()` is one Gauss–Newton step, not convergence: after a loop closure call it several times. Loop closures still touch most of the tree: on City20000 the mean step takes 16 ms, the longest 1125 ms (iSAM2, Table 1).

## Where edges and weights come from

- **Odometry edge:** $Z=T_{i}^{-1}T_{i+1}$ from the front end. Noise grows with distance and turn.
- **Loop edge:** from registration (chapter 14).
- **Weights decide the result** as soon as edges disagree. The Gauss–Newton Hessian of a scan match is too optimistic, since it ignores that pairs could change; fixed sigmas ignore degenerate directions. A recent study (Gupta et al. 2026, Table I) on a bridge sequence: 16.8 m with sampled information, 35.7 m with the ICP Hessian, **107 m** with identity weights. In a town: 1.89, 1.96, 1.94 m. Weights matter exactly where geometry is poor.

## Gauge
Move the whole graph rigidly: no residual changes. So $H$ is singular in 6 directions. Fix one pose (this book), add a prior, or damp. With gravity (IMU), only 4 are free.

## Exchanging graphs between programs

| | residual order | perturbation | rotation error |
|---|---|---|---|
| g2o `EdgeSE3` | translation, rotation | right | **vector part of the quaternion** = half the angle |
| GTSAM `BetweenFactor<Pose3>` | rotation, translation | right | rotation vector |
| Ceres example | translation, rotation | left on the quaternion | 2 × quaternion part |
| slam-dev `edge_residual` | rotation, translation | left | rotation vector |

Consequences, derived and worth testing on your data: a `.g2o` file read by g2o gives rotations **4 times less weight** than the same file read by GTSAM. Cartographer's "weights" multiply the residual, so information is the weight *squared*: a loop weight of 1.1e4 means $\sigma=0.09$ mm. And GTSAM's between factor omits the derivative of the logarithm by default, so a numeric Jacobian test at a large residual "fails".

## Exercises
1. Derive $\partial r/\partial\xi_i=-J_r^{-1}\mathrm{Ad}_{T_j^{-1}T_i}$, and run the numeric check in the code.
2. The loops in the demo join lap 2 to lap 1. Why does 0.4 m of error remain? (Nothing measures the shape of lap 1.)
3. Give the loops 10 times larger sigmas. Then 10 times smaller. Which one hides a problem?

## Mirror
| | |
|---|---|
| project code | `SparseLM`, `PoseGraphBackend` in `l3d/backend.hpp`; the 2-D back end in `cpp_frontend` |
| experiments | `docs/decoupled_backend.md`, `docs/cases/backend3d.md` |
| what it taught us | our loop sigmas are isotropic and ignore the matched points; on Newer College this did not matter, on a bridge it would |
