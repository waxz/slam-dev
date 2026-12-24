# 16. Visual odometry and bundle adjustment

*Level: advanced. Needs: chapters 4, 5, 15. Code: `bundle` and `pnp` in [`code/ch15_camera.py`](code/ch15_camera.py).*

## The classic pipeline
1. Detect corners, spread over the image (a grid; more where there are few).
2. Track them (Lucas–Kanade) or describe and match them (ORB, SuperPoint).
3. **Start:** two views with enough parallax → $E$ → triangulate.
4. **Track:** predict, project the map's points, match nearby, PnP.
5. **Keyframe?** if the view changed enough. Triangulate new points.
6. Refine recent keyframes and points together: **local bundle adjustment**.

## Bundle adjustment

Find the cameras and points that explain all pixels:

$$\min_{\{T_i\},\{X_j\}}\sum_{i,j}\rho\Big(\big\|\pi(T_iX_j)-u_{ij}\big\|^2_{\Sigma_{ij}}\Big).$$

$n$ cameras, $m$ points, $m\gg n$. Order the unknowns cameras first:

$$H=\begin{bmatrix}B&E\\E^\top&C\end{bmatrix},\qquad C=\mathrm{diag}(C_1,\dots,C_m),\ C_j\in\mathbb R^{3\times3}.$$

A measurement links one camera and one point, never two points: so $C$ is block diagonal and trivially inverted. Eliminate the points (chapter 4):

$$(B-EC^{-1}E^\top)\,\delta_c=-(g_c-EC^{-1}g_p),\qquad \delta_{p}=-C^{-1}(g_p+E^\top\delta_c).$$

A system of $6n$ unknowns instead of $6n+3m$. In the demo: 16 cameras and 367 points, a 96×96 system instead of 1197×1197. Residual 5.9 → 0.64 px, camera error 13.9 → **1.4 cm**. The code is 35 lines; compare each with the formulas.

**What the final residual tells.** Noise of 0.5 px in $u$ and in $v$ gives $0.5\sqrt2=0.71$ px in length. We got 0.64: a little less, because the parameters absorb some noise. Much more would mean outliers or a wrong model.

**Gauge:** 7 free directions with one camera (6 for the world's pose, 1 for scale). The demo fixes two cameras. Without that, $H$ is singular; Levenberg's damping hides it.

**Robustness:** Huber at 2 px, then remove points above $\chi^2_{2,95\%}=5.99$ and solve again.

## Local bundle adjustment
PTAM's recipe, still in use: optimise the newest keyframes and the points they see; *other keyframes that see those points take part but stay fixed*. The fixed ones hold the window in the world, with no marginalisation prior and none of its consistency trouble.

**The price:** fixed means *known exactly*. An error of the old keyframes, their scale above all, is handed to every new one, against the stereo pair's evidence. Our map grew by 7 % in 160 s that way. Holding the old keyframes with a soft prior (5 cm, 0.005 rad) instead halved it: chapter 31, step 5.

## Scale drift
A monocular system measures each new piece relative to the last. Scale performs a random walk: ORB-SLAM on KITTI 08, a street without loops, is 46.6 m off; with stereo 3.6 m. At a loop, scale must be corrected too: the pose graph works on similarities, Sim(3) (7 numbers per node).

## Numbers for loop strategies
KITTI 09, ORB-SLAM paper, Table VI:

| | error | time |
|---|---|---|
| no loop | 48.8 m | |
| full BA, 20 iterations | 49.9 m | 14.6 s |
| full BA, 100 iterations | 18.8 m | 72 s |
| pose graph on the "essential graph" | 8.4–8.8 m | **0.4 s** |
| pose graph, then BA | 7.2 m | 13.4 s |

BA alone converges badly from a bent start: it moves things a little at a time. The pose graph moves everything at once. First the graph, then BA.

## Filter or keyframes?
For the same computing time, more *points* help more than more *frames*. Skipping frames and optimising the kept ones wins. That is why visual SLAM left the EKF, except where an IMU arrives and computers are small (chapter 19).

## Exercises
1. Count: how many non-zero $6\times3$ blocks has $E$ in the demo? (One per observation: 3 132.)
2. Free camera 1 as well, then look at the smallest eigenvalues of $S$.
3. Replace `Hpi` by the inverse without damping. When does it fail? (A point seen once.)

## Mirror
| | |
|---|---|
| project code | `vslam/cpp/include/vs/map.hpp` (points by inverse distance, both cameras, softly held older keyframes); the first half of the pipeline in Python: `code/ch31_stereo_vo.py` (chapter 31) |
| what the experiment showed | without steps 5 and 6 done well: 5 cm error within 10 m, but metres after 250 m |
| link to lidar | GLIM's global mapping and BALM are bundle adjustment for lidar (chapter 14): poses against raw geometry instead of against frozen relative poses |
