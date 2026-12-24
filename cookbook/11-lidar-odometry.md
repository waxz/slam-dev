# 11. 3-D lidar odometry

*Level: advanced. Needs: chapters 5, 7, 8. Code: `ch07_icp.py`, and [`code/ch13_lio3d.py`](code/ch13_lio3d.py) with `--no-gyro`.*

The loop is always the same. The papers differ in how they fill the boxes:

```
sweep ─► filter ─► deskew ─► predict ─► associate + align against a local map ─► insert into the map
```

## Deskewing

Point $i$ was measured at time $t_i$ in the sensor frame *of that moment*. Move it to a reference time: $p^*=T_{ref}^{-1}T(t_i)\,p$. With a constant velocity over the sweep, $s=(t_i-t_{ref})$:

$$p^*=\mathrm{Exp}(s\,\omega)\,p+s\,v .$$

Take $\omega$ from the gyro when you have one. **Which reference?** There is no agreement: KISS-ICP's paper says the start, its code the end; FAST-LIO the end; GLIM the start; DLIO the median point. A pose is meaningless until you know (and stamp it accordingly). We use the middle: the largest extrapolation is then half a sweep.

Evidence that it matters: DLIO, Table I, on a sequence with up to 3.5 rad/s: no deskew 0.196 m, discrete 0.080, continuous 0.061 m. On our small program, see chapter 13.

A warning: the KITTI odometry clouds are **already** compensated. A good KITTI score says nothing about deskewing.

## Choosing points

**LOAM** (2014) keeps few, good points. On each ring compute

$$c=\frac{1}{|S|\,\|X_i\|}\Big\|\sum_{j\in S}(X_i-X_j)\Big\|,$$

take the largest as edges and the smallest as planes, and match edges to lines, planes to planes. This made real-time 3-D odometry possible. Its cost: it needs rings, and thresholds per sensor.

**Everyone since 2021** keeps many points: voxel-grid downsampling, then all points to planes. Simpler, sensor independent, and affordable with better maps.

## The local map

| structure | insert, search | used by |
|---|---|---|
| k-d tree rebuilt per scan | $O(n\log n)$ | LOAM, LIO-SAM |
| ikd-Tree, incremental | $O(\log n)$; rebalances in a second thread | FAST-LIO2 |
| voxel hash, ≤ 20 points per voxel | $O(1)$; look in 27 or 19 voxels | KISS-ICP, CT-ICP, ours |
| voxel hash with one Gaussian or plane | $O(1)$ | VGICP/GLIM, VoxelMap |

Points per voxel need a minimum spacing, or the first scan fills every slot. KISS-ICP's code uses $\sqrt{v^2/N}$ (22 cm for 1 m voxels), which its paper does not mention.

**VoxelMap's idea** deserves a formula. A plane is estimated from noisy points and a noisy pose, so its normal and centre have a covariance $\Sigma_{n,q}$. The residual $d=n^\top(p-q)$ then has the variance

$$\sigma_d^2=J\begin{bmatrix}\Sigma_{n,q}&0\\0&\Sigma_p\end{bmatrix}J^\top,\qquad J=[(p-q)^\top,\,-n^\top,\,n^\top],$$

used both to accept a match ($|d|<3\sigma_d$) and to weight it. A point far from a small patch gets a weak vote: lever arm. In its ablation the uncertainty model brings most of the gain (KITTI 4.5 → 2.9 m).

## KISS-ICP: how little is enough

Point-to-point ICP, constant velocity, a voxel hash, seven parameters. The one clever part: how far from the prediction do solutions usually land? Collect $\delta=2r_{max}\sin(\theta/2)+\|t\|$ over past sweeps, take the RMS $\sigma_t$, use $3\sigma_t$ as the pairing gate and $\sigma_t/3$ as the kernel width. It reaches 0.50 % on KITTI, level with systems of 30–100 parameters. It drifts by metres on a shaken drone (Traj-LO, Table II), where a constant velocity is false.

*Paper against code:* the kernel constant in the code is three times the paper's; the RMS never forgets its start value of 2 m, so the first gate is 6 m; deskewing goes to the end of the sweep.

## Continuous time

If motion inside a sweep is not constant, estimate it: **CT-ICP** gives each sweep two poses, start and end, and interpolates; consecutive sweeps may jump slightly. **Traj-LO** uses linear pieces of 30 ms in a window. **RESPLE** makes the control points of a B-spline the state of a filter; every point is used at its own time, and there is no deskew step at all.

## A common trap: planes that cannot pass the origin

A-LOAM, LIO-SAM and FAST-LIO2 fit a plane by solving $n^\top x=-1$. That form cannot describe a plane through the world origin. Use the smallest eigenvector of the centred covariance instead.

## Case: a stairwell, where one resolution does not fit
Newer College "stairs": three floors up and down, 119 s. In the stairwell 77 % of the points are nearer than 0.8 m, and the planes facing up are steps 17 cm high.

| | result |
|---|---|
| FAST-LIO2, stock (ignores points under 4 m) | diverged |
| FAST-LIO2, blind zone 1 m | 0.42 m |
| GLIM odometry, stock (voxels ≥ 25 cm) | 1.7–2.5 m |
| GLIM, voxels from 10 cm, by scene size | 0.11–0.17 m |
| slam3d, fixed 0.3 m filter | 0.13 m median, sometimes 2 m |
| slam3d, filter refined until 1 500 points remain | **0.083 m** median, 0.064–0.099 |

If voxels are larger than the steps, all steps average into a ramp, height has no information, and the pose floats vertically. *Resolution must follow the scene.* The number of surviving points is a simple, robust signal for that.

## Comparing the field

KITTI relative error (training): CT-ICP 0.53 %, KISS 0.50, GenZ 0.51, Traj-LO 0.50. The differences are below 0.05 %: that benchmark no longer separates good methods. Stairs, corridors and shaking do.

## Exercises
1. How large is the skew at 1.5 m/s and 100 °/s for a point 20 m away, with the reference at the start? At the middle?
2. Give the voxel hash of 1 m a cap of 20 points and no minimum spacing. What does the map of a wall look like after ten sweeps?
3. Prove that $n^\top x=-1$ fails for planes through the origin, and estimate how far away the origin must be for a 1 mm error with 5 noisy points.

## Mirror
| | |
|---|---|
| project code | `l3d/frontend.hpp`: `run_curve` (gyro deskew), `IVoxMap`, `PointToPlaneICP`, `pre.target_n` |
| experiments | `lidar3d_slam/README.md`, "Stairs: one resolution does not fit"; `docs/glim_lessons.md` |
| feedback | reading the FAST-LIO papers showed that our README's "1.2 ms per scan" was the time of the Kalman gain only; corrected |
