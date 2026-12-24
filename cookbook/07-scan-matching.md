# 7. Scan matching: how two scans become one motion

*Level: intermediate. Needs: chapters 4 and 5. Code: [`code/ch07_icp.py`](code/ch07_icp.py).*

## The task

Two point clouds of the same place, seen from two poses. Find $T$ that lays the first on the second. If we knew which point corresponds to which, the answer would be one formula. If we knew $T$, the correspondences would be obvious (nearest points). So: alternate. That is **ICP**, the iterative closest point algorithm.

```
T = first guess
repeat:
    for each source point p:  q = nearest target point to T p     (association)
    T = argmin over T of the distances                              (alignment)
until T stops changing
```

## Alignment with known pairs: a closed form

Minimise $\sum\|q_i-(Rp_i+t)\|^2$. The best $t$ aligns the centroids: $t=\bar q-R\bar p$. Then maximise $\mathrm{tr}(R\,H)$ with $H=\sum(p_i-\bar p)(q_i-\bar q)^\top$. With the SVD $H=USV^\top$,

$$R=V\,\mathrm{diag}(1,1,\det(VU^\top))\,U^\top .$$

The determinant prevents a mirror image. This is `umeyama` in `lie.py`; it returns in trajectory alignment (chapter 24) and robust registration (22).

## Point to point, point to plane

Two scans never hit the same points of a wall. Forcing points together pulls the scan *along* the wall towards the sampling pattern. Better: let points slide on the surface and penalise only the distance to it. With the target's normal $n$:

$$r=n^\top(Rp+t-q),\qquad \frac{\partial r}{\partial(\rho,\phi)}=\big[\;n^\top R\quad (p\times R^\top n)^\top\;\big]\quad\text{for }T\leftarrow T\,\mathrm{Exp}(\rho,\phi).$$

In a simulated room (1 cm noise):

| | error | iterations |
|---|---|---|
| point to point | 9.50 mm, 0.162° | 33 |
| point to plane | **0.81 mm, 0.014°** | 13 |

One family with a slider: weight each pair by a matrix $\Lambda$. $\Lambda=I$ is point to point, $nn^\top$ point to plane, $I-dd^\top$ point to line. **GICP** gives every point a small covariance, flat along its surface, on *both* clouds:

$$T=\arg\min_T\sum_i d_i^\top\big(C_i^B+TC_i^AT^\top\big)^{-1}d_i,\qquad C=R_n\,\mathrm{diag}(\epsilon,1,1)\,R_n^\top \quad\text{(GICP Eq. 2)}$$

Pairs whose surfaces disagree get a weak weight by themselves. Two facts often told wrongly: GICP still finds pairs by plain Euclidean distance (its §III-A), and its covariances are shapes, not sensor noise. $\epsilon$ is "a small constant" in the paper and $10^{-3}$ in most programs, so the Hessian is **not** a calibrated information matrix.

## Normals

Take the $k$ nearest neighbours, centre them, and compute the covariance's eigenvectors. The one with the smallest eigenvalue is the normal. $\lambda_0\ll\lambda_1$ means flat. Choices that matter more than the solver: $k$, or the radius; whether neighbours come from one scan (sparse between rings) or from a map (dense); and rejecting patches that are not flat.

## What decides success

1. **The first guess.** ICP finds the *nearest* minimum. Feed it a prediction (wheels, IMU, constant velocity), and shrink the pairing distance as it converges (1.0, 0.7, 0.5, 0.3 m).
2. **Where the normals point.** Next section.
3. **Outliers.** Moving people, new areas. A gate plus a robust kernel (chapter 4).

## Degeneracy: a corridor has thousands of good points and still fails

The information matrix $H=\sum J^\top J$; its translation part is $\sum nn^\top$. In a long corridor no normal points along the axis.

| 40 m corridor | share of information along the weakest direction | error along it |
|---|---|---|
| end walls in view | 0.0388 | 2 mm |
| end walls out of range | 0.0051 | **201 mm**: most of the 300 mm start error is still there |

Note the second number: 0.0051, not 0. Noise in the normals creates *false* information along the axis. If you divide by it, the matcher will report a tight covariance for a direction it never saw. Always look at the ratio to the other directions, or count the points whose normals really support a direction (X-ICP, chapter 23).

## Searching instead of descending

ICP needs a guess within its basin. **Correlative matching** tries all poses in a window on a grid and takes the best score. Exhaustive search at 5 cm and 0.5° over ±7 m and ±30° is millions of poses per scan. **Branch and bound** makes it cheap (Cartographer): let a coarse cell's score be $\sum_k\max(\text{map in the cell})$. A sum of maxima is never less than the maximum of the sums, so the coarse score bounds every pose inside. If the bound is below the best found so far, skip the whole cell. The result is the exact optimum of the discretised problem.

## Exercises
1. Derive the point-to-plane Jacobian above.
2. In `ch07_icp.py`, start with 1 m and 30° of error. Which variant fails first? Add a coarse stage with large gates.
3. Remove the normals' noise in the corridor. What becomes of the 0.0051?

## Mirror
| | |
|---|---|
| project code | `PointToPlaneICP`, `PointToPointICP` in `l3d/frontend.hpp`; loop registration in `backend.hpp`; GPU matching in `cpp_frontend` |
| experiments | `docs/glim_lessons.md` (corridor pairs biased by 5 cm while their information claimed certainty) |
| what it taught us | never read certainty along a corridor from a GICP Hessian |
