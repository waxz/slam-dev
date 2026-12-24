# 4. Least squares: the engine of modern SLAM

*Level: intermediate. Needs: chapter 3, matrix calculus. Code: [`code/ch04_least_squares.py`](code/ch04_least_squares.py).*

## From probability to sums of squares

Measurements $z_i=h_i(x)+v_i$ with $v_i\sim\mathcal N(0,\Sigma_i)$, independent. The most probable $x$ maximises the product of Gaussians. Take $-\log$: products become
sums, exponents become squares:

$$x^*=\arg\min_x\ \sum_i \underbrace{\big(h_i(x)-z_i\big)^\top\Sigma_i^{-1}\big(h_i(x)-z_i\big)}_{\|r_i(x)\|^2_{\Sigma_i}}$$

A prior on $x$ is one more term. That is **maximum a posteriori (MAP)** estimation, and every back end in this book is this formula. What changes is what $x$ holds and what the residuals $r_i$ are.

**Whitening.** With $\Sigma^{-1}=L L^\top$, use $\tilde r=L^\top r$: plain squares again, and each entry should be about 1 in size. If your final whitened residuals are
0.01 or 100, your sigmas are wrong. Look at them; few people do.

## Gauss–Newton

$r(x)$ is nonlinear. Linearise at the current guess, $r(x+\delta)\approx r+J\delta$, and solve the linear problem:

$$\underbrace{J^\top J}_{H}\,\delta=-J^\top r,\qquad x\leftarrow x+\delta .$$

$H$ is (twice) an approximate Hessian and, for whitened residuals, the **information matrix** of the result: $\mathrm{Cov}(x)\approx H^{-1}$. An eigenvalue near zero means there is a direction
in which the data say nothing. That fact returns in chapter 23.

## Levenberg–Marquardt

Far from the solution the linear model lies. Damp it: $(H+\lambda\,\mathrm{diag}H)\delta=-J^\top r$. If the cost falls, accept and lower $\lambda$ (towards Gauss–Newton); if not, reject and raise it (towards a
short downhill step). The function `lm()` does this in 20 lines.

## Robust kernels

One wrong match with a residual of 100 σ weighs as much as 10 000 good ones. Replace $r^2$ by $\rho(r^2)$ that grows more slowly. Minimising $\sum\rho(r_i^2)$ is done by
**iteratively reweighted least squares**: solve with weights $w_i=\rho'(r_i^2)$, recompute, repeat.

| kernel | $\rho(r^2)$ | weight $w$ | behaviour |
|---|---|---|---|
| none | $r^2$ | 1 | one outlier can ruin all |
| Huber | $r^2$ if $\lvert r\rvert\le k$, else $2k\lvert r\rvert-k^2$ | $\min(1,k/\lvert r\rvert)$ | convex; outliers still pull |
| Cauchy | $k^2\log(1+r^2/k^2)$ | $1/(1+r^2/k^2)$ | outliers fade; needs a fair start |
| Geman–McClure | $r^2/(1+r^2/k^2)$ | $1/(1+r^2/k^2)^2$ | outliers vanish; needs a good start |

A circle fitted to 100 points, 30 of them wrong: centre off by **91 cm** (least squares), 2.7 cm (Huber), 1.5 cm (Cauchy).

The stronger the kernel, the more local minima. A strong kernel protects a good solution, it does not find one. Chapter 22 shows how to have both.

## Jacobians without tears

Three ways: by hand, automatic differentiation (Ceres), or numeric. By hand is fastest at run time and wrong at first. Always compare with central differences:

$$J_{:,k}\approx\frac{r(x+\varepsilon e_k)-r(x-\varepsilon e_k)}{2\varepsilon},\quad \varepsilon\approx10^{-6}.$$

`numeric_jacobian` in `lie.py` does it, and every hand-made Jacobian in this book's code passes that test. Make it a unit test in yours.

## Sparsity

In SLAM each residual touches only one, two or three variables. $H$ is then almost empty: block $(i,j)$ is non-zero only if some residual joins $i$ and $j$. A sparse Cholesky factorisation solves
thousands of poses in milliseconds, *if* the elimination order is good (minimum degree, COLAMD). In chapter 9 the matrix of 120 poses is 2.6 % full.

**Schur complement**: with $x=(a,b)$,

$$\begin{bmatrix}A&E\\E^\top&C\end{bmatrix}\begin{bmatrix}\delta_a\\\delta_b\end{bmatrix}=\begin{bmatrix}u\\v\end{bmatrix}\ \Rightarrow\ (A-EC^{-1}E^\top)\,\delta_a=u-EC^{-1}v,\quad \delta_b=C^{-1}(v-E^\top\delta_a).$$

If $C$ is easy to invert (one small block per landmark), solve the small system first. This one identity appears as bundle adjustment (chapter 16), as marginalisation in sliding windows (17, 19), as the
MSCKF's null-space trick (19), and inside DROID-SLAM's network (20).

In terms of probability: $A-EC^{-1}E^\top$ is the information about $a$ after *forgetting* $b$ properly. Deleting the rows of $b$ instead would claim that $b$ was known exactly.

## Filter or smoother?

A Kalman filter is one Gauss–Newton step per measurement, with everything old marginalised. It never revisits a linearisation. A smoother keeps old states and can re-linearise. Strasdat's question "why filter?" was answered for
cameras by accuracy per computing time: keep keyframes, throw away most frames, optimise. For lidar with an IMU both are alive, and on easy data they tie (chapter 13).

## Case: a trust region in the wrong coordinates
Our 3-D matcher clamps each step to 0.5 m. It solved for the motion about the *world origin*. Far from the start, a small heading correction then needs a large translation, and the clamp cut it. Error on
math-hard: median **2.79 m**, up to 26 m. Solving about the sensor's position (one changed line in the Jacobian): **0.056 m**. The mathematics was equivalent; the damping was not. *Damping and clamps depend on the
parametrisation.*

## Exercises
1. Derive the weight of the Cauchy kernel from $\rho$.
2. Fit the circle with 60 % outliers from the same start. Which kernel survives? What does a better start change?
3. Show that marginalising a landmark seen by three poses connects those three poses in $H$ (fill-in).

## Mirror
| | |
|---|---|
| project code | `PointToPlaneICP::match` (Gauss–Newton with Huber and a clamp), `SparseLM` in `backend.hpp`, `match.center` |
| experiment | `lidar3d_slam/README.md`, "What was behind the tuned front-end parameters" |
| what it taught us | the section on clamps above |
