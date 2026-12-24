# 5. Rotations done right: SO(3) and SE(3)

*Level: intermediate. Needs: chapters 2 and 4. Code: [`code/lie.py`](code/lie.py), 100 lines, every formula tested against numbers.*

Source to read next: Solà, Deray, Atchuthan, *A micro Lie theory for state estimation in robotics* (arXiv 1812.01537).

## The difficulty

Optimisers add: $x\leftarrow x+\delta$. The sum of two rotation matrices is not a rotation. We need a way to say "a small change of a rotation" with three free numbers.

## The exponential map

Turn at the constant rate $\omega$ (rad/s, body axes). The attitude obeys $\dot R=R\,\omega^\wedge$, where the **hat** makes a cross product into a matrix:

$$\omega^\wedge=\begin{bmatrix}0&-\omega_z&\omega_y\\\omega_z&0&-\omega_x\\-\omega_y&\omega_x&0\end{bmatrix},\qquad \omega^\wedge v=\omega\times v .$$

The solution after one second is $R=\exp(\omega^\wedge)$. With $\phi=\theta\,n$ (angle times axis), the series collapses because $(n^\wedge)^3=-n^\wedge$:

$$\mathrm{Exp}(\phi)=I+\frac{\sin\theta}{\theta}\phi^\wedge+\frac{1-\cos\theta}{\theta^2}(\phi^\wedge)^2\qquad\text{(Rodrigues)}$$

$\mathrm{Log}$ is the inverse: $\theta=\arccos\frac{\mathrm{tr}R-1}2$, axis from $R-R^\top$. In code, use $\mathrm{atan2}$ (arccos is inaccurate near 0) and treat $\theta\to0$ and $\theta\to\pi$ separately.

So every rotation has a 3-vector name, unique below 180°. The space of these vectors is the **tangent space**; there we may add, average and have covariances.

## Plus and minus for rotations

$$R\boxplus\delta=R\,\mathrm{Exp}(\delta),\qquad R_2\boxminus R_1=\mathrm{Log}(R_1^\top R_2).$$

Replace $+$ and $-$ in chapter 4 by these and Gauss–Newton works on rotations. Here $\delta$ is a **right** (local, body-frame) perturbation. Many papers use the **left** one, $\mathrm{Exp}(\delta)R$ (world frame). Both are fine; mixing
them is the classic bug. The two are linked by the adjoint: $R\,\mathrm{Exp}(\delta)=\mathrm{Exp}(R\delta)\,R$.

## The two Jacobians you need

**1. Rotating a point.** $R\,\mathrm{Exp}(\delta)\,p\approx R(p+\delta\times p)=Rp-Rp^\wedge\delta$, so

$$\frac{\partial(Rp)}{\partial\delta}=-R\,p^\wedge .$$

**2. The right Jacobian.** $\mathrm{Exp}(\phi+\delta)\approx\mathrm{Exp}(\phi)\,\mathrm{Exp}(J_r(\phi)\delta)$ with

$$J_r(\phi)=I-\frac{1-\cos\theta}{\theta^2}\phi^\wedge+\frac{\theta-\sin\theta}{\theta^3}(\phi^\wedge)^2,\qquad J_r^{-1}(\phi)=I+\tfrac12\phi^\wedge+\Big(\frac1{\theta^2}-\frac{1+\cos\theta}{2\theta\sin\theta}\Big)(\phi^\wedge)^2 .$$

Then $\mathrm{Log}(R\,\mathrm{Exp}(\delta))\approx\mathrm{Log}(R)+J_r^{-1}(\mathrm{Log}R)\,\delta$. For small residuals $J_r\approx I$, and many programs simply use $I$. Know when you do. The left one is $J_l(\phi)=J_r(-\phi)$.

## SE(3): rotation and translation together

A twist $\xi=(\rho,\phi)$. $\mathrm{Exp}(\xi)=\begin{bmatrix}\mathrm{Exp}(\phi)&J_l(\phi)\rho\\0&1\end{bmatrix}$: driving and turning at once follows a screw, so the end point is not $\rho$ but $J_l\rho$.

$$T\,\mathrm{Exp}(\xi)\,T^{-1}=\mathrm{Exp}(\mathrm{Ad}_T\,\xi),\qquad \mathrm{Ad}_T=\begin{bmatrix}R&t^\wedge R\\0&R\end{bmatrix}.$$

The term $t^\wedge R$ says: a small rotation error becomes a position error proportional to the distance. It is chapter 1's "one degree over 100 m", as a matrix.

**A relative-pose residual**, the heart of chapter 9: $r=\mathrm{Log}(Z^{-1}T_i^{-1}T_j)$. For right perturbations

$$\frac{\partial r}{\partial\xi_j}=J_r^{-1}(r),\qquad \frac{\partial r}{\partial\xi_i}=-J_r^{-1}(r)\,\mathrm{Ad}_{T_j^{-1}T_i}.$$

*Derivation.* $Z^{-1}(T_i\mathrm{Exp}(\xi_i))^{-1}T_j=Z^{-1}\mathrm{Exp}(-\xi_i)T_i^{-1}T_j=Z^{-1}T_i^{-1}T_j\,\mathrm{Exp}(-\mathrm{Ad}_{T_j^{-1}T_i}\xi_i)$, then apply $\mathrm{Log}$.

Some programs treat rotation and translation separately ($R\leftarrow R\,\mathrm{Exp}(\delta_\phi)$, $t\leftarrow t+\delta_t$). Simpler, equally valid, different numbers in the covariance.

## Covariance of a pose

$T=\bar T\,\mathrm{Exp}(\xi),\ \xi\sim\mathcal N(0,\Sigma)$. The Gaussian lives in the tangent space at $\bar T$. A robot with uncertain heading that drives straight ends in a banana-shaped cloud; in $(x,y)$ that is no Gaussian, in $\xi$ it nearly is.

Composition, first order: $\Sigma_{12}\approx \mathrm{Ad}_{T_2}^{-1}\Sigma_1\mathrm{Ad}_{T_2}^{-\top}+\Sigma_2$.

## Conventions table: read it before you exchange data

| | perturbation | order in the 6-vector |
|---|---|---|
| this book | right | translation, rotation |
| slam-dev C++ (`perturb`) | left | rotation, translation |
| GTSAM `Pose3` | right | **rotation, translation** |
| g2o `EdgeSE3` | right | translation, rotation (quaternion part, **half** the angle) |
| FAST-LIO | right on SO(3), separate translation | position, rotation in the code |

An information matrix copied from one to another without permutation gives plausible, wrong results. Chapter 9 has the conversion rules.

## Exercises
1. Show that $R^\top R=I$ and $\dot R=R\omega^\wedge$ are consistent (differentiate the first).
2. Average five noisy rotations: start at one, average the $\mathrm{Log}(R^\top R_i)$, update, repeat. Why not average the matrices?
3. Run `lie.py`. Break one sign in `Jr` and see which test fails.

## Mirror
| | |
|---|---|
| project code | `l3d/se3.hpp`; `test_l3d.cc` checks the Jacobians by numbers |
| experiment | `python code/lie.py` |
| what it taught us | pick one convention per program and write it in the header |
