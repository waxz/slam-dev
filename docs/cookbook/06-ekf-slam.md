# 6. EKF-SLAM and the problem of consistency

*Level: intermediate to advanced. Needs: chapters 3 to 5. Code: `ekf_slam` in [`code/ch03_filters.py`](code/ch03_filters.py).*

## The classic formulation

One Gaussian over the robot *and* all landmarks: $x=(x_R, m_1,\dots,m_n)$, with a full covariance

$$P=\begin{bmatrix}P_{RR}&P_{Rm}\\P_{mR}&P_{mm}\end{bmatrix}.$$

- **Predict:** only $x_R$ moves; $P_{RR}$ grows, and $P_{Rm}\leftarrow F P_{Rm}$.
- **See landmark $j$** (range $r$ and bearing $\beta$): with $d=m_j-p$, $q=\|d\|^2$,

$$h=\begin{bmatrix}\sqrt q\\\mathrm{atan2}(d_y,d_x)-\theta\end{bmatrix},\quad H_R=\begin{bmatrix}-d_x/\sqrt q&-d_y/\sqrt q&0\\d_y/q&-d_x/q&-1\end{bmatrix},\quad H_{m_j}=\begin{bmatrix}d_x/\sqrt q&d_y/\sqrt q\\-d_y/q&d_x/q\end{bmatrix}.$$

- **New landmark:** add it at $p+r(\cos,\sin)(\theta+\beta)$ and give it the robot's uncertainty *and correlation*: $P_{m\cdot}=G_xP_{R\cdot}$, $P_{mm}=G_xP_{RR}G_x^\top+G_zRG_z^\top$.

**The correlations are the point.** All landmarks were seen from the same uncertain robot, so their errors are shared. When the robot sees landmark 1 again, all the others move too. Drop $P_{Rm}$ and loop closing stops working.

**Cost:** each update touches the full $P$: $O(n^2)$ time and memory. A few hundred landmarks. That, and the next section, ended its reign.

## It lies about its own certainty

30 simulated runs, two loops around 12 landmarks, checked with NEES (chapter 3; 3 expected for a planar pose):

| | mean NEES at the end |
|---|---|
| EKF-SLAM | **4.4** |
| the same, Jacobians evaluated at the true state | 3.1 |

The filter is too confident, although the noise model is exact. The second row shows why: the Jacobians.

**Observability.** Move and turn the whole world, robot and map together: no measurement changes. In the plane that is 3 unobservable directions (4 for a camera or lidar with an IMU: position and yaw; 7 for one camera: also scale). The linearised system must not know anything about them. For the system linearised at the truth, the null space $N$ satisfies
$H_kF_{k-1}\cdots F_0N=0$ for every $k$. When $F$ and $H$ are evaluated at *different* estimates of the same state, before and after an update, the product is no longer zero. One direction, the global heading, seems
to receive information. The filter believes it knows its yaw from nothing, and grows overconfident.

**Remedies** (used by every serious filter of chapters 13 and 19):

| name | idea |
|---|---|
| FEJ, first-estimate Jacobians | evaluate the Jacobians of a state always at its *first* estimate; keep the residual at the latest |
| OC, observability constrained | correct $F$ and $H$ so that the null space stays |
| right-invariant EKF | define the error on the group so that the null space does not depend on the estimate |
| smoothing | re-linearise all terms at one common point; the null space is then right. The problem returns when old states are marginalised, and with it FEJ (DSO, VINS systems) |

This is one of the deepest and most practical ideas in state estimation. The symptom to remember: *a yaw covariance that shrinks although nothing measures yaw*.

## What survives of EKF-SLAM

- The robot state plus a *few* extra states in a filter: MSCKF, FAST-LIO, OpenVINS.
- The understanding of correlation, gating and consistency.
- The information form: $\Lambda=P^{-1}$ is nearly sparse while $P$ is dense. Keeping the past poses makes it exactly sparse: chapter 9.

## Data association
Which landmark did I see? Gate with the Mahalanobis distance of the innovation, $\nu^\top S^{-1}\nu<\chi^2_{2,0.99}=9.21$; take the nearest; prefer joint compatibility (all matches together) to one-by-one tests when landmarks are close. One wrong association in an EKF can never be undone.

## Exercises
1. Set the initial heading uncertainty to 0.1 rad and drive one loop. Which landmark has the smallest covariance at the end, and why?
2. In the code, zero the cross-covariances after each step. Plot the error at loop closure.
3. Show that $N=[I_2,\,Jp;\ 0,1;\ I_2,\,Jm_j]$ (with $J$ the 90° rotation) is in the null space of $H$ above, when $p$ and $m_j$ are the values used in $H$.

## Mirror
| | |
|---|---|
| project code | none: our front ends keep no joint covariance |
| experiment | `ekf_slam(true_jacobians=True/False)` |
| what it means for us | if we add an iterated filter to slam3d (chapter 13), its yaw must stay unobservable: test it with NEES first |
