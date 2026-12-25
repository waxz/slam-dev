# 12. The IMU: error states and preintegration

*Level: advanced. Needs: chapters 3, 5, 8. Code: [`code/ch12_imu.py`](code/ch12_imu.py).*

Read next: Solà, *Quaternion kinematics for the error-state Kalman filter* (arXiv 1711.02508); Forster et al., *On-Manifold Preintegration* (arXiv 1512.02363).

## Strapdown integration

State: rotation $R$ (body to world), velocity $v$, position $p$, biases $b_g,b_a$. With measured $\tilde\omega,\tilde a$ and gravity $\mathbf g=(0,0,-9.81)$:

$$\dot R=R(\tilde\omega-b_g-n_g)^\wedge,\qquad \dot v=R(\tilde a-b_a-n_a)+\mathbf g,\qquad \dot p=v .$$

One step of $\Delta t$: $R\leftarrow R\,\mathrm{Exp}((\tilde\omega-b_g)\Delta t)$, $\ v\leftarrow v+(R(\tilde a-b_a)+\mathbf g)\Delta t$, $\ p\leftarrow p+v\Delta t+\frac12(\cdot)\Delta t^2$.
Use the rotation at the *middle* of the step for the acceleration: one more line, one order more accurate.

With uncorrected biases the demo is off by 5 cm after 1 s, 2.5 m after 5 s, 144 m after 20 s.

## Error-state Kalman filter (ESKF)

Do not put a rotation into a Kalman filter. Keep a **nominal** state (integrated as above) and filter only the small **error** $\delta x=(\delta p,\delta v,\delta\theta,\delta b_a,\delta b_g)$, which is a plain vector near zero:

$$\delta\dot p=\delta v,\quad \delta\dot v=-R(\tilde a-b_a)^\wedge\delta\theta-R\,\delta b_a-Rn_a,\quad \delta\dot\theta=-(\tilde\omega-b_g)^\wedge\delta\theta-\delta b_g-n_g .$$

Read the second equation: a tilt error $\delta\theta$ turns gravity's reaction into a false horizontal acceleration of $g\,\delta\theta$. 0.1° gives 1.7 cm/s².

Cycle: integrate the nominal state; propagate $P\leftarrow FPF^\top+Q$; when a pose arrives, compute the correction $\delta x=K r$, **inject** it ($R\leftarrow R\,\mathrm{Exp}(\delta\theta)$, others add), and reset the error to zero.

Demo: a pose at 10 Hz with 2 cm noise per axis (3.5 cm in length). The filter gives **1.55 cm** at 200 Hz and finds the biases to 0.0005 rad/s and 0.012 m/s².

Biases become observable only through motion: accelerometer bias and tilt look alike until you rotate.

## Preintegration

In a smoother (chapter 9) the state at time $i$ changes at every iteration. Integrating hundreds of samples again each time is wasteful. Move everything that depends on the state at $i$ to the other side:

$$\begin{aligned}
\Delta R_{ij}&=R_i^\top R_j=\textstyle\prod_k\mathrm{Exp}((\tilde\omega_k-b_g)\Delta t)\\
\Delta v_{ij}&=R_i^\top(v_j-v_i-\mathbf g\Delta t_{ij})=\textstyle\sum_k\Delta R_{ik}(\tilde a_k-b_a)\Delta t\\
\Delta p_{ij}&=R_i^\top(p_j-p_i-v_i\Delta t_{ij}-\tfrac12\mathbf g\Delta t_{ij}^2)=\textstyle\sum_k\big[\Delta v_{ik}\Delta t+\tfrac12\Delta R_{ik}(\tilde a_k-b_a)\Delta t^2\big]
\end{aligned}$$

The right sides contain only measurements and biases. ($\Delta v$ and $\Delta p$ are *not* the physical changes of velocity and position; they are defined so that the state drops out.) The left sides minus the right sides are the **IMU factor**'s nine residuals.

**When the bias changes**, correct to first order instead of integrating again:

$$\Delta R(b_g+\delta)\approx\Delta R\,\mathrm{Exp}\Big(\frac{\partial\Delta R}{\partial b_g}\delta\Big),\qquad \Delta p(b+\delta)\approx\Delta p+\frac{\partial\Delta p}{\partial b_g}\delta_g+\frac{\partial\Delta p}{\partial b_a}\delta_a .$$

The derivatives are accumulated along with the sums (`Preintegration.add`). In the demo, for 1 s and the full bias as the change: 38 mm of error without the correction, **0.046 mm** with it.

**Its covariance** is propagated by the same recursion, $\Sigma\leftarrow A\Sigma A^\top+B\,\mathrm{diag}(\sigma_g^2,\sigma_a^2)B^\top$. The demo compares it with 200 simulated noise draws: 7.3 against 7.8 mm/s, 2.08 against 2.20 mm. Do this test for your own: a covariance that is wrong by a factor of 10 ruins fusion silently.

Noise units: data sheets give densities, $\mathrm{rad/s/\sqrt{Hz}}$. For samples at $\Delta t$: $\sigma=\text{density}/\sqrt{\Delta t}$. In practice multiply the data sheet's numbers by 3–10; vibration and scale errors are not in them.

## Initialisation

Before the IMU helps you must know gravity's direction, the velocity and the biases.
- **At rest** (robots): average 1–3 s. Mean gyro is $b_g$; the mean accelerometer points up; $b_a$ stays unknown at first.
- **Moving** (phones, drones): solve for them from a few seconds of camera or lidar motion (chapter 19).

## Exercises
1. Derive $\frac12bt^2$ and $\frac16g\,b_g\,t^3$, and check them against the demo's 5 s number.
2. In `eskf`, start with a yaw error of 90° and pose measurements in the true frame. Does it converge?
3. Remove `Jr` from the propagation of `dR_bg` (use $I$). At which turn rate does it start to matter?

## Mirror
| | |
|---|---|
| project code | `ImuOdometry` in `l3d/frontend.hpp`: gyro only, fixed-gain bias |
| experiments | `lidar3d_slam/README.md`: the gyro integrated over the *wrong window* (half a sweep late) was wrong by 1.67° rms per sweep, the right one by 0.20° |
| accelerometer | `l3d/level.hpp`: tilt of the lidar map, 20 s late (chapter 27); full inertial state: `vslam/cpp/include/vs/imu.hpp` |
| open | `slam3d` predicts without the accelerometer |
