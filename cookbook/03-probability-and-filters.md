# 3. Uncertainty and filters

*Level: beginner to intermediate. Needs: chapter 2, basic probability. Code: [`code/ch03_filters.py`](code/ch03_filters.py).*

## Belief

A robot does not know where it is; it holds a **belief**: a probability for each possible place. Two things change it:

- **Moving** spreads the belief out (motion is uncertain).
- **Seeing** sharpens it (places that do not explain the measurement lose probability).

Try it with ten cells in a ring and doors at cells 0, 1 and 4. The robot starts lost and sees a door, moves 1, sees a door, moves 3, sees a door. Only
one start explains all three. The program gives **0.87** for cell 4.

That is the whole **Bayes filter**. With state $x$, control $u$ and measurement $z$:

$$\text{predict:}\quad \overline{bel}(x_t)=\int p(x_t\mid x_{t-1},u_t)\,bel(x_{t-1})\,dx_{t-1}\qquad\text{correct:}\quad bel(x_t)=\eta\;p(z_t\mid x_t)\,\overline{bel}(x_t)$$

$\eta$ makes it sum to one. Everything assumes the **Markov property**: given $x_t$, the past adds nothing. Real sensors break this (chapter 24).

The filters of robotics differ only in how they store $bel$: a histogram (as above), a Gaussian, or samples.

## Gaussians

$$\mathcal N(x;\mu,\Sigma)=\frac{1}{\sqrt{(2\pi)^n|\Sigma|}}\exp\!\big(-\tfrac12(x-\mu)^\top\Sigma^{-1}(x-\mu)\big)$$

- $\Sigma$ (covariance) says how far off you may be, in which direction. $\Lambda=\Sigma^{-1}$ (**information**) says how much you know. Information adds up.
- Linear map: $y=Ax+b \Rightarrow \mu_y=A\mu+b,\ \Sigma_y=A\Sigma A^\top$. This one line gives most of filtering.
- The exponent $d^2=(x-\mu)^\top\Sigma^{-1}(x-\mu)$ is the squared **Mahalanobis distance**: distance in units of uncertainty. For a true Gaussian it follows
  $\chi^2_n$: with 2 dimensions, 95 % of samples have $d^2<5.99$; with 3, $<7.81$; with 1, $<3.84$. You will meet these numbers as thresholds everywhere.

**Fusing two measurements of one number**, $z_1\pm\sigma_1$ and $z_2\pm\sigma_2$. Multiply the Gaussians:

$$\frac1{\sigma^2}=\frac1{\sigma_1^2}+\frac1{\sigma_2^2},\qquad \mu=\sigma^2\Big(\frac{z_1}{\sigma_1^2}+\frac{z_2}{\sigma_2^2}\Big)=z_1+\underbrace{\frac{\sigma_1^2}{\sigma_1^2+\sigma_2^2}}_{K}(z_2-z_1).$$

The gain $K$ moves the estimate towards the new value, more when the old one was uncertain. This *is* the Kalman filter.

## The Kalman filter

Model: $x_t=Fx_{t-1}+Bu_t+w,\ w\sim\mathcal N(0,Q)$ and $z_t=Hx_t+v,\ v\sim\mathcal N(0,R)$.

$$\begin{aligned}
\text{predict: }&\hat x^-=F\hat x+Bu, & P^-&=FPF^\top+Q\\
\text{correct: }&S=HP^-H^\top+R,\quad K=P^-H^\top S^{-1}, & \hat x&=\hat x^-+K(z-H\hat x^-),\quad P=(I-KH)P^-
\end{aligned}$$

$z-H\hat x^-$ is the **innovation**: how much the measurement surprises you. $S$ is how much surprise is normal.

*Where it comes from.* The posterior is the product of the prediction and the likelihood, so minimise
$\|x-\hat x^-\|^2_{P^-}+\|z-Hx\|^2_R$ with $\|e\|^2_\Sigma=e^\top\Sigma^{-1}e$. Setting the derivative to zero gives $P^{-1}=(P^-)^{-1}+H^\top R^{-1}H$ and
$\hat x=\hat x^-+PH^\top R^{-1}(z-H\hat x^-)$. The matrix inversion lemma turns $PH^\top R^{-1}$ into $P^-H^\top S^{-1}$. Two forms of the same gain: one inverts a
matrix of the measurement's size, the other one of the state's size. FAST-LIO became fast by using the second (chapter 13).

In the demo a constant-velocity filter turns 30 cm position noise into **12.6 cm**, and also estimates the velocity, which nobody measured.

## Is the filter honest? NEES and NIS

A filter reports its own uncertainty. Check it:

- **NEES** $=(x-\hat x)^\top P^{-1}(x-\hat x)$, needs the truth. Its average must be the state's dimension $n$.
- **NIS** $=\nu^\top S^{-1}\nu$ with the innovation $\nu$, needs no truth. Its average must be the measurement's dimension.

Too large: the filter is **overconfident**, the dangerous direction. The demo's average over 50 runs is 1.89 for $n=2$. Good.

## Nonlinear models: the extended Kalman filter

Motion with a heading is nonlinear. The EKF linearises: propagate the mean through $f$ and $h$, the covariance through their Jacobians
$F=\partial f/\partial x$ and $H=\partial h/\partial x$ at the current estimate. If the estimate is bad, the Jacobians are bad. Remedies: iterate the correction
(iterated EKF, the core of FAST-LIO), use samples (unscented filter), keep only the *error* in the filter (chapter 12), or keep the whole
path and solve again (chapter 4).

## Particle filters

Store the belief as $N$ samples. Predict: move each with random noise. Correct: weight each by $p(z\mid x)$. Resample when the effective number
$1/\sum w_i^2$ falls below about half. It can hold several hypotheses at once, so it can start lost: in the demo 2000 particles find the robot from three
range measurements, 12 cm off at once and 7 cm after 40 steps.

The cost: samples needed grow exponentially with the dimension. 2-D pose: fine. 6-D pose: hard. Pose plus map: only with a trick, **Rao–Blackwellisation**: given the path,
the landmarks are independent, so each particle samples a path and carries its own map (FastSLAM, GMapping).

Two practical traps: with a very precise sensor nearly all particles get zero weight (inflate the sensor noise, as the demo does: 0.2 m instead of the
true 0.1 m), and resampling too often kills diversity.

## Exercises
1. Two thermometers: 20.0 ± 1.0 and 22.0 ± 0.5. Fuse them. (21.6 ± 0.45)
2. In `kalman()`, tell the filter a measurement noise of 0.1 m instead of 0.3 m. What happens to the rmse, and to the NEES? Which one warns you?
3. Prove $(I-KH)P^-(I-KH)^\top+KRK^\top=(I-KH)P^-$ for the optimal $K$. Why do implementations prefer the left side (Joseph form)?

## Mirror
| | |
|---|---|
| project code | gyro bias learning in `frontend.hpp` (a fixed-gain observer); the 2-D odometry module |
| experiment | `code/ch03_filters.py` |
| open | our 3-D front end has no covariance: it cannot say how sure it is. LioDiag's sigmas come from one match only |
