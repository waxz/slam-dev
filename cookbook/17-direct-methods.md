# 17. Direct methods: use the pixels themselves

*Level: advanced. Needs: chapters 5, 15. Code: [`code/ch17_direct.py`](code/ch17_direct.py).*

Source: Engel, Koltun, Cremers, *Direct Sparse Odometry* (arXiv 1607.02565).

## Idea

Feature methods first decide which pixels match, then compute geometry. Direct methods skip the matching: the right pose is the one under which *the images agree*. For a pixel $p$ of image 0 with depth $z$:

$$r_p(T)=I_1\big(\pi(T\,\pi^{-1}(p,z))\big)-\big(a\,I_0(p)+b\big),\qquad \min_{T,a,b}\sum_p\rho(r_p^2).$$

$a,b$ allow a change of exposure. The Jacobian is image gradient × projection × motion:

$$\frac{\partial r}{\partial\xi}=\nabla I_1\;\frac{\partial\pi}{\partial X}\;\frac{\partial(TX)}{\partial\xi}.$$

Any pixel with a gradient helps, also edges and weak texture where no corner is found.

## It only works nearby
An image is a rough function: the linear model holds for one or two pixels. Therefore **coarse to fine**: align blurred, small versions first. From the demo, sideways motion:

| motion in the image | coarse to fine | full resolution only |
|---|---|---|
| 4 px | 0.7 mm | 0.7 mm |
| 8 px | 0.4 mm | 155 mm |
| 16 px | 0.3 mm | 443 mm |
| 32 px | **971 mm** | 821 mm |

Each method has a cliff. Feature methods have none of this kind; that is their advantage for large motions and for loop closure.

## The exposure trap
Give the solver a free gain $a$ and offset $b$, and start 10 px off. The images do not correlate yet, so the best fit is $a\to0$, $b\to$ mean grey: a flat image "explains" everything, and the pull towards the right pose is gone. Demo: 971 mm of error with $a=0.025$. With $a,b$ started from the images' own contrast and brightness and held by a prior: **0.25 mm**. DSO has such priors on $a,b$ and, with known exposure times, on their size.

Leaving out $a,b$ altogether gives 0.42 mm here, although the exposure did change (gain 0.8, offset 0.1): with zero-mean texture and a Huber weight the pose survives. A badly held parameter is worse than none.

*General lesson: every nuisance parameter can explain away the signal. Give it a prior.*

## DSO in one page
- **Sparse and direct:** about 2 000 points in 7 keyframes, no smoothness prior. Points are independent given the poses, so the Schur trick of chapter 16 works with one inverse depth per point.
- **Photometric calibration:** response $G$, vignette $V$, exposure $t$: $I=G(tVB)$. Correct it first. Energy of one point in frame $j$, hosted by frame $i$, over an 8-pixel pattern (Eq. 4):

$$E_{pj}=\sum_{p\in\mathcal N_p}w_p\Big\|(I_j[p']-b_j)-\frac{t_je^{a_j}}{t_ie^{a_i}}(I_i[p]-b_i)\Big\|_\gamma,\qquad w_p=\frac{c^2}{c^2+\|\nabla I_i\|^2}.$$

- **Window with marginalisation:** old keyframes leave through a Schur complement. Then Jacobians must stay at their first estimate (FEJ, chapter 6), or the 7 gauge directions fill with false information.
- **Which keyframe leaves?** Not the oldest: keep the window spread in space.

*Paper against code:* marginalised information is multiplied by 0.25 "to account for inaccurate linearization points": a deliberate loosening the paper does not mention. After two iterations the step is projected off the gauge directions.

## Feature-based or direct?

| | features | direct |
|---|---|---|
| large motion, relocalisation, loops | yes | needs help |
| weak texture, edges | poor | good |
| exposure changes | mostly immune | must be modelled |
| rolling shutter, bad calibration | tolerant | sensitive: 1.5 px "reduce the accuracy by factor 10" (DSO's README) |

Hybrids (SVO) align directly for speed and refine on features.

The same trick returns in chapters 20 and 21: SfMLearner trains networks with this residual, and Gaussian-splatting SLAM tracks the camera with it.

## Exercises
1. Derive the $2\times3$ projection Jacobian and check it with `numeric_jacobian`.
2. Set `ab="free"` and start 2 px off instead of 10. Does $a$ collapse? Why not?
3. Add a bright square to 5 % of image 1. Compare the Huber threshold `k` at 0.02 and at 10.

## Mirror
| | |
|---|---|
| project code | `vslam/cpp/include/vs/patch.hpp`: patches of map points, warped by the plane around the point and aligned (chapter 31, steps 5 and 6) |
| experiment | `code/ch17_direct.py`: the exposure trap was found by our own demo failing |
