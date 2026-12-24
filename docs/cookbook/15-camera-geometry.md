# 15. Camera geometry

*Level: intermediate. Needs: chapters 2, 4, 5. Code: [`code/ch15_camera.py`](code/ch15_camera.py).*

## The pinhole

A camera at the origin looks along $+z$. A point $(X,Y,Z)$ in the camera's frame lands on the pixel

$$u=f_x\frac XZ+c_x,\qquad v=f_y\frac YZ+c_y,\qquad K=\begin{bmatrix}f_x&0&c_x\\0&f_y&c_y\\0&0&1\end{bmatrix}.$$

Dividing by $Z$ destroys depth: all points of one ray give the same pixel. $K^{-1}(u,v,1)^\top$ is that ray.

Real lenses bend rays. A polynomial in the distance from the centre corrects it (radial and tangential **distortion**); fisheye lenses need another model (Kannala–Brandt). Calibrate with a board; then remove distortion once, and work with rays.

**Fisheye (Kannala–Brandt, "equidistant" in Kalibr).** The distance from the centre follows the *angle* $\theta$ to the axis, not its tangent:

$$r=\sqrt{X^2+Y^2},\quad \theta=\operatorname{atan2}(r,Z),\quad \theta_d=\theta\,(1+k_1\theta^2+k_2\theta^4+k_3\theta^6+k_4\theta^8),\qquad u=f_x\,\theta_d\,\tfrac Xr+c_x .$$

It stays finite at 90°, where the pinhole goes to infinity. Going back needs a few Newton steps for $\theta$. A fisheye image *can* be turned into a pinhole image, at the price of the border and of stretched pixels there.

## Two views: the epipolar constraint

Camera 2 sees camera 1's points at $X_2=RX_1+t$. Rays $x_1\sim X_1$, $x_2\sim X_2$. The vectors $x_2$, $Rx_1$ and $t$ lie in one plane, so their triple product vanishes:

$$x_2^\top\,\underbrace{t^\wedge R}_{E}\,x_1=0 .$$

$E$ is the **essential matrix**; with pixels instead of rays, $F=K^{-\top}EK^{-1}$, the fundamental matrix. A pixel in image 1 is thus restricted to a line in image 2.

**Scale is lost:** $E$ and $2E$ say the same, so only the *direction* of $t$ is known. Everything seen by one camera could be twice as big and twice as far.

**Eight-point algorithm.** Each match gives one linear equation in the nine numbers of $E$. Stack eight or more, take the singular vector of the smallest singular value, then force the singular values to $(1,1,0)$. Decompose $E=U\mathrm{diag}(1,1,0)V^\top$: $R=UWV^\top$ or $UW^\top V^\top$, $t=\pm u_3$. Of the four combinations only one puts the points in front of both cameras.

**Planes and pure rotation** break it. Then a homography $x_2\sim Hx_1$ describes the motion. ORB-SLAM computes both and chooses by a score: $R_H=S_H/(S_H+S_F)$, homography if $R_H>0.45$ in the paper; 0.50 in the ORB-SLAM3 code, with a comment that says 0.40.

## Triangulation
Two rays that almost meet: solve $x_i\times(P_iX)=0$ as a linear system (DLT), then refine. The uncertainty in depth is long when the angle between rays (**parallax**) is small. Below about 1° do not trust it. This is why a camera cannot start by rotating on the spot.

## RANSAC

Some matches are wrong. Draw a minimal sample, fit, count who agrees (Sampson distance: first-order pixel error), repeat, keep the best, refit on its inliers. To hit one clean sample with probability $p$ when the inlier share is $w$ and the sample has $s$ points:

$$N=\frac{\log(1-p)}{\log(1-w^s)}.$$

For $w=0.7$, $s=8$, $p=0.99$: 78 draws. **The formula is too optimistic.** It assumes that a clean sample gives a good model. Eight points with half a pixel of noise usually do not: in our demo the typical clean sample explained only 7 of 155 good matches, and 300 draws failed (direction off by 68°). What helps: many more draws (4 000, vectorised), and **local optimisation**: refit the best few on all their inliers. Result: 107 inliers, rotation off by 0.22°, direction by 0.5°. The five-point algorithm (it uses that $E$ has only five degrees of freedom) needs smaller samples and is standard.

## PnP: pose from known points
Known 3-D points and their pixels: minimise the reprojection error over the pose. A linear start (P3P in RANSAC, or the last pose), then Gauss–Newton. With 215 points at 0.5 px noise the demo's camera is 2 mm off. This is how every camera SLAM tracks each frame.

The Jacobian for $T\leftarrow T\,\mathrm{Exp}(\rho,\phi)$, with $X_c=TX$:

$$\frac{\partial(u,v)}{\partial X_c}=\begin{bmatrix}f_x/Z&0&-f_xX/Z^2\\0&f_y/Z&-f_yY/Z^2\end{bmatrix},\qquad \frac{\partial X_c}{\partial(\rho,\phi)}=\big[\,R\ \ -RX^\wedge\,\big].$$

## Depth from stereo
Two parallel cameras a baseline $b$ apart: $Z=f b/d$ with the disparity $d$ in pixels. Error: $\sigma_Z=\frac{Z^2}{fb}\sigma_d$. With $f=500$ px, $b=10$ cm, $\sigma_d=0.5$ px: 1 cm at 1 m, 1 m at 10 m. ORB-SLAM2 calls a point "close" below 40 baselines and uses far ones only for rotation.

**A stereo calibration can be wrong without showing it.** Test it with matches from your own recording: distance from the epipolar line, below 0.3 px. This shows two of the three angles between the cameras. The third (they squint) moves points *along* the line and changes every depth: 0.06° is 12 % at 10 m for an 11 cm pair.
It needs a known depth. Chapter 31 has the formulas, a simulation and a real case: a published file that was 0.30° off.

## Exercises
1. Derive $F$ from $E$.
2. Rotate only: show that $E$ is undefined and the homography is $KRK^{-1}$.
3. In the code, set `iters=300` and remove the refit. Plot the direction error over 50 seeds.

## Mirror
| | |
|---|---|
| project code | none yet. Visual SLAM is the project's next stage; chapter 31 is its first experiment |
| data ready | the Newer College bags hold four synchronised cameras next to the lidar and IMU |
| experiment | `code/ch15_camera.py`; real data: `code/ch31_stereo_vo.py` |
