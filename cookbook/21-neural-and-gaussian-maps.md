# 21. Maps you can render: NeRF and Gaussian splatting

*Level: PhD. Needs: chapters 4, 17. Code: [`code/ch21_splat.py`](code/ch21_splat.py).*

Sources: NeRF 2003.08934, iMAP 2103.12352, NICE-SLAM 2112.12130, 3DGS 2308.04079, SplaTAM 2312.02126, MonoGS 2312.06741, PIN-SLAM 2401.09101.

## One formula

Along a pixel's ray lie semi-transparent things with colour $c_i$ and opacity $\alpha_i$, sorted front to back. What reaches the eye:

$$C=\sum_i c_i\,\alpha_i\prod_{j<i}(1-\alpha_j).$$

The product is the light not yet blocked. **NeRF:** a network gives density $\sigma$ and colour at any point; sample the ray, $\alpha_i=1-e^{-\sigma_i\delta_i}$. **Gaussian splatting:** the things are 3-D Gaussians, projected and sorted. Same sum; one marches rays, the other draws blobs, hundreds of times faster.

Rendering is differentiable, so everything can be learned from photographs by gradient descent: the map (with known poses) *and* the pose (with a known map). SLAM alternates the two.

## Gaussians
Centre $\mu$, covariance $\Sigma=RSS^\top R^\top$ (always valid), opacity, colour. On the image: $\mu'=\pi(T\mu)$ and

$$\Sigma'=J\,W\,\Sigma\,W^\top J^\top\quad\text{(3DGS Eq. 5)},$$

with $W$ the camera's rotation and $J$ the Jacobian of the projection. It is the covariance rule of chapter 3.

**The demo** does it in 2-D with gradients by hand. The derivative with respect to one opacity shows the idea: $\partial C/\partial\alpha_i=T_i c_i-\frac{1}{1-\alpha_i}\sum_{k>i}w_kc_k$: it adds its own colour and hides what is behind. 120 blobs fit a 64×64 image from 8.8 to **29.5 dB**. Then the map is frozen and the camera shifted by (2.5, −1.5) px; descending on the image difference finds (2.50, −1.50). That is Gaussian-splatting tracking in 20 lines.

## The systems

| | map | track by | needs | speed (as published) |
|---|---|---|---|---|
| iMAP | one small network | rendering loss | depth | 10 Hz tracking, room scale |
| NICE-SLAM | grids of features + small decoders | same | depth, known bounds | 1.2 s + 2.0 s per frame (measured by SplaTAM) |
| SplaTAM | round Gaussians | loss only where the map is known | depth | 0.4 frames/s |
| MonoGS | full Gaussians | analytic pose Jacobian | depth optional | 2.5–3 frames/s |
| PIN-SLAM | neural points with a distance field | point-to-surface, second order | lidar | 7–11 Hz, **closes loops** |

Lessons in them:
- **iMAP forgets** old rooms while learning new ones. Local parameters (grids, Gaussians) solve it.
- **SplaTAM's silhouette:** render how opaque each pixel is. Track only where it exceeds 0.99; add Gaussians where it is under 0.5. Without the mask its error rises from 0.27 to 116 cm. *Knowing where the map is unknown is the key idea of every map in this book*, from log-odds on.
- **MonoGS** punishes needle-shaped Gaussians: directions never seen are free, and grow.
- **Bending the map after a loop closure** is easy for points tied to frames (PIN-SLAM), hard for a network. Most of these systems have no loop closure.

## Sober numbers
On real RGB-D data (TUM) SplaTAM reports 5.5 cm where ORB-SLAM2 has 2.0. MonoGS, best with depth: 1.5 cm on three sequences. On Replica, a synthetic set with perfect depth, millimetres. On EuRoC's harder flights MonoGS is off by metres. Their strength is the *map*: photorealistic, dense, usable for simulation, inspection and planning.

*Read the code:* SplaTAM's function printed as "ATE RMSE" returns a **mean**, computed on the translation column of world-to-camera matrices, which is not the camera's position (`eval_helpers.py:60–77`, `:432`). MonoGS scores keyframes only, and its final image quality comes after 26 000 extra offline iterations. Compare with care.

Licences: the original splatting code is non-commercial, and most systems inherit it.

## When to use what

| the map is for | use |
|---|---|
| localisation | points, planes, features: small, fast, updatable |
| collision, planning | occupancy, distance fields |
| people, simulation, appearance | Gaussians |

A good design today: estimate poses with a classical lidar or visual-inertial system, then fit Gaussians offline.

## Exercises
1. Derive $\partial C/\partial\alpha_i$ and compare with `backward`.
2. Start the shift 15 px off. Where does tracking fail, and which cure from chapter 17 applies?
3. Two Gaussians change places in depth order. What happens to the gradient?

## Mirror
| | |
|---|---|
| project code | none |
| candidate experiment | Gaussians on the Newer College images with slam3d's poses: image sharpness is an independent check of our trajectory |
