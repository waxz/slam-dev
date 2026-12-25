# 21. Maps you can render: NeRF and Gaussian splatting

*Level: PhD. Needs: chapters 4, 17. Code: [`code/ch21_splat.py`](code/ch21_splat.py).*

Sources: NeRF 2003.08934, iMAP 2103.12352, NICE-SLAM 2112.12130, 3DGS 2308.04079, SplaTAM 2312.02126, MonoGS 2312.06741, PIN-SLAM 2401.09101, InstantGS 2612.29510 (its abstract, tables and code). Measured by us: section "Under a second".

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

A good design today: estimate poses with a classical lidar or visual-inertial system, and fit Gaussians *behind* it. Until 2025 that meant offline. It no longer has to.

## Under a second: splats as a map that is refreshed

The first splatting trainers took tens of minutes. Three programs, tried or read on 25 December 2026 for one question: *what fits a small GPU?* Ours is an RTX 3070 with 8 GB.

| | what it is | time | GPU memory | source |
|---|---|---|---|---|
| **InstantGS** | poses known → splats; CUDA; Apache-2.0 | **0.24–2.8 s** | 1.2–3.5 GB | measured |
| PERF-GS | the same; Vulkan, so AMD and Apple too | 41 and 79 s (truck, two presets) | 7.4 and 3.2 GB | measured |
| VIGS-SLAM | camera + IMU + splats in one SLAM | 12 images/s on an RTX 5090 | 7.6–9.9 GB | its paper |

InstantGS on the 3070. PSNR on images kept out of the training; *fast*: our settings, below.

| scene | authors' settings | fast |
|---|---|---|
| truck | 2.76 s, 25.4 dB, 3.0 GB | 0.80 s, 24.2 dB, 1.9 GB |
| train | 2.50 s, 21.8 dB, 3.0 GB | 0.74 s, 20.4 dB, 1.9 GB |
| drjohnson | 1.90 s, 29.6 dB, 3.5 GB | 0.51 s, 28.0 dB, 2.8 GB |
| playroom | 1.30 s, 30.9 dB, 3.0 GB | 0.39 s, 29.5 dB, 2.2 GB |
| **cloister, poses and points from our SLAM** (200 images, 40 s of walking) | **0.83 s, 25.8 dB, 2.1 GB** | 0.24 s, 23.5 dB, 1.2 GB |

(Fast: three runs each on the four public scenes, equal within 0.15 dB.)

**Which knob does what** (truck):

| change | time | PSNR | memory |
|---|---|---|---|
| authors' settings, 1000 steps | 2.76 s | 25.4 | 3.0 GB |
| never train at full size, only quarter, then half | 1.93 s | 24.8 | 2.5 GB |
| … and room for 0.8 instead of 2 million Gaussians | 1.92 s | 24.8 | **1.9 GB** |
| … and 400 steps, learning rates × 1.5 | 0.77 s | 24.0 | 1.9 GB |
| … and the last 10 % of the steps at full size | 0.81 s | **24.2** | 1.9 GB |

- **Fewer steps only work if the whole schedule shrinks with them:** when Gaussians split, when they are pruned, when the resolution rises. Cutting the end off instead leaves a half-built scene.
- **Small images first.** Coarse structure needs few pixels, and time goes with pixels. A few full-size steps at the end bring back the sharpness.
- **Memory is reserved, not used.** The largest saving was a smaller table for Gaussians. Print the count: a scene that reaches the limit has probably lost detail (ours stayed below it).
- **"Under a second" is the training loop.** With program start, images and scoring it was 3 s. A server that stays alive saves most of that (not measured).

## Splats beside a SLAM

```
 SLAM (CPU)  ──►  images + poses + points  ──►  splats, every few seconds (GPU)  ──►  viewer
```

- **No COLMAP.** The SLAM has what COLMAP would compute: poses, and points to start from. Remove the fisheye distortion first, or model it; pick images by *motion*, not by time, or a stop fills the training set with one view.
- **The SLAM does not depend on it.** Splats are level C of [chapter 33](33-slam-in-real-time.md): late, optional, on a processor that the poses do not need. If training fails, the robot does not notice.
- **After a loop closure** train again. At a second per piece, bending old Gaussians is no longer worth its complexity. (An argument from the times above; not tried.)
- **It judges the poses.** Wrong poses blur the picture. But so do moving people, changing exposure and rolling shutters: a sharp image speaks for the trajectory, a blurred one is not yet proof against it.

Limits of our test: one section of 40 s, grey images, one GPU. Floor and plain walls stay soft: the images show nothing there to hold on to.

## Exercises
0. (GPU) Train on your SLAM's poses, then with 2 cm of noise on each. How many dB is that? Which noise can you *see*?
1. Derive $\partial C/\partial\alpha_i$ and compare with `backward`.
2. Start the shift 15 px off. Where does tracking fail, and which cure from chapter 17 applies?
3. Two Gaussians change places in depth order. What happens to the gradient?

## Mirror
| | |
|---|---|
| project code | none: the trials are outside the repository (InstantGS, PERF-GS, a converter from `vslam` to COLMAP's format) |
| experiment | InstantGS on cloister with the poses and points of `vslam/cpp`: 0.83 s, 25.8 dB on unseen views |
| next | a splat map in the web UI that refreshes every few seconds; image sharpness as an independent check of the trajectory (chapter 24) |
