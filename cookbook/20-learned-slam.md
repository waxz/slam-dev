# 20. Learned visual SLAM

*Level: PhD. Needs: chapters 16 to 18, and basic knowledge of neural networks.*

Sources: SuperPoint 1712.07629, SuperGlue 1911.11763, LightGlue 2306.13643, SfMLearner 1704.07813, RAFT 2003.12039, DROID-SLAM 2108.10869, DPVO 2208.04726, DUSt3R 2312.14132, MASt3R-SLAM 2412.12392, VGGT 2503.11651, NetVLAD 1511.07247, AnyLoc 2308.00688, and the code of the five systems we could read.

## What "learned" can mean
1. **Trained before, frozen now:** features, flow, depth. Has a prior; can fail on data unlike its training.
2. **Fitted live to this scene:** neural maps (chapter 21). No prior, no training set.
3. **Only a part:** a learned descriptor in a classical system.

## Step 1: better matches
- **SuperPoint:** one network finds and describes points. Trained on drawn shapes, then on its own detections averaged over random homographies.
- **SuperGlue:** matching with context. Points of both images exchange messages (attention within and across images); a differentiable assignment (Sinkhorn) with a "dustbin" for points without a partner gives matches.
- **LightGlue:** the same quality, faster: stops early on easy pairs. Apache-2.0; SuperPoint's weights are *not* open for commercial use.

These are drop-in replacements for ORB in chapter 18, and the most practical way to use learning today.

**Finding places:** NetVLAD learns to pool features for street scenes; AnyLoc shows that features of a general model (DINOv2), pooled without training, work in caves, air and water too: average recall@1 of 65 % on unstructured scenes against 33 % for the best trained competitor.

## Step 2: learn the front end, keep the estimator

**RAFT** estimates optical flow by looking up, again and again, a table of all similarities between two images, and correcting its guess with a small recurrent network: a learned optimiser.

**DROID-SLAM** applies that to every pair in a graph of frames. For pair $(i,j)$ the network returns a correction to where each pixel should land, $p^*_{ij}$, and a confidence $w_{ij}$. Then a **dense bundle adjustment** layer updates all poses $G$ and all inverse depths $d$ (Eq. 4):

$$\min_{G,d}\sum_{(i,j)}\big\|p^*_{ij}-\Pi(G_{ij}\circ\Pi^{-1}(p_i,d_i))\big\|^2_{\mathrm{diag}\,w_{ij}}$$

It is chapter 16: each residual has one depth, so the depth block is diagonal, and the Schur complement leaves a small system for the poses (Eq. 5). Gauss–Newton is differentiable, so the network is trained *through* the solver. It learns when to distrust itself: low $w$ on people, sky and reflections.

EuRoC, one camera: 0.022 m, ORB-SLAM3 0.041. TUM: no failure where ORB-SLAM3 fails on 5 of 9.

*Read the code:* in its default mode **no global optimisation runs while the camera moves**; two passes run in `terminate()`, after the last frame (`droid.py:71–85`). Online it is 0.186 m. There is no place recognition: a loop is found only if the current geometry already predicts small flow. Needs up to 24 GB of GPU memory.

**DPVO** tracks 96 random 3×3 patches per frame instead of all pixels: 60 frames/s, 4.9 GB, MIT licence. Random patches beat chosen corners in its test.

## Step 3: learn geometry itself

**DUSt3R** takes two images, no calibration, and returns for each pixel a 3-D point, all in the frame of camera 1. Matches, focal length, pose: read off afterwards. **MASt3R** adds matching features. **VGGT** takes hundreds of images at once.

**MASt3R-SLAM** builds a real-time system on that: match by projecting onto the other pointmap's rays; estimate a Sim(3) pose from the **angle between rays**, not the distance of points, since predicted depth is unreliable and rays bound the error; fuse; retrieve loops; optimise the graph. 15 frames/s on an RTX 4090; TUM 0.030 m with calibration, 0.060 without any. Licence: non-commercial.

Regression is not yet triangulation: DUSt3R's own paper reports 1.7 mm on a benchmark where methods with known cameras reach 0.3 mm. Adding classical bundle adjustment to VGGT lifts its strictest score from 39 to 66 %.

## What survived of classical SLAM

| | DROID | DPV-SLAM | MASt3R-SLAM | NICE-SLAM | MonoGS |
|---|---|---|---|---|---|
| keyframes | ✓ | ✓ | ✓ | ✓ | ✓ |
| second-order solver on poses | ✓ | ✓ | ✓ | – | – |
| Schur complement | ✓ | ✓ | – | – | – |
| global optimisation | ✓ | ✓ | ✓ | – | – |
| place recognition | – | bags of words! | ✓ | – | – |
| gauge fixing | ✓ | ✓ | ✓ | ✓ | ✓ |

Networks replaced **data association and outlier rejection** first, the parts where hand-written rules were weakest. Estimation on a manifold with keyframes stayed in every accurate system. Learn chapters 4 to 9 anyway.

## Self-supervision
**SfMLearner:** a depth network and a pose network, trained only by warping one video frame into the next with their outputs and comparing colours: chapter 17's residual, with network weights as unknowns. Its odometry scores are per 5-frame snippet, each with its own scale: a local motion score, not a trajectory.

## How to choose today
| you need | take |
|---|---|
| a product, metric scale, small computer | classical visual-inertial (19), maybe with learned features |
| robustness on ugly video, offline | DROID-SLAM |
| unknown cameras, quick reconstruction | MASt3R-SLAM, VGGT (check the licence) |
| guarantees, explanations | classical |

## Exercises
1. In DROID's Eq. 4, $w$ is written as a covariance but multiplies the residual. Which is right? (It acts as information; the code multiplies.)
2. Why does a ray error stay useful when depth is wrong by a factor of two?
3. Design a test that shows whether a learned system knows when it fails.

## Mirror
| | |
|---|---|
| project code | none |
| hardware | w1 has 8 GB of GPU memory: DPVO and LightGlue fit; DROID-SLAM's full mode (up to 24 GB) does not |
| candidate experiment | LightGlue matches in a classical back end on the Newer College cameras, scored against our lidar trajectory |
