# 14. Loop closure and global mapping

*Level: advanced. Needs: chapters 7, 9, 11. Code: the loop part of `ch10_slam2d.py`.*

A loop closure is four questions. Keep them apart: **where** might I have been? **which pose** relates the two visits? **is it true?** **how sure** am I?

## 1. Where: candidates

**By position.** Old poses within a radius. Trivial and good, while the drift is smaller than the radius.

**By appearance.** When drift is large, recognise the place itself.

| | idea | gives | watch out |
|---|---|---|---|
| Scan Context | polar image of maximum heights, 20 rings × 60 sectors; a turn is a shift of columns | pair, yaw | sideways offset; needs 360° view; licence CC BY-NC-SA |
| STD | triangles of key points: side lengths do not change under motion; hash and vote | full pose | few planes; similar floors |
| OverlapNet | a network predicts the overlap of two range images | overlap, yaw | trained per sensor |
| MapClosures | 100 m local maps as bird's-eye density images, ORB features | full pose | needs ground plane, outdoor scale |
| bags of words (camera) | chapter 18 | pair | light, view direction |

Scan Context's distance compares columns $c_j$ after the best shift $n$:

$$D=\min_n\Big(1-\frac1{N}\sum_j\frac{c^q_j\cdot c^c_{j+n}}{\|c^q_j\|\|c^c_{j+n}\|}\Big).$$

*Paper against code:* the authors' C++ first guesses the shift from sector means and then tries only 7 of 60 shifts.

Scores from different papers cannot be compared: a "true loop" is 20 m distance in one, 30 % overlap in another.

## 2. Which pose: registration

Detection is not registration. On KITTI pairs 10 m apart, the pose given by MapClosures succeeds in 69–87 %, STD's in 20–33 %, a dedicated robust method in 99.6–100 % (KISS-Matcher, Table I). Build a submap around each side (single sweeps are sparse), start from the detector's guess, use wide gates, then narrow ones. Without a guess: features plus outlier-robust registration (chapter 22).

## 3. Is it true? Verification

False loops are worse than none: in MapClosures' Table 6 a bridge sequence has 178.8 m of error without loops, **331 m** with unfiltered loops, 23.9 m with good ones. Use several weak tests, not one strong one:

- overlap and residual after registration;
- degeneracy: refuse a match that can slide;
- plausibility: could the odometry have drifted that far since? (chain test);
- agreement: two independent loops nearby must tell the same story;
- in the graph: robust kernel or GNC, with odometry declared trustworthy.

## 4. How sure? Weights
Chapter 9. At least: loosen the degenerate direction.

## Is a loop worth adding?

A loop helps only if the odometry's drift between the two visits is **larger than the registration's own error**. Obvious, and widely ignored. On our 200–320 m walks both are a few centimetres: adding 48 to 250 correct loops changed the result by less than 2 mm, sometimes for the worse. (To measure a loop's error you need a reference with good *orientation*; see chapter 25 for how we fooled ourselves.)

## Beyond pose graphs: optimise the map's consistency

A pose graph freezes each registration into one relative pose. Three ways to keep the raw geometry:

**Matching-cost factors (GLIM).** The factor between two submaps *is* the registration cost,

$$e(T_i,T_j)=\sum_k d_k^\top(\tilde C_k+T_{ij}C_kT_{ij}^\top)^{-1}d_k,$$

with pairs looked up again at every linearisation. Every pair of submaps with enough overlap (20 % in the shipped settings, "e.g. 5 %" in the paper) gets one: loops close implicitly, there is no moment of "detection". IMU factors at the submaps' ends hold gravity. Cost: a GPU and tens of thousands of factors. It has no protection against wrong pairs except the overlap test.

**Bundle adjustment on planes (BALM, BALM2, HBA).** Points of one plane seen from many scans should be flat together. For fixed poses the best plane has a closed form, and the remaining cost is the smallest eigenvalue of the joint covariance:

$$\min_{n,q}\frac1N\sum_i\big(n^\top(p_i-q)\big)^2=\lambda_{min}(A),\qquad A=\frac1N\sum_i(p_i-\bar p)(p_i-\bar p)^\top,\qquad \frac{\partial\lambda_k}{\partial p_i}=\frac2N(p_i-\bar p)^\top u_ku_k^\top .$$

So the planes vanish from the problem and only poses remain. BALM2 collects the points of one scan on one plane into a $4\times4$ matrix $\sum\binom p1\binom p1^\top$; cost and derivatives no longer depend on the number of points. HBA solves windows in a pyramid.

**Maps that bend (PIN-SLAM, surfels).** Attach map elements to poses; after optimisation move them along.

## Case: should we build a better back end?
Full GLIM beats our system on Newer College's *math-hard* (0.048 against 0.056 m). The obvious plan: copy its global mapping. Before writing it, we ran two cheap tests:

1. **Swap one part.** Feed *our* odometry to *GLIM's* global mapping: 0.056–0.058 m. No gain.
2. **Perfect part.** Give our own graph error-free loops: 0.055 m. No gain.

The advantage lies in GLIM's odometry, in one stretch of 100 s. One day of tests saved weeks of work on the wrong part. Chapter 26 makes this a rule.

## Case: a hundred loops, none used
Voxel-SLAM accepted 23 to 116 loops per run on five of our recordings (BTC, then ICP; none on the stairs) and moved its map for none of them: it corrects only when the drift exceeds 10 cm, and it never did. Its final adjustment does not use those edges either; it is lidar bundle adjustment (HBA) alone. That one gained up to 0.6 cm outdoors, and lost 0.8 cm on the stairs with one of the two settings. The threshold is this chapter's rule "is a loop worth adding?", built in. *Before praising a system's loops, count how often they changed something.*

## Exercises
1. Show that $\lambda_{min}(A)$ is unchanged when all points move rigidly. What does it mean for the gauge?
2. Odometry drifts 0.5 % of distance; registration is good to 4 cm. After how many metres is a loop worth it?
3. In `ch10_slam2d.py`, remove the degeneracy test and look for a loop that slides along a corridor.

## Mirror
| | |
|---|---|
| project code | camera: `vslam/cpp/include/vs/place.hpp`, `graph.hpp` (chapter 31, step 7). Lidar: `CombinedDetector`, `ICPVerifier`, `chain_ok`, `consistent` in `l3d/backend.hpp` |
| experiments | `docs/cases/backend3d.md`; `lio/tools/l3d_backend_audit.py`; `lio/tools/l3d_backend_eval.py` |
| compared with | Voxel-SLAM (`waxz/voxelslam-dev`), numbers in `docs/cases/gap_math_hard.md` |
| state | case closed for Newer College; reopen it for longer runs, where drift exceeds registration error |
