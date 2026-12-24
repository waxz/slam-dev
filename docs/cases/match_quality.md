# Case: a match that is none

Follows [research_workflow.md](../research_workflow.md). 24 December 2026. **State: in use, `fit_ratio=3` in `lidar3d_slam/config/lidar_imu.conf`.** Continues [lost_sweeps.md](lost_sweeps.md). Theory: [chapter 30](../../cookbook/30-troubleshooting.md), section 3.

## Problem
ICP converges on nonsense. Of 90 sweeps of pure noise, `slam3d` called 70 a match, half of them over 1.8 m off. They entered the map and the velocity.

## Survey
Overlap, residual, information (LOAM, X-ICP, SuperLoc), entropy (CorAl), plausibility, a learned classifier. CorAl's lesson: compare with what the scene itself gives, since absolute thresholds do not travel. The information matrix says whether a scene *could* fix the pose, not whether it did.

## Audit
9 406 healthy sweeps of five recordings; 990 damaged ones (eleven kinds, nine start times), 811 of them matched. Bad: pose over 10 cm from the healthy run.

| measure, threshold 15 % above the worst healthy sweep | bad caught | good poses of damaged sweeps refused |
|---|---|---|
| RMS residual | 15 % | 13 % |
| share of matched points | 57 % | 25 % |
| median residual (0.044 m) | 70 % | 12 % |
| median residual / running level (2.4) | **78 %** | 16 % |

## Method
A match is refused when its median residual exceeds `fit_ratio` times the running level (mean of the first 20 accepted matches, then a slow average; off for the first 10; started anew after a re-seed). The sweep is then treated as lost. It costs one comparison.

## Result
Harm: distance from the undamaged run about 22 s after the fault. Math-hard (5 starts) and stairs (4).

| fault | within 20 cm, before | after | worst before → after |
|---|---|---|---|
| noise 1 s (40, 70, 100 % of the points) | 13 of 27 | **27 of 27** | 26.3 → 0.11 m |
| noise 3 s (20, 100 %) | 6 of 18 | **16 of 18** | 23.4 → 2.1 m |
| sensor covered 1 s (70, 100 %) | 15 of 18 | **18 of 18** | 2.9 → 0.11 m |
| sensor covered 3 s | 4 of 9 | **7 of 9** | 4.0 → 2.1 m |
| empty 1 s | 9 of 9 | 9 of 9 | 0.11 → 0.11 m |

- 2.2, 2.5 and 3 give the same table. The largest is used: the most room above the healthy maximum of 2.09.
- **Healthy recordings are byte-identical**, no false alarm in 9 411 sweeps.
- After the change every fault ends like an *empty* sweep of the same length. The check can give no more; what remains is the blind time itself.

## What it does not do
- **Blind for 3 s or more:** 4 of 27 runs still end about 2 m off. Needs relocalisation.
- **A wrong pose that fits:** sweeps turned by 40° or 90° are mostly not noticed (about 1 in 5), repeated structures neither.
- **Slow damage:** if the residual rises gently, the level follows.
- **Synthetic faults, one lidar type.** Rain, dust and glass are not tested. The healthy limit of 2.1 comes from the same five recordings.
- Set in `lidar_imu.conf` only; the code's default is off, other configurations are untested.
