# 10. A complete 2-D SLAM on a real robot

*Level: intermediate. Needs: chapters 2, 4, 7, 9. Code: [`code/ch10_slam2d.py`](code/ch10_slam2d.py), about 200 lines.*

```bash
python code/ch10_slam2d.py /mnt/disk-1/datasets/freiburg/intel --fig figures/ch10_intel.png
```

The data: the Intel Research Lab in Seattle, a robot with wheels and a 180-beam laser, 13 631 scans in 45 minutes.

| | position | heading |
|---|---|---|
| wheel odometry | 737 cm | 39.2° |
| scan matching | 19.7 cm | 1.04° |
| with loop closure | **1.8 cm** | 0.61° |

(Mean error over 2 984 verified relative poses, Kümmerle et al. 2009.) It takes 27 s, 100 times faster than real time, in Python. For comparison on the same relations: slam-dev's C++ system 1.5 cm, Cartographer 2.3 cm in its paper.

## Walk through the program

**1. From ranges to points and normals** (`scan_points`). End points $r(\cos\alpha,\sin\alpha)$. A normal from the two neighbours, only if both are near: a gap means two different objects. Normals point *towards the sensor*. This small thing matters: a thin wall seen from both rooms has two sides, 10 cm apart, and a match that confuses them shifts the map by the wall's thickness.

**2. Keyframes.** Work only every 0.3 m or 0.2 rad: 2 460 of 13 631 scans. Consecutive scans are redundant.

**3. Match against a local map** (`match`). The last 30 keyframes make the map, not just the previous scan: errors would otherwise add at every step. Gauss–Newton on point-to-line distances with
- the wheels as the first guess *and* as a weak prior (0.3 m, 0.2 rad), which holds the direction a corridor leaves open;
- shrinking gates 0.5, 0.3, 0.15 m;
- a Cauchy weight for people and moved chairs;
- normals that must agree within about 45°.

If fewer than 40 % of the points fit, use the wheels and make the edge weak. *Never pretend a failed match succeeded.*

**4. Loop closure.** Every third keyframe, look for an old keyframe within 4 m and at least 15 m of travel ago. Build a local map around it and match with wide gates. Accept only if
- 60 % of the points fit, and
- the match is **not degenerate**: the smaller eigenvalue of the translation information is at least 5 % of the larger one. In a corridor two scans fit equally well anywhere along it.

**5. Pose graph** (`pose_graph`). Chain edges with $\sigma$ = 2 cm, 0.3°; loops with 5 cm, 0.6° and a Cauchy kernel. 343 loops. Optimise when a loop arrives and 20 keyframes have passed.

**6. The map** (`grid`). Each cell holds the **log-odds** of being occupied, $l=\log\frac p{1-p}$. A beam lowers $l$ in the cells it passes (−0.4) and raises it where it ends (+0.85): Bayes' rule becomes addition. Clamp $l$ so that the map can change its mind.

## What the big systems add

| | this program | GMapping | Cartographer |
|---|---|---|---|
| estimator | pose graph | particle filter over paths, one grid map each | submaps + sparse pose adjustment |
| matching | point to line on points | score on grid | Ceres on a smoothed probability grid; optional correlative search |
| loop search | nearest old keyframe | implicit: particles that fit the old map survive | branch and bound over ±7 m, ±30° in every submap within 15 m |
| loop filter | fit and degeneracy | – | score ≥ 0.55 and Huber |
| real time | yes | yes | yes, optimisation in a second thread |

**Cartographer in three formulas.** Local matching: $\min_\xi\sum_k(1-M_{smooth}(T_\xi h_k))^2$. Loop search: $\max_\xi\sum_kM_{nearest}(T_\xi h_k)$ by branch and bound (chapter 7). Global: a pose graph of scans *and* submaps. Eq. 5 of the paper is printed with reversed signs; the code uses "end minus start".

**A tuning story.** Its scan matcher also has prior terms that pull towards the prediction, and the occupied-space term is divided by $\sqrt K$, so *more points do not outvote the prior*. With wheels as the prediction, the default weights applied about 1 % of the needed heading correction on these logs. Raising one weight from 1 to 20 fixed it. If a well-known system fails, look for a prior that is too strong before you look for a bug.

## When it fails: a checklist by symptom

| you see | likely cause | look at |
|---|---|---|
| double walls, slightly turned | heading drift between two visits, loop missing | loop candidates near the place, the reason they were rejected |
| double walls, 10–20 cm apart, parallel | both sides of a wall matched | normals' orientation |
| map shorter than the building | corridor: the matcher slides back to "no motion" | degeneracy ratio, prior weight |
| map folds suddenly | one false loop | the loop with the largest residual |
| blur everywhere | wrong time stamps or extrinsics | chapter 8's audit |

## Exercises
1. Turn off loop closure (`loops=False`), then only the degeneracy test. Which one hurts more on this log?
2. Replace the local map by the previous keyframe only (`window=1`). Predict the error first.
3. Run the other logs (aces, fr079, mit-killian). Which parameter breaks first, and why?

## Mirror
| | |
|---|---|
| project code | `cpp_frontend/` (the same steps in C++, with submaps and a GPU loop search) |
| experiments | `docs/benchmark.md`: 1.5–4.3 cm on five logs; Cartographer runs in `waxz/cartographer-dev` |
| feedback into this chapter | the two-sided wall, the degeneracy test and the prior-weight story all come from failures of ours |
