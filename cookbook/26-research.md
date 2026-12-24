# 26. Doing research in SLAM

*Level: PhD.*

## The workflow
In full in [`docs/research_workflow.md`](../docs/research_workflow.md):

**frame → audit → observe → attribute → survey → plan → prove → measure → conclude**

Three rules carry most of the weight:
1. **Headroom first.** What would a perfect version gain? (Case 8.)
2. **Criteria before results.** Write down what counts as success, and freeze it.
3. **Prove it small.** A synthetic case with a known answer; then stored data with an injected error; then the shortest real stretch that contains the failure; only then the benchmark.

## Reading a paper
1. The tables, before the text. Which baselines, run by whom, tuned how?
2. What assumption makes it work, and where does it break?
3. The code, against the equations. Nearly every repository read for this book differs from its paper in something that matters:

| system | the paper says | the code does |
|---|---|---|
| LIO-SAM | one tightly coupled graph | two graphs; lidar poses enter the IMU graph as a prior |
| A-LOAM | removes motion distortion | `DISTORTION 0` |
| KISS-ICP | kernel $\sigma/3$ | three times wider |
| VINS-Mono | Huber; checks excitation | Cauchy; the check only prints |
| ORB-SLAM3 | scale refinement until 75 s | the last three windows cannot run |
| DSO | – | marginal information × 0.25 |
| DROID-SLAM | global BA in a second thread | after the last frame, by default |
| NICE-SLAM | tracks with the coarse level | never uses it in tracking |
| SplaTAM | ATE RMSE | a mean, of another quantity |
| GTSAM's GNC | warm start | restarts from the initial guess |

These come from reading; we ran none of them to measure the effect. Differences are often improvements the authors found later. The point: *the code is the method*.

## Why has nobody done it?
Ask it about every idea you like. Usual answers: tried and failed (search theses and issue trackers); too slow then, fine now; a hidden assumption; nobody had the problem; you used the wrong words. "I found nothing" is the weakest.

## Open problems, as named by the authors

| problem | who says so | how to start |
|---|---|---|
| degeneracy longer than the smoother's window | GLIM | learned motion priors, other sensors; simulate a corridor first |
| honest covariance of a scan match, in real time | GLIM, Gupta et al. 2026 | sample the cost; compare with NEES |
| guarantees *with* outliers | SE-Sync, GNC | small graphs, certified |
| loop closure in Gaussian and neural maps | NICE-SLAM, MonoGS | submaps, or points tied to frames |
| refining geometry, not only poses, in learned SLAM | MASt3R-SLAM | |
| long-term maps: what to keep, what to forget | Cadena et al. 2016 | repeat visits over months |
| knowing that you fail | Cadena et al. 2016 | chapter 23's measures as a trained or tested alarm |
| evaluation with causal poses | this book's reading of the learned systems | log the pose *at the time*; easy, useful, rarely done |

## This project's own questions
1. Answered in part (chapter 27): our vertical drift at 138–212 s of math-hard is a tilt error of 0.2–0.3°. Still open: why GLIM holds its tilt. Matching against many keyframes, delayed fixing, or the accelerometer?
2. Would an iterated filter (chapter 13) help, and is it consistent (chapter 6)?
3. Visual SLAM on the same recordings, with lidar as reference.

## Writing
State the failure your method fixes, show it, show the ablation that proves which part fixes it, show where it does not help. Publish the configuration you ran.

## Mirror
| | |
|---|---|
| project | `docs/research_workflow.md`, `docs/cases/` |
| feedback | each closed case updates chapter 25 and the table of questions above |
