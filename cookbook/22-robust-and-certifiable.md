# 22. Robust and certifiable estimation

*Level: PhD. Needs: chapters 4, 7, 9. Code: [`code/ch22_robust.py`](code/ch22_robust.py).*

Sources: Yang et al., GNC (1909.08605); Yang et al., TEASER (2001.07715); Rosen et al., SE-Sync (1612.07386).

## The problem
One false loop closure ruined the graph in chapter 9. Robust kernels help only from a good start. Can we have both: strong rejection and no need for a good start?

## Graduated non-convexity
Truncated least squares is what we want: $\min_x\sum\min(r_i^2,\bar c^2)$. An outlier costs a constant and pulls at nothing. It is full of local minima. GNC solves a chain of easier problems, from nearly convex ($\mu$ small) to the true one ($\mu\to\infty$). Each step is weighted least squares with (Eq. 14)

$$w_i=\begin{cases}1&r_i^2\le\frac{\mu}{\mu+1}\bar c^2\\[2pt]\frac{\bar c}{|r_i|}\sqrt{\mu(\mu+1)}-\mu&\text{between}\\[2pt]0&r_i^2\ge\frac{\mu+1}{\mu}\bar c^2\end{cases},\qquad \mu_0=\frac{\bar c^2}{2r_{max}^2-\bar c^2},\quad\mu\leftarrow1.4\,\mu .$$

Demo: register 200 points with wrong correspondences, no initial guess, 50 trials. Median rotation error, and share under 2°:

| wrong | least squares | Huber | GNC |
|---|---|---|---|
| 30 % | 11° | 0.14°, 100 % | **0.08°, 100 %** |
| 50 % | 22° | 0.25°, 100 % | **0.11°, 100 %** |
| 70 % | 41° | 1.95°, 50 % | **0.16°, 100 %** |
| 80 % | 70° | 21°, 12 % | **0.19°, 100 %** |
| 90 % | 103° | 87°, 0 % | 0.32°, 70 % |

Forty lines of code. Its limits: no guarantee, and *random* outliers are the easy kind. Two identical corridors produce outliers that agree with each other.

*A bug worth sharing:* our first version stopped when $\sum w_i<3$. At the start all weights are tiny (about $10^{-4}$), so it stopped at once and returned least squares. The table looked plausible for Huber and wrong for GNC. Always include a case where you know the method must work.

*Paper against code:* GTSAM's GNC computes $\mu_0$ from your *initial guess* and restarts every inner solve there; the paper uses the first solution and warm starts. "No initial guess needed" holds only if the inner solver is global (as in the demo, where Umeyama is).

## Consistency instead of residuals
Distances between points survive any rigid motion. If matches $i$ and $j$ are both right, $\|b_i-b_j\|\approx\|a_i-a_j\|$. Draw an edge between compatible matches: the right ones form a **clique**. TEASER finds the largest one, then solves scale, rotation and translation in turn; up to 99 % outliers. KISS-Matcher replaces the clique by a cheaper k-core. For loop closures the same idea is called **PCM**: loops that agree with each other around a cycle.

## Certifiable estimation
A local solver never says "I am in the wrong valley". For some problems one can *prove* global optimality after the fact.

**SE-Sync.** Pose-graph optimisation with isotropic noise, translations eliminated:

$$p^*=\min_{R\in SO(d)^n}\mathrm{tr}(\tilde Q\,R^\top R).$$

The variable enters only through $Z=R^\top R\succeq0$ with identity diagonal blocks. Drop the rank condition: a semidefinite program, convex, whose optimum bounds $p^*$ from below. For moderate noise the relaxation is **tight**. To certify a candidate $R^*$, compute the multipliers $\Lambda^*$ (block-diagonal part of $\tilde QR^{*\top}R^*$) and test

$$\tilde Q-\Lambda^*\succeq0 .$$

If true, no better map exists. One sparse eigenvalue computation.

Honest reading: on all six of the paper's benchmarks, Gauss–Newton with a good start (**chordal initialisation**: solve for the rotations as free matrices, then project) found the same optimum. The gain is the *proof*. And the certificate concerns the *cost*: with a false loop closure the global optimum is a wrong map, certified. TEASER++'s `solve` never calls its certifier; `valid` only means that the clique had more than one element.

## A recipe that works
1. Detector tuned for recall. 2. Robust registration. 3. Geometric checks: overlap, degeneracy. 4. Consistency between loops and with odometry. 5. GNC in the graph, **odometry declared as inliers**. 6. After the solve, look at the loop with the largest residual.

## Exercises
1. Derive the GNC weight from Black–Rangarajan duality: minimise $wr^2+\Phi(w)$ over $w$.
2. Make the outliers consistent: 40 % of the points moved by one *other* rigid motion. Which method survives, and why should none be blamed?
3. For 2-D rotations, write the relaxation as $\min\mathrm{tr}(QZ)$ with $Z_{ii}=1$ (max-cut!).

## Mirror
| | |
|---|---|
| project code | gates, `chain_ok` and pairwise confirmation in `l3d/backend.hpp`; Cauchy/Huber exist, off by default |
| gap | no GNC, no clique test. On our data no false loop was accepted, so there is no measured need yet |
| experiment to add | inject false loops into `l3d_backend_audit.py` and count survivors |
