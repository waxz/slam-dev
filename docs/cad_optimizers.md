# Optimizers for the CAD map's parameters: least squares, evolution, GPU populations (evaluation, December 2026)

Two questions:

1. Can an evolutionary algorithm (EA) find each segment's parameters (lines, arcs) in the CAD map?
2. Is it feasible to run thousands of parallel "worlds" (candidate CAD maps) on the GPU and optimize them, by gradients
   or by evolution?

Benchmarks: `scripts/bench/cad_fit_ea_vs_ls.py` (CPU, scipy) and `scripts/bench/gpu_raycast.py` (PyTorch, RTX 3070).

## 1. Evolution against least squares, per segment and per chain

Synthetic data with 1 cm noise and 2.5 cm point spacing, like the ridge points `walls.py` produces. The EA is
differential evolution (scipy).

| problem | least squares / dynamic programming | evolution (differential evolution) |
|---|---|---|
| line, 300 points over 4 m | total least squares: 0.45 mm offset, 0.018°, **0.9 ms** | the same answer, **89 ms** (1,440 evaluations) |
| arc, 120° span | algebraic start + Levenberg–Marquardt: centre 3.5 mm (p95 7 mm), **0.6 ms** | median 4.9 mm, but **p95 33 m** (stuck in the "huge circle ≈ line" valley), 223 ms |
| arc, 45° | centre 22 mm (p95 54 mm) | median 38 mm, p95 34 m |
| arc, 20° | centre 111 mm: the data barely fix a short arc's radius | fails (25 m radius error) |
| split a chain of 3–6 walls into lines (number unknown) | **dynamic programming (exact optimum)**: right count 100 %, 172 ms (pure Python) | right count 100 %, the same optimum, **27 s** |
| the same, greedy split-and-merge (as `walls.py` splits) | right count **47 %**, 0 ms | |

Conclusions:

- **Continuous parameters of one primitive, points assigned: no EA.** The cost is smooth and has few dimensions. Least
  squares is closed form (lines) or converges in a few iterations (arcs); the EA gives the same answer or a worse one,
  100–300 times slower, and no covariance. A short arc is a lack of information, not a hard optimisation: no optimizer
  fixes it; report it as uncertain (or complete the circle from other evidence, as `complete_circles` does).
- **The discrete part is where the error is**: how many primitives, where the breakpoints are, which model each piece
  is. Greedy splitting got the number of walls right only 47 % of the time on clean chains. An EA solves this, but on
  an *ordered* chain the exact optimum is a dynamic programme (optimal partitioning; PELT makes it near linear) and
  is 160 times faster than the EA here, even in pure Python.
- **Action:** replace the greedy recursive split in `walls.py` (`fit_primitives`) by dynamic-programming segmentation
  over line and arc pieces (per-piece cost: residual / σ² plus a penalty for the number of parameters, i.e. BIC/MDL).
  That is model selection plus breakpoints, exact, in milliseconds in numpy or C++.

## 2. Thousands of parallel worlds on the GPU

The idea: each "world" is one candidate CAD map (or one candidate set of parameters). The recorded scans are
ray-cast against it at the SLAM poses, the cost compares the predicted and measured ranges, and a population (EA) or a
batch of gradient descents updates all worlds at once. Unlike the point-to-primitive fit of section 1, a ray-cast cost
also sees **negative evidence**: a wall where the laser saw through, a missing wall where the laser hit something.

**Measured throughput** (RTX 3070, 8 GB; plain PyTorch, chunked, nothing fused; one submap's worth of rays: 50
keyframes × 541 beams = 27,000 rays):

| worlds × primitives | evaluation of all worlds | with gradients (soft ray-cast, autograd) | GPU memory |
|---|---|---|---|
| 1,000 × 50 | **0.6 s** (2.2 G ray–segment tests/s) | 3.2 s | 1.1 / 2.1 GB |
| 4,000 × 50 | 2.3 s | 12.4 s | 1.4 / 2.5 GB |
| 1,000 × 200 | 2.2 s | 12.3 s | 1.4 / 2.7 GB |

What that means:

- **Feasible**: thousands of worlds fit in memory, and the GPU runs about 2 G ray–segment tests per second even
  unoptimized. A fused kernel (NVIDIA Warp, Triton, or JAX) avoids the large intermediate tensors and should be
  roughly 10–50 times faster (an estimate: the arithmetic is about 30 floating-point operations a test).
- **Cost per submap**: an EA with 1,000 worlds and 200 generations is about 2 minutes as written and seconds with a
  fused kernel. Gradient descent on 1,000 starting points for 200 steps is about 10 minutes as written. For one
  submap that is acceptable offline; for the whole map (thousands of keyframes, hundreds of primitives) it needs
  culling (only rays near each primitive) and stays offline.
- **Compared with what we have**: least squares per primitive is about 1 ms on a CPU, and the whole map's extraction is
  seconds. A GPU population is only worth it for what least squares cannot express.

**Gradients or evolution?**

- Ray casting is piecewise smooth: the range moves smoothly with a wall's parameters while the same wall is hit, and
  jumps where the hit wall changes (end points, occlusion). Gradients need a soft ray cast: a soft minimum over
  primitives and soft end points, annealed from soft to sharp (as differentiable rendering does). It works locally but
  does not change the structure: a gradient cannot add, remove or retype a wall.
- Evolution handles the discrete structure (add / delete / split / merge / retype a primitive) and non-smooth costs
  (free-space violations, coverage), but is slow on continuous parameters (section 1).
- **So a hybrid (memetic) search**: evolution over structure, and each world's continuous parameters refined by a few
  Gauss–Newton or Adam steps (Lamarckian: the refined parameters go back into the population). Both run batched on the
  GPU. The population's spread is a by-product: where many good worlds disagree, the map is uncertain.

**Limits.**

- A population does not create information: a wall seen from one side, a short arc, a corridor wall seen edge-on stay
  uncertain.
- The poses come from SLAM; if they are wrong, the best CAD map is consistently wrong (a doubled wall fits a doubled
  trajectory). Joint poses and primitives is stage C (primitives as landmarks in the graph), and for that the right
  tool is sparse nonlinear least squares (Ceres, already our default), not a population.
- Tools are not installed here: JAX with evosax (CMA-ES and other EAs) or PyTorch with EvoTorch, and NVIDIA Warp for a
  differentiable ray caster. A new venv (not `~/.venv-isaac` or `~/.venv-studio`); the benchmark used `~/.venv-robot`'s
  PyTorch read-only.

## Where parallel worlds are clearly the right tool

- **Calibrating the simulator to real data**: the laser noise, mixed pixels, dropouts and odometry error model of
  `sim2d.py` have few, global parameters and a non-differentiable objective (statistics of simulated scans and of SLAM
  runs against the real logs). Thousands of simulated runs in parallel with CMA-ES is a standard real-to-sim setup.
- **Tuning the extractor's thresholds** (`walls.py`: ridge threshold, tolerances, arc limits) against the simulator's
  wall metrics: a handful of parameters, a black-box score, many environments; CMA-ES on CPU workers is enough.
- **Global structure hypotheses** for one hard region (the hub, a corridor with doors): many candidate layouts
  scored by ray casting, as above.

## Verdict

| use | verdict |
|---|---|
| EA for each segment's continuous parameters | **no**: least squares is exact, about 100 times faster, gives covariance |
| EA for segmentation of an ordered chain | **no**: dynamic programming is exact and faster; **do this in `walls.py`** (greedy split: 47 % right) |
| GPU population of CAD worlds, ray-cast cost, evolution over structure + gradient refinement | **feasible** (0.6 s per evaluation of 1,000 worlds unfused); worth it offline for hard regions and to check free-space consistency; not per scan |
| gradients through a soft ray cast | feasible locally; needs annealing; cannot change structure |
| parallel worlds to calibrate the simulator and tune the extractor | **yes**: global parameters, black-box objective |

Suggested order: (1) dynamic-programming segmentation in `walls.py` (cheap, measurable on the simulator's wall
metrics); (2) CAD fusion P0; (3) the simulator's noise model calibrated against the real logs by CMA-ES; (4) the GPU
ray-cast population for hard regions, if (1)–(3) leave them wrong.

## References

- Storn & Price: *Differential Evolution*, J. Global Optimization 1997; Hansen: *The CMA Evolution Strategy: A
  Tutorial*, [1604.00772](https://arxiv.org/abs/1604.00772).
- Jackson et al.: *An algorithm for optimal partitioning of data on an interval*, IEEE SPL 2005; Killick, Fearnhead,
  Eckley: *Optimal detection of changepoints with a linear computational cost* (PELT), JASA 2012.
- Isack & Boykov: *Energy-based geometric multi-model fitting* (PEARL), IJCV 2012 (multi-model fitting without order).
- Nguyen et al.: *A comparison of line extraction algorithms using 2D range data*, Autonomous Robots 2007.
