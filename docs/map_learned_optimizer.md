# A learned map optimizer rewarded by localization? (evaluation, December 2026)

The question: can the map optimizer (`--map-opt`, `map_clean`, `--lifelong`) be extended by an **unsupervised**
learning framework that removes dynamic objects, noise and redundancy, with **localization certainty / accuracy as the
reward** instead of similarity to a CAD drawing? Four papers were given as a starting point.

## 1. The four papers

All four are about **skeletons of 3-D point clouds**; none is about SLAM maps, localization or dynamic objects.

| paper | what it does | learned? | signal | relevance here |
|---|---|---|---|---|
| Wen, Yu, Tao: *Learnable Skeleton-Aware 3D Point Cloud Sampling*, CVPR 2023 (PDF refused automated fetch; summary from memory, unchecked) | samples a small subset of an object's points, guided by a learned medial-axis skeleton (skeletal points + radii, learned without skeleton labels), so the subset keeps the shape's topology | yes | skeleton part unsupervised (reconstruction-style losses); sampler trained by the **downstream task loss** (classification, retrieval, reconstruction) | the *pattern* is the useful part: a point selector trained end-to-end by what the points are used for. Objects of ~1-2 k points (ModelNet), not maps |
| Onghena, Velasco-Forero, Marcotegui: *MorphoSkel3D*, arXiv 2501.12974 (2025) | morphological (rule-based) skeleton of a point cloud, used to weight sampling | skeleton no; sampler via the classification loss | ModelNet40 at 128 points: OA 89.5 % vs 89.1 % (learned skeleton) vs 70.4 % (FPS) | shows a hand-made structure prior matches the learned one. Code: github.com/Pierreoo/MorphoSkel3D |
| Jayadevan, Delp, Pizlo: *Skeleton Extraction from 3D Point Clouds by Decomposing the Object into Parts*, arXiv 1912.11932 | curve skeleton via generalized-cylinder parts, part selection by binary integer program | no | geometry | none for the localization map; at most for a topological (free-space) graph |
| Yang et al.: *A Novel Scheme about Skeleton Optimization Designed for ISTTWN Algorithm*, Remote Sensing 14(23) 6097, 2022 | prunes / smooths **tree** skeletons from terrestrial lidar (twig pruning, bifurcation merging) | no | geometry; completeness 97.8 %, correctness 95.7 % | the pruning rules (spurs, near-duplicate branches) apply to a **Voronoi / skeleton roadmap of free space**, not to the localization map |

Take-away: what transfers is **task-oriented sampling** (Dovrat et al., *Learning to Sample*, CVPR 2019; Lang et al.,
*SampleNet*, CVPR 2020; Wen et al. 2023): learn which points to keep from the loss of the task that consumes them. For us
the task is localization. The skeleton itself is the 2-D analogue of the wall centreline that `walls.py` already
extracts; it does not by itself say what localization needs.

## 2. What the repo already measures (the reward exists)

| tool | label-free signal | measured |
|---|---|---|
| `loc_eval` (held-out odd scans vs map of even scans) | `sigma_weak` (certainty), restart `spread`, `ambiguous`, `offset` (map/trajectory self-consistency) | Stata: `--map-opt 3` offset 4.9 → 2.3 mm; cleaning sigma 1.89 → 1.76 mm; **0 % ambiguous before and after** |
| `map_clean` | free-space contradictions | sim D1: moving obstacles 100 % removed, walls 0.12 % wrongly removed |
| `map_sim` + `eval_loc` (simulator built from the map) | exact global / relative error, NEES | localize B on map A: **7.46 cm global, 1.73 cm after rigid fit, NEES 5676**; with `--map-opt 3` + clean: 7.48 cm |
| `--lifelong` + `eval_lifelong` | change recall / false removals | real Stata session pair |

Two consequences for the reward:

1. **Certainty is not accuracy here.** The localizer reports ~2 mm while it is 7 cm off (NEES 5676): the error is the
   map's own deformation, which every map point shares, so the match is precise and wrong. A reward on
   `sigma_weak` would be maximised by a map that is sharp and consistently wrong.
2. **Certainty rewards keeping junk.** The GICP information grows with every point, so removing anything lowers it. A
   parked cart or a ghost wall *raises* certainty today and causes the error tomorrow. A certainty reward would keep
   exactly the semi-static objects we want gone.

So the reward must be **held-out accuracy across time**, with certainty only as a calibration term.

## 3. A reward that cannot be gamed

Score an edited map M by localizing data that did not build it:

```
R(M) = - E_heldout[ relative error (1 s, 10 s) ]          cross-validated: other scans, better other sessions
       - a * failure / ambiguity rate (restarts at 5 cm / 2 deg and 25 cm / 5 deg)
       - b * |log NEES / 2|                                 honest uncertainty, not small uncertainty
       - c * size(M)                                        redundancy has a price
```

- **Without ground truth:** relative error between held-out poses is measured against the *other session's own
  odometry-free SLAM* only up to its error, so use registration consistency instead: localize session B on M, and
  check B's localized trajectory against B's own scan-to-scan registrations (`map_verify` tier 1 revisit / local
  consistency). This is self-supervised and needs no CAD and no ground truth.
- **Across sessions is what matters:** Stata (~80 recordings of one building, 17 with ground truth) and OpenLORIS
  café: build on session k, reward on k+1..k+n. Within one recording, held-out odd scans see the same people and the
  same carts, so the reward cannot see semi-static objects.
- **Simulator:** `map_sim --changes` gives exact truth and controlled changes, but its world is our map (circular); use
  it for development, confirm on the real session pairs.

## 4. Does it need learning, and which kind?

The decision is per map element: **keep, drop, or down-weight** (points / cells for clutter and noise; keyframes and
edges for redundancy). Three levels, in increasing cost:

1. **Per-map optimisation, no network (do first).** Give each 5 cm cell a weight w in the localizer's GICP cost and
   minimise the held-out loss over w. The localized pose is an argmin, so its gradient with respect to w comes from the
   implicit function theorem (one 3×3 solve per scan; the Hessian is already computed in `loc_eval`). Plus an L1 /
   size penalty. This is "learning the map" for one site, fully unsupervised, and it tells us whether the headroom
   exists before any network is trained.
2. **A learned per-cell classifier (the task-oriented-sampling idea).** Features per cell: hit / miss counts per
   session, age and last-seen, normal consistency, thickness, distance to the skeleton, contribution to the weak
   direction's information. Target: the weights from (1) on many maps (simulator + Stata pairs). It then predicts
   weights on a new map from one session, before any second session exists. Small (MLP or a point network), CPU.
3. **Reinforcement learning: no.** The reward is cheap, per-element and nearly local; a policy over sequential edits
   would learn what (1) computes directly by gradient. RL is only worth it if edits interact globally (e.g. choosing
   which loop edges to keep changes the poses), and there the right tool is the pose-graph optimiser.

**Redundant edges and keyframes** are not a learning problem: drop the keyframes / edges with the least information
for the remaining graph (Kretzschmar & Stachniss, information-theoretic compression of pose graphs, IJRR 2012;
Carlevaris-Bianco & Eustice, generic linear constraint node removal), then check with the same reward that
localization did not degrade. That also bounds the map size for lifelong runs.

**Dynamic objects:** what moved during the recording is solved (`map_clean`, 100 %). What stays put during the
recording but moves later is the real gap; only cross-session evidence (the reward above, or the lifelong mode) or
semantics (camera labels, Semantic2D) can find it. A learned classifier from (2) with cross-session features is the
semi-static detector.

## 5. Where the gain is, honestly

- On the single Stata recording, localization is **saturated**: no ambiguous scans, sub-2-mm certainty, and the
  cleaned map moved the numbers by 0.1–0.3 mm. A learned optimizer cannot show a gain there.
- The 7 cm error in the simulator is **map deformation**, which removing or weighting points cannot fix; only moving
  them (`--map-opt`, loop closure) can. The reward must therefore stay attached to the geometry optimiser, not replace it.
- Headroom exists in: changed environments (Stata session pairs, OpenLORIS café, `map_sim --changes`), crowded
  scenes, corridors (weak direction), and compressed maps (size vs accuracy).

## 6. Plan and go / no-go

1. **Reward harness**: `eval_map_reward.py` = build on session A, localize B..N (`--loc-map`), compute R(M) as above;
   run it on the existing map variants (raw, `--map-opt`, `map_clean`, lifelong). Baseline table.
2. **Per-map weight optimisation** (level 1) on Stata pairs and `map_sim --changes`. Report: held-out relative error,
   failure rate from 25 cm / 5 deg, NEES, map size; and what got down-weighted (plot).
3. **Go** to the learned classifier (level 2) only if step 2 improves cross-session relative error or failure rate
   beyond run-to-run noise on real pairs; otherwise keep `map_clean` + lifelong and stop.
4. Keyframe / edge sparsification by information, judged by the same reward (independent of 2–3).

## References

- Wen, Yu, Tao: *Learnable Skeleton-Aware 3D Point Cloud Sampling*, CVPR 2023.
- Onghena, Velasco-Forero, Marcotegui: *MorphoSkel3D*, [2501.12974](https://arxiv.org/abs/2501.12974).
- Jayadevan, Delp, Pizlo: *Skeleton Extraction from 3D Point Clouds by Decomposing the Object into Parts*,
  [1912.11932](https://arxiv.org/abs/1912.11932).
- Yang et al.: *A Novel Scheme about Skeleton Optimization Designed for ISTTWN Algorithm*, Remote Sensing 14(23) 6097, 2022.
- Dovrat, Lang, Avidan: *Learning to Sample*, CVPR 2019; Lang, Manor, Avidan: *SampleNet*, CVPR 2020.
- Kretzschmar, Stachniss: *Information-theoretic compression of pose graphs for laser-based SLAM*, IJRR 2012;
  Carlevaris-Bianco, Eustice: *Generic node removal for factor-graph SLAM*, T-RO 2014.
- Dymczyk et al.: *The gist of maps: summarizing experience for lifelong localization*, ICRA 2015 (map summarisation
  for localization).
