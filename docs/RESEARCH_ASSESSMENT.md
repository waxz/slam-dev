# What is new here, and how to make it a valid research project

Status 2026-12-17. Based on the results in `FRONTEND_REVIEW.md` (sections 4-7b) and `SIM_REALISM.md`.
References are from memory; a systematic literature search is the first task in the plan below.

## 1. Where the work stands

- **System:** a 2-D lidar SLAM system in C++.
  - continuous-time front end with noise-adaptive GICP / point-to-line matching and information-weighted points;
  - keyframe / submap map with re-rendering;
  - submap pose graph with verified loop closures.
- **Accuracy on the real Stata bag:** on par with Cartographer (segment 1 8.5 vs 6.6 cm, segment 2 5.2 vs 6.2 cm,
  carried drift 9 vs 8 cm).
- **Accuracy on simulation:** 2-20x better than Cartographer.
- **Cost:** 1/4-1/14 of Cartographer's CPU time and 1/10 of its memory.
- **Tooling around it:**
  - a ROS-free Cartographer driver;
  - a matcher-only benchmark;
  - an oracle "shadow tracker";
  - a module-swap runner that puts Cartographer's own matchers into our pipeline;
  - a real-data reader and checks for the Stata data;
  - a simulator profile calibrated from the real sensor.

## 2. What is not new (be explicit about it)

Almost every building block has a published precedent:

| our component | closest prior work |
|---|---|
| begin + end pose per scan (continuous-time deskew) | CT-ICP (Dellenbach et al., ICRA 2022) |
| block-covariance residual | GICP (Segal, Haehnel, Thrun, RSS 2009); NDT (Biber, Strasser, IROS 2003) |
| voxel-hash local map | KISS-ICP (Vizzo et al., RA-L 2023); iG-LIO |
| odometry prior with kinematic constraints | Kinematic-ICP (Guadagnino et al.) |
| degeneracy detection, solution remapping | Zhang, Kaess, Singh (ICRA 2016); X-ICP (Tuna et al., T-RO 2023) |
| weighting point-to-plane against point-to-point by geometry | GenZ-ICP (Lee et al., RA-L 2024) |
| robust priors | dynamic covariance scaling (Agarwal et al., ICRA 2013) |
| submaps as pose-graph nodes, branch-and-bound loop closure | Cartographer (Hess et al., ICRA 2016) |
| keyframe map re-rendered after loop closure | LIO-SAM-style keyframe maps |
| 2-D keypoints (corners, depth edges) | FLIRT (Tipaldi, Arras, ICRA 2010); FALKO (Kallasi et al., RA-L 2016) |

A paper that presents the system as "a new SLAM method" will be judged against this table. Its novelty as a
method is incremental.

## 3. What could be a genuine contribution

Ranked by how defensible it is.

### A. Component-level error attribution for 2-D lidar SLAM on real data (strongest)

The question is: *where does the error of a lidar SLAM system actually come from?* The tools built here answer it
stage by stage, on real data, across frameworks:

- **Oracle substitution:** the shadow tracker replaces one stage by its ground-truth version and keeps everything
  else. A perfect map gives segment 1 1.9 cm against 9.7 cm, so map corruption is the dominant term there. In the
  corridor even a perfect map drifts, so degeneracy plus odometry is the dominant term there.
- **Cross-framework module swapping:** Cartographer's own matchers run inside our map and graph. That attributes
  its local-precision edge to its matcher (1 s error 0.77 vs 0.89 cm) and our corridor robustness to ours (end
  error 3-4 vs 19-26 cm).
- **Honesty checks of every graph edge** (NEES against ground truth): odometry edges honest (2.2); loop edges 4.5x
  overconfident (13).
- **Matcher-only benchmark** with identical maps and starts: Cartographer's Ceres matcher has a basin of about
  10 cm / 2 deg and, with its prior, stays where it starts. Ours converges from 20-50 cm / 5-10 deg.
- **Rejected hypotheses, with evidence:** gyro bias; ground-truth scale error; down-weighting uncertain map writes;
  sliding-window regret without new information.

Benchmarks usually compare whole systems by ATE. Attribution of error to stages, with oracle substitution and
cross-framework swaps on real data, is much rarer. **This must be checked by a literature search before it is
claimed.** If it holds, this is a benchmark / analysis paper (RA-L, IROS, ICRA). The method is the experimental
protocol and the open tooling; the results are the findings.

### B. A lightweight 2-D SLAM with Cartographer-level accuracy (moderate)

Same accuracy as tuned Cartographer on real data, better on simulation and in corridors, at a fraction of the CPU
and memory. This is an engineering / system contribution. It needs to be shown on standard 2-D benchmarks against
the systems people use (Cartographer, slam_toolbox, Hector, GMapping), with the latency tail fixed (loop search and
optimisation off the tracking thread).

### C. Specific techniques (weakest alone, good as parts of A or B)

- **Noise-adaptive residual choice from the scan itself** (second-difference noise estimate -> GICP or
  point-to-line). Delta to GenZ-ICP: adaptation by measured sensor noise rather than geometry.
- **Information-weighted points** along the weak direction (beta from the eigenvalue ratio). Delta to X-ICP and
  Zhang 2016: reweighting rather than removing or constraining.
- **Degeneracy-triggered submap boundaries:** a degenerate stretch becomes its own submap. Not seen in Cartographer
  or slam_toolbox, but needs a search.
- **Simulator calibration from real statistics,** and the negative finding that a calibrated profile still does
  not reproduce the real failure: biased weak information in corridors. That is a useful sim-to-real lesson.

### D. Localizability-aware map maintenance, evaluated in a map-in-the-loop simulator (new, 2026-12-17)

The idea: treat the map as an object whose quality is how well it localizes, and maintain it by that criterion.

- measure map quality by localization: precision, ambiguity, map/trajectory consistency (`loc_eval`); in a
  simulator built from the map, global and relative error with exact truth;
- edit the map to improve that measure, not to improve wall thickness: multi-view optimisation, free-space
  cleaning with a localizability guard, later semantic removal of movable objects;
- keep it valid over time (lifelong): change detection by free-space evidence against the stored map, submaps
  retired or replaced, tested across the Stata recordings of the same building over a year.

**Prior art to check:**

- dynamic removal by free space (OctoMap ray casting, Removert, ERASOR, Dynablox);
- semantic removal (SuMa++ and others);
- lifelong 2-D SLAM (slam_toolbox's lifelong mode; long-term localization such as Biber and Duckett's dynamic maps);
- localizability / localization-quality maps (localizability fields, map evaluation for AMCL-style localization).

Each part alone exists. The combination, and the evaluation protocol (map-in-the-loop simulation with exact
global / relative error plus real long-term recordings), is plausibly a contribution, together with the attribution
study (A). The literature check decides.

**Status of the parts.**
- Map optimisation and localization-based evaluation work on real data (offset 4.9 -> 2.3 mm).
- Guarded cleaning removes all simulated dynamic obstacles with 0.12 % false wall removals.
- The simulator-from-map and the localization mode are built (`FRONTEND_REVIEW.md` 5k). Results:
  - the localization floor with a perfect map is 0.6 cm global and 0.27 cm relative over 1 s;
  - with a SLAM map, the global error is the map's error (8.9 cm, of which 5.5 cm is deformation);
  - the scan-match covariance ignores the map's error (NEES about 1700).
- So the measurable targets for "map quality for localization" are global consistency and a map-uncertainty
  term in the reported covariance, not wall thickness.
- Map-uncertainty term: graph marginals propagated to map points and added to the localizer's covariance. It is
  honest on held-out simulated data (NEES 1.38, after an edge-sigma calibration fitted on another recording).
- The localization floor with a perfect map is the localizer's own surface model (0.6 cm). With finer windows it
  goes to 0.04 cm on exact data.
- Lifelong maintenance runs on simulation and on the real bag:
  - additions are reliable;
  - removals are reliable with a consistent map;
  - on a SLAM map, removals confuse the map's own inconsistency with change. Coupling removal to the map
    uncertainty is the next step and a natural part of contribution D.
- The simulator world is now a TSDF integrated from the real map's points and their viewpoints, with carving that
  does not erode walls. Its sensor statistics match the real bag (spikes 0.30 against 0.23 per 1000, mixed
  pixels 7.3 against 6.8). With it:
  - the perfect-map localization floor is 0.21 cm (0.03 cm with exact data and fine windows);
  - the map term's calibration is mild (odometry x2) and honest on held-out data (NEES 0.98).
- Semantic labels are not built yet.

## 4. What is missing for a valid study (threats to validity now)

| issue | current state | needed |
|---|---|---|
| real data | 1 Stata bag, ground truth for 2 segments (200 s of 408 s) | several Stata bags (17 have ground truth), plus the classic 2-D benchmarks with relation-based ground truth: Intel, FR079, ACES, MIT Killian Court, CSAIL (Kuemmerle et al., "On measuring the accuracy of SLAM algorithms", Autonomous Robots 2009) |
| ground-truth quality | 2-3 cm, and a 10 cm error shared by all methods | report it as a floor; use relation-based metrics where ground truth is weak; rank only differences above the floor |
| tuning hygiene | several thresholds chosen on the same real bag that scores them | tune on simulation and one real bag; freeze; report on held-out bags only |
| statistics | 2 simulated seeds, 1 real run per setting | 10+ simulated seeds; all ground-truth bags; confidence intervals or paired tests |
| baselines | Cartographer (defaults + tuned), KISS-ICP (adapted) | slam_toolbox, Hector SLAM, GMapping (all ROS), Kinematic-ICP (source build), each run as recommended and tuned with the same budget |
| simulator | idealised geometry; Stata profile matches sensor and motion statistics but not the corridor bias | use it for controlled sweeps (noise, outliers, degeneracy), not for headline numbers |
| real-time claim | offline timing; p99 latency 141 ms (optimisation in the tracking thread) | asynchronous back end; report latency percentiles under a real-time replay |
| reproducibility | code in one folder, data on the scratch disk | public code, scripts per table and figure, fixed data versions, a single entry point per experiment |

## 5. A plan that would make it publishable

1. **Literature search (1-2 weeks).** Check the attribution claim (A) and the technique deltas (C) against recent
   lidar-odometry benchmarking and degeneracy work. Decide the framing from what is actually new.
2. **Data (2 weeks).**
   - Get the remaining Stata ground-truth bags (Google Drive quota: retry or browser download).
   - Add the Kuemmerle 2009 relation datasets and a relation-based metric.
   - Freeze the evaluation protocol: zero start pose, ground truth only in scoring, held-out data.
3. **Baselines (2-3 weeks).** A ROS 2 container for slam_toolbox, Hector and GMapping; Kinematic-ICP from source.
   Tune each with the same budget and rules as Cartographer (`tune_carto.py`).
4. **System fixes (1-2 weeks).**
   - Asynchronous back end: latency tail.
   - Loop-edge information from the match Hessian, calibrated by NEES.
   - Ground-truth-free uncertainty reporting.
5. **Attribution study (main experiment, 3-4 weeks).** For every data set:
   - oracle substitution of each stage (map, odometry, matcher via the matcher bench, loop edges);
   - the module-swap matrix (more matchers and back ends behind `slam_modules.hpp`: Karto's correlative matcher,
     NDT, a Cartographer `PoseGraph2D` back end);
   - NEES of every edge type;
   - report an error budget per data set and per environment type (rooms, corridors, open halls, clutter).
6. **Writing.** Contribution A as the core. B and C as the system that the attribution study motivated and
   validated.

## 6. Bottom line

As a "new SLAM algorithm" the work is incremental: its parts exist in the literature, and its accuracy advantage
over Cartographer on real data is not yet shown beyond one bag. The tools and findings around **where the error
comes from** are the more original part, and they are already working on real data with a strong baseline inside
the comparison. Turning that into a valid study needs:

- more real data with trustworthy ground truth;
- held-out tuning;
- the standard ROS baselines;
- statistics.

The plan above is roughly 3 months of work.
