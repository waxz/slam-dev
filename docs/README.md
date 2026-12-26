# Documentation

| document | contents |
|---|---|
| [realtime_design.md](realtime_design.md) | **real time on an ARM board**: what Manifold's Odin and FAST-LIVO2 show, our measured budget, three levels by deadline, steps R0–R5 |
| [cookbook/](cookbook/README.md) | **the SLAM cookbook**: theory and guidance, mirrored by this project's code and benchmarks; as [web pages](https://waxz.github.io/slam-dev/cookbook/) |
| [research_workflow.md](research_workflow.md) | **how we improve a method**: frame, audit, observe, attribute, survey, plan, prove, measure, conclude; gates and stop rules. Case files in [cases/](cases/) ([the 3-D back end](cases/backend3d.md), [the gap to GLIM on math-hard](cases/gap_math_hard.md), [lost sweeps](cases/lost_sweeps.md), [bad matches](cases/match_quality.md), [a pose a robot can use](cases/smooth_pose.md), [the gravity that shakes](cases/shaking_gravity.md), [too slow, and still in time](cases/falling_behind.md)) |
| [plan_visual_slam.md](plan_visual_slam.md) | **the next stage**: evaluation of 2-D and 3-D, what is ready for visual SLAM, design, milestones against ORB-SLAM3, then lidar-visual |
| [benchmark_3d.md](benchmark_3d.md) | **the 3-D, visual and lidar-visual benchmark**: six recordings, eight systems, one scoring; spread, settings, limits |
| [benchmark.md](benchmark.md) | the Freiburg benchmark: method, results against published work, our GMapping and Cartographer runs, mit-csail |
| [simulator_and_walls.md](simulator_and_walls.md) | the file-driven simulator, wall extraction (CAD-style lines, scored on the floor plan), sources in the viewers |
| [datasets.md](datasets.md) | the data in use and for future tests: Freiburg, OpenLORIS, the simulator, Cartographer's public bags (evaluated, first picks) |
| [openloris.md](openloris.md) | OpenLORIS-Scene: download, conversion (`scripts/openloris_reader.py`), the ground truth's frame, results |
| [options.md](options.md) | every `ct_frontend` option, with its measured effect |
| [decoupled_backend.md](decoupled_backend.md) | **plan: a front end that never waits**: local SLAM (local poses, never written by the back end) and global SLAM (in-order keyframe queue, keyframe-counted schedule): reproducible and non-blocking; quick tests Q1–Q3, milestones D1–D4 |
| [process_split.md](process_split.md) | **design: three processes over fastmq** (data loader, SLAM, web UI): topics and their modes, determinism in replay, milestones M0–M5 with checks, risks |
| [revisit_events.md](revisit_events.md) | **evaluation: revisits as events** (reduced pose graph): on mit-killian half the submaps add < 25 % new area, 2,420 loops onto 139 submaps; design, risks, quick tests |
| [odometry_sync_and_threads.md](odometry_sync_and_threads.md) | **real-time odometry and a deterministic back end**: the stamped odometry stream (interpolation at run time, covariance, late correction, online time offset); one back-end step for sync and async (`--async-delay`); lessons learned |
| [findings-2026-12.md](findings-2026-12.md) | what was investigated and measured in December 2026 (front end, loop closure, free space, real time) |
| [gpu_loop_search.md](gpu_loop_search.md) | GPU exhaustive loop search over an exported run; the office_ring / hub failures are corridor degeneracy in the front end (measured) |
| [gpu_batch_refine.md](gpu_batch_refine.md) | evaluation: GPU batch re-matching of an exported map and trajectory (measured: does not help; what would) |
| [cad_gpu_matching.md](cad_gpu_matching.md) | evaluation: scan matching against the CAD map's distance field on the GPU (tracking, batches, global localization; measured) |
| [cad_optimizers.md](cad_optimizers.md) | evaluation: least squares vs evolution per segment, dynamic-programming segmentation, thousands of GPU worlds (measured) |
| [cad_learned.md](cad_learned.md) | evaluation: a learned (mixture-of-experts) CAD restorer vs the geometric extractor; Daher et al.'s SLAM-to-CAD GAN |
| [cad_fusion.md](cad_fusion.md) | **design (v2)**: per-submap extraction, witnesses, verified primitives, the fused map for matching, landmarks, drawing |
| [semantic_map.md](semantic_map.md) | **semantic map management (generic)**: one object, one definition; observations vs objects, lifecycle, invariants, transactions; local merge and global rebase |
| [wall_consistency.md](wall_consistency.md) | **one wall, one definition**: a doubled corridor wall on mit-csail traced to missing cross-pass loops (96 % of candidates rejected on score); wall factors, uncertainty-gated merge or conflict |
| [cad_vs_points.md](cad_vs_points.md) | **CAD map vs point map on seven real runs**: figures, sizes (770–9,700× smaller), labels, DXF / SVG |
| [cad_gaps.md](cad_gaps.md) | **the gap to a working CAD map**: measured state, the fused map (best tracking, loop closure ≈ point map), ten gaps, the shortest path |
| [quick_tests.md](quick_tests.md) | Q1–Q3 before the long work: self-witnessing cleans walls, wall landmarks cut error 22–28 %, why arcs need the map (and why others cannot) |
| [plan_cad_paper.md](plan_cad_paper.md) | **the plan (v2)**: track A (working system, ≈ 20 days), B (paper claims), C (product); milestones with map-use checks, gates, risks |
| [papers/innovation.md](papers/innovation.md) | related research (2024–2026) and where our work can be new: self-witnessed structure, line-and-arc landmarks, a wall-level benchmark |
| [papers/](papers/README.md) | the reading list; [the structure-in-SLAM review](papers/cad_mapping_review.md) |
| [notes/](notes/) | earlier design notes and reviews: the front end review, the state-of-the-art review, simulation realism, the comparison harness, a handover |
| [figures/](figures/) | figures used by the notes |
