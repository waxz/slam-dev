# Where our work can be new (related research, December 2026)

This follows [cad_mapping_review.md](cad_mapping_review.md) and [../cad_fusion.md](../cad_fusion.md). It adds a
targeted search (seven queries) and three papers read in full: "When to Trust the BIM", Graph-Loc and GAN-SLAM. Details
marked "snippet" come from search results only.

## What exists

| line of work | examples | structure | built online? | what it does with it |
|---|---|---|---|---|
| structure as a fixed prior | Boniardi et al. 2017; ERPoT; **Graph-Loc** ([2602.08417](https://arxiv.org/abs/2602.08417)); S-Graphs with plans ([2408.01737](https://arxiv.org/abs/2408.01737)); MVP-SLAM; Hilti-Trimble-Oxford benchmark ([2607.06464](https://arxiv.org/abs/2607.06464)) | polygons, point-line graphs, walls / rooms from CAD or BIM | no | localization in, or alignment to, a given plan |
| trusting a prior | **When to Trust the BIM** ([2611.09045](https://arxiv.org/abs/2611.09045)) | BIM walls as lines, rooms | no (fixed BIM) | witness counting (1 wall: nothing, 2: detection, 3+: attribution), χ² test, attribution of one fault at a time to a wall, a room or odometry bias; corridors left "unverified" |
| structure built online, as landmarks | SoMaSLAM ([2409.15736](https://arxiv.org/abs/2409.15736)); S-Graphs (3-D planes, rooms); Floorplan-SLAM ([2503.00397](https://arxiv.org/abs/2503.00397), stereo planes) | lines (Manhattan, sparse ranges) / planes | yes | landmarks plus soft structural priors; a floor plan from planes |
| lines for odometry only | 2DLIW-SLAM ([2404.07644](https://arxiv.org/abs/2404.07644)) | per-scan lines | per scan | lidar, IMU and wheel residuals; lines are not kept as a map |
| raster cleanup | GAN-SLAM ([2504.19653](https://arxiv.org/abs/2504.19653)); Daher et al. ICPR 2022 | occupancy image | yes (GAN on the grid) | a cleaner picture. GAN-SLAM maps circular buildings as square, may hallucinate, and is for mapping only |
| offline floor plans | FloorSAM ([2509.15750](https://arxiv.org/abs/2509.15750)), RoomFormer, HEAT | room polygons | no | vector plans from point clouds |
| degeneracy | DARE-SLAM ([2102.05117](https://arxiv.org/abs/2102.05117)); DAMS-LIO; Graph-Loc (weak modes frozen, then released); 2DLIW-SLAM (wheels in a narrow test) | — | — | eigen-analysis, then other odometry along the weak direction |
| map consistency | retroactive loop closure ([2607.13516](https://arxiv.org/abs/2607.13516)); MapEval ([2411.17928](https://arxiv.org/abs/2411.17928)); SLABIM ([2502.16856](https://arxiv.org/abs/2502.16856)) | — | — | missed loops from graph consistency; map metrics against a point cloud or BIM (IoU, completeness) |

What none of them do (as far as found):

- An online parametric map with arcs, in 2-D lidar SLAM. Curved walls appear only as a failure ("circular buildings
  mapped as square") or in old offline extraction papers.
- A check of the map's structure against itself, without a prior. The witness and identifiability logic exists, but only
  against a BIM.
- One map that holds points and primitives, each measurement used once, with the primitive's trust decided by the points
  that support it.
- A wall-level benchmark with exact plans, arcs included. GAN-SLAM and SLABIM use IoU against hand-made masks or a BIM;
  MapEval compares point clouds. The Hilti challenge scores the trajectory only.

## What is not new (do not claim it)

- Wheel odometry along a corridor (`--degen-remap`): DARE-SLAM, DAMS-LIO and Graph-Loc do the same. Our analysis of it is
  useful, though (below).
- Structural priors such as Manhattan (SoMaSLAM, Graph-Loc), and walls as landmarks in general (S-Graphs, in 3-D).
- GAN or learned raster restoration (Daher et al., GAN-SLAM); and GPU loop search or batch refinement, measured here not
  to help ([../gpu_loop_search.md](../gpu_loop_search.md), [../gpu_batch_refine.md](../gpu_batch_refine.md)).

## Added from an external survey (post-optimization map reconstruction; checked December 2026)

| work | what it is | for us |
|---|---|---|
| **Occupancy-SLAM** (Wang, Zhao, Huang; T-RO 2025, [2502.06292](https://arxiv.org/abs/2502.06292)) | poses and a parameterized occupancy grid optimized **jointly**, 2-D laser | the closest joint pose-and-map work. It is dense: cells, not primitives. It is C2's nearest neighbour: we jointly estimate poses and a few verified walls and arcs. A baseline if its code is available. It also explains why our two-step re-matching failed ([../gpu_batch_refine.md](../gpu_batch_refine.md)) |
| C-Blox (Millane et al., IROS 2018, [1710.07242](https://arxiv.org/abs/1710.07242)) | TSDF submaps on a pose graph, merged only when relative localization is certain | the same principle as C1's witnesses (merge only consistent copies), in 3-D dense mapping; cite |
| Voxgraph (Reijgwart et al., RA-L 2020) | TSDF submaps aligned by correspondence-free SDF registration in the pose graph | submap-to-submap constraints from distance fields; our CAD distance field could give the same between submaps |
| Virtual occupancy grid (Ho, Sodhi, Kaess, IROS 2018) | a global grid queried on demand over optimized submaps | what our viewer does with submap frames; nothing new for us |
| TT-OGM (Davies et al., [2504.19654](https://arxiv.org/abs/2504.19654), submitted to RAS); MCN-SLAM (Katsumata et al., Advanced Robotics 2022, [2103.09071](https://arxiv.org/abs/2103.09071)) | GAN cleanup / completion of the occupancy grid (TT-OGM's group also wrote GAN-SLAM) | the raster family we rejected ([../cad_learned.md](../cad_learned.md)): no parameters, may invent walls, not checked by localization |
| Iterative RANSAC + topology restoration (Gao et al., J. Building Eng. 2024) | lines from a registered cloud, then collinear gaps merged and corners snapped; non-Manhattan | offline. Its topology pass is what gap 8 (drawing structure) needs ([../cad_gaps.md](../cad_gaps.md)) |
| Space partitioning (Fang, Lafarge et al., ISPRS J. 2021) | a polygonal cell complex; energy minimization selects the walls; closed room polygons | offline. A strong global consolidation for rooms (with Floorplan-SLAM's binary programme); a post-hoc baseline for C3 |

Corrections to the survey:
- Occupancy-SLAM's title says "Simultaneously", and it is T-RO 2025.
- MCN-SLAM is 2021/2022 (Advanced Robotics), titled "Map completion from partial observation using the global
  structure of multiple environmental maps".
- TT-OGM is a preprint "submitted to RAS" (the published 2026 claim was not verified).
- Floorplan-SLAM is a stereo-camera point-plane system, not lidar.
- The HAL link given for Kakuma et al. could not be checked and looks like Fang et al.'s paper.
- Several reference lists are attached to the wrong entries.

What the survey leaves out:
- curved walls;
- checking the vector map against the scans (self-consistency);
- using the vector map for localization or loop closure (Graph-Loc, ERPoT, S-Graphs, SoMaSLAM, "When to Trust the BIM");
- degeneracy.

Its pipeline view (compose submaps, then optimize jointly, then vectorize afterwards) has no slot for **an online vector
map that is verified and used by SLAM**. That empty cell is ours. Q4 ([../quick_tests.md](../quick_tests.md)) shows why
the post-hoc route is not enough: the raw vectorization loses 20–44 % of scans when used as a map.

## Two CAD-reconstruction papers (checked December 2026)

**Pottmann, Leopoldseder, Wallner, Peternell: *Recognition and reconstruction of special surfaces from point clouds*,
ISPRS Archives XXXIV-3 (2002)** ([paper149.pdf](https://www.isprs.org/proceedings/XXXIV/part3/papers/paper149.pdf)).
Reverse engineering of CAD surfaces from 3-D scans:
- normals are estimated, then approximated in **line space** (a linear line complex in Plücker coordinates). That
  classifies the motion generating the surface (translation: cylinder or extrusion; rotation: surface of revolution;
  helical) and gives its axis and pitch;
- planes are found in a **space of planes** with a Euclidean metric, d_μ(A, B)² = ∫ (difference of the two planes)²
  over the region of interest. Unlike the Gaussian sphere, parallel faces stay separate;
- pipe, moulding and developable surfaces;
- **active contours** (B-spline curves and surfaces) fitted by minimizing local quadratic approximants of the squared
  distance function: no point-to-parameter correspondences needed.

For us (2-D):
1. **A better metric for our constraints.** Our parallel and collinear tests use separate angle and offset tolerances.
   Pottmann's d_μ measures how far two lines are apart *over the extent of the walls*: an angle difference counts more
   on a long wall. It is the principled test for "same virtual line" and for clustering directions.
2. **Our arc vote is the 2-D case of the line-complex idea.** Normals of a straight wall are parallel (translation);
   normals of a circular wall meet at one point (rotation). The same test can tell a straight wall from an arc without
   a vote.
3. **The generic curve model.** Arcs are not generic enough. An active-contour B-spline fitted by squared-distance
   minimization handles any curved wall, with no correspondences. This is the candidate for the curves step (after
   lines).

**Sørensen, Mark, Møgelmose: *A RANSAC Based CAD Mesh Reconstruction Method Using Point Clustering for Mesh
Connectivity*, ICMVA 2021** ([AAU PDF](https://vbn.aau.dk/ws/files/388959647/ARansacBasedCADMeshReconstructionMethod.pdf)).
Planar CAD meshes of steel beams from 3-D scans, for robot painting:
- recursive RANSAC removes one plane after another;
- per plane, a k-nearest-neighbour density filter: the threshold is picked from the histogram's cumulative curve, and
  it removes edges and outliers;
- **points within the RANSAC radius of every plane–plane intersection line are removed**, which splits each plane into
  convex clusters that do not touch;
- Euclidean clustering (just under 2r);
- vertices are the intersections of plane triplets, kept only if within R of a cluster;
- faces by a radial sweep, joined at shared vertices.

It assumes constant point density and planar objects, has no regularity constraints and no handling of occlusion, and
was shown on small objects.

For us:
1. **Leave out the points at corners when refitting walls.** Points near the intersection with another wall belong to
   both walls and bias each fit; removing them (as Sørensen et al. do at plane intersections) should sharpen corners
   and wall directions.
2. **Corners where walls meet.** Their vertex selection (intersections kept only near a cluster) is our endpoint
   snapping.
3. Their density filter does not carry over: lidar density falls with range. Our free-space labels do that job.

Neither paper uses free space, constraints between primitives, occlusion or gaps, or tests the model by using it (Q4).
Those remain our additions.

## Candidate contributions, ranked by novelty × what we already have

### C1. Self-witnessed structure: the map checks itself (no prior)

Each submap extracts its own primitives in its own frame. Every submap that sees a wall is an independent witness of it.
This is "When to Trust the BIM"'s witness logic turned on the map itself:

- consistent copies (within their thickness) → one global primitive (a landmark: C2);
- disagreeing copies → attribute the conflict:
  - a trajectory error → a targeted loop search between those submaps;
  - a changed scene → the primitive is split and dated;
  - clutter → the primitive is demoted;
- one witness only → unverified (as their corridors).

Why it matters: our measurements show the CAD map's problem is consistency (spurious walls 12–37 % at the SLAM poses,
0 % at the true poses) and not extraction. The same mechanism produces the map and its uncertainty: a "consistency map"
nobody else outputs.

Measured: spurious walls → about 0 on the simulator worlds without losing coverage; loop-search triggers against the
truth (precision and recall of "a duplicated wall means a trajectory error"); no prior used.

### C2. Lines and arcs as landmarks in 2-D lidar graph SLAM, with honest information

Keyframes observe the global primitives: point-to-line and point-to-arc residuals with each primitive's support as
information. A wall constrains only across itself; an arc constrains the across direction and its position. One wall
seen from many keyframes pulls them together, so the residual warp (5–6 cm on hub and office_ring) should fall, and with
it the duplicates (C1 closes the loop).

New compared with SoMaSLAM (lines, Manhattan, sparse ranges) and S-Graphs (3-D planes): arcs, full scans, and primitives
that come from C1's verification rather than raw extraction. Measured: trajectory error and wall precision on the four
worlds; the Freiburg relations unchanged or better; OpenLORIS; map size (MB), the way Graph-Loc reports it
(0.25–0.85 MB against 56–133 MB for point clouds).

### C3. A wall-level benchmark with exact plans, and degradations

The simulator already gives exact floor plans, arcs included, and controlled sensor and odometry faults: freezes, late
stamps, scale and bias. Wall metrics already exist: coverage, precision, spurious, offset, arc centre and radius,
thickness.

The package:
- a set of generated buildings (procedural, Manhattan and not, round halls, corridors with repeated doors);
- the metrics;
- baselines: ours, Cartographer, SLAM Toolbox if wrapped, post-hoc `walls.py` on each.

This fills a gap the search found (no standard wall-level metric) and is cheap for us. As a dataset or tool paper, or as
the evaluation half of C1/C2.

### C4. Errors that loop closure cannot see (an analysis, not a method)

On office_ring the scan matcher shortened corridors by 4.4 %, the same way on every lap. Loops between laps then agree
with the error: even perfect loops (only the right ones kept) left 175 cm. A test for "lap-consistent bias", such as
comparing path length against odometry per corridor pass, is cheap, and it explains a class of failures the
loop-closure literature does not discuss. It belongs in a C1/C2 paper as motivation: structure, unlike loops, can expose
a corridor shortened alike on every pass, because a wall's two ends are seen from its corners.

### Not first: learned components

A per-beam or per-primitive structure/clutter classifier trained on simulator labels (validated on Semantic2D). It is
useful inside C1 (demotion), not as a contribution on its own.

## Suggested paper

**"Self-consistent CAD mapping: 2-D lidar SLAM that builds, verifies and uses a line-and-arc floor plan online"** =
C1 + C2, evaluated with C3; C4 as motivation. Target: RA-L / IROS.

Comparisons:
- points only (ours today, Cartographer);
- lines only with a Manhattan prior (a SoMaSLAM-style ablation);
- post-hoc extraction (`walls.py` on the final map);
- raster cleanup (cite GAN-SLAM's own failure on round buildings; reproduce it only if its code is available).

Ablations: witnesses on and off, arcs on and off, landmarks on and off.

Minimum results before writing:
1. C1 on the four simulated worlds: spurious → about 0, coverage kept.
2. C2: hub and office_ring trajectory error below 5.6 / 6.2 cm, precision up; Freiburg not worse.
3. Real data: OpenLORIS (ground truth) and mit-csail (relations), with the consistency map.

Order of work: exact segmentation (for clean witnesses) → C1 offline in Python → C2 in C++ (Ceres) → C3 packaging.
