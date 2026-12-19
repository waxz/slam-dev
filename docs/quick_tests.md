# Quick tests before the long work (December 2026)

Three cheap tests of the plan's hypotheses ([plan_cad_paper.md](plan_cad_paper.md)), run before P0–P4. Inputs: the
fixed SLAM's trajectories on the four simulator worlds (Ceres, the viewer's defaults), the exact floor plans. Scripts:
`scripts/bench/q1q2_witness_landmarks.py <sim_dir> <slam.tum>`, `scripts/bench/q3_arcs_scan_vs_map.py <sim_dir>`.

## Q1: does self-witnessing (C1) clean the CAD map?

The run is cut into 15 m stretches of path (stand-ins for submaps). Walls are extracted in each stretch, and copies are
associated across stretches: within 4°, 15 cm, and overlapping by at least 20 cm. Each cluster is merged into one wall,
whose witnesses are the stretches that saw it. Metrics against the true plan (5 cm tolerance):

| world | variant | spurious | precision | coverage |
|---|---|---|---|---|
| hub | whole map (today) | 37.2 % | 62.8 % | 73.4 % |
| | per stretch, raw union | 33.0 % | 67.0 % | 69.8 % |
| | **per stretch, merged** | **19.4 %** | **80.6 %** | **78.1 %** |
| office_ring | whole map (today) | 12.5 % | 86.3 % | 77.1 % |
| | per stretch, raw union | 10.8 % | 88.3 % | 82.7 % |
| | **per stretch, merged** | **2.3 %** | **96.4 %** | **80.8 %** |
| rooms | whole map / merged | 0 / 0 % | 76.0 / 76.3 % | 88.5 / 89.7 % |
| corridor | whole map / merged | 16.6 / 15.3 % | 83.4 / 84.7 % | 88.3 / 89.7 % |

Requiring 2 or 3 witnesses changes little (office_ring 2.2 %; coverage drops at 3).

- **Extract locally, merge globally.** This beats one extraction on the whole map: within a stretch the poses agree,
  while the whole map smears a wall over the residual warp. This confirms C1's design.
- **Disagreement tracks the error.** The spread between a wall's witnesses rises with the true pose error (Spearman
  0.44 on hub, p 0.04; 0.66 on office_ring, p 0.0008; 0.39 on rooms). The attribution signal exists.
- **What is left is misplacement, not duplication.** Hub's remaining spurious walls are as far off as the trajectory
  (5 cm against the 5 cm tolerance). Only better poses fix them (C2). Clutter (rooms, 24 % on clutter) is untouched, as
  expected.

**Verdict:** G1's direction holds (office_ring ≤ 3 %; hub halved but not ≤ 3 %). Hub needs C2.

## Q2: do walls as landmarks (C2) improve the trajectory?

A stand-in for C2:
- one rigid correction per stretch;
- the merged walls (2 or more witnesses) as line landmarks (normal angle, distance), estimated jointly with the
  corrections;
- residuals from points sampled along each stretch's own copy (2 cm σ, Huber), plus a prior tying consecutive stretches'
  corrections (2 cm and 0.3°, or 5 cm and 0.5°).

| world | SLAM | with wall landmarks (2 cm / 0.3°) | (5 cm / 0.5°) |
|---|---|---|---|
| hub | 6.21 cm | **4.45 cm (−28 %)** | 4.51 cm |
| office_ring | 5.57 cm | **4.35 cm (−22 %)** | 4.51 cm |
| corridor | 15.77 cm | 14.64 cm (−7 %) | 14.52 cm |
| rooms | 0.32 cm | 0.30 cm | 0.30 cm |

- The trajectory improves on every world, and G2's threshold (≥ 20 %) is met on hub and office_ring. This contrasts with
  the GPU batch refinement against the point map, which made every run worse
  ([gpu_batch_refine.md](gpu_batch_refine.md)). There, a scan was pulled in all directions by a self-made map. Here, a
  wall constrains only across itself, and several witnesses from different times act like loop closures.
- The walls re-extracted from the corrected trajectory are worse on hub (coverage 44 %). This is an artefact of the
  stand-in: a rigid correction per stretch makes the trajectory jump at stretch boundaries, which smears the map. The
  real C2 corrects every keyframe in the pose graph.
- The corridor gains little: walls cannot see along the corridor, as expected.

## Q3: why we can extract arcs, and why others do not

The hub's round wall (radius 4 m, four arcs between doorways) at the **true** poses:

| | what it sees | accuracy |
|---|---|---|
| one scan (what per-scan extractors see) | a run of 101 beams median, spanning 55° median (p10 27°, p90 144°) | circle fit: centre error **3.9 cm** median, **18.3 cm** p90; radius 3.0 / 16.9 cm |
| lines only (infinite lines or polylines) | — | 32 segments per circle to stay within 2 cm (45 within 1 cm) |
| ours: the accumulated map's gradient field | hundreds of scans per arc, every visible angle | centre error 0.06–2.1 cm, radius 0.05–2.0 cm (four arcs, one shared circle) |

### How our extraction gets line and arc parameters

1. **The map, not the scan.** The density field accumulates every scan's hits, so a wall is a ridge observed from many
   viewpoints. Noise averages out (ridge noise 0.4–1 mm in sim, about 1 cm on mit-csail), and an arc is seen over its
   whole visible span, not the 30–60° one scan sees.
2. **Oriented sub-cell samples.** The ridge points come from non-maximum suppression across the Hessian's normal, with a
   sub-cell (parabola) refinement. Each sample is a wall-centre position plus a normal: the right input for model
   selection, and for normal-guided voting (the circle Hough, P2).
3. **Model comparison, not thresholds.** Each chain is fitted as a line, a corner and an arc. The tolerances scale with
   the map's measured noise, and an arc must explain the points clearly better than one line or two lines meeting at a
   corner.
4. **Circles completed across gaps.** Arcs that lie on one circle are grouped and refitted together (the hub's four
   arcs, cut by doorways, share one circle), so the span used for the fit is the circle's, not one arc's.
5. **Measured against exact plans.** The simulator gives arcs with known centre and radius. Without that, an arc
   extractor cannot be tuned or credited, and no public benchmark has curved walls.

### Why existing work does not, or cannot

- **Per-scan extractors** (split-and-merge, Hough, RANSAC; Nguyen et al. 2007; 2DLIW-SLAM's lines) fit one scan.
  Q3 shows that even at exact poses in a clean simulation, one scan's arc is off by 4 cm (median) to 18 cm (p90). On
  real data the runs are shorter still (mit-csail: 0.2–0.7 m pieces). Lines are well conditioned per scan and enough for
  odometry, so these systems keep lines.
- **Line-landmark SLAM** (SoMaSLAM: infinite lines (ρ, θ) plus a soft Manhattan prior) cannot represent a curve: a
  polyline needs 32–45 segments for one round wall, each a weak landmark seen over a few degrees. The Manhattan prior
  actively pulls them square.
- **Plane and room models** (S-Graphs; "When to Trust the BIM": "planar vertical walls only", in its stated limitations)
  are planar by design.
- **Learned rasters and floor plans** (GAN-SLAM, Daher et al., RoomFormer, HEAT) output images or polygons, not
  parameters. Their training data is mostly rectilinear (HouseExpo is axis-aligned), and GAN-SLAM reports round
  buildings mapped as square.
- **Structure as a prior** (Graph-Loc, ERPoT: polygons; Boniardi: CAD) is given, not built; a curve becomes polygon
  vertices.

**Limits of ours (to fix in P2):** on real sparse data a curved wall's ridge breaks into short chains, each failing the
arc test alone (mit-csail's round room: no arc). Global, normal-guided voting plus verification across gaps is needed.
Accumulation also means arcs appear only once a submap has seen enough, which fits C1's per-submap extraction.

## Q4: is the extracted CAD map usable as a map? (localization and loop closure on another run)

Extracting lines and arcs is only the first step: a map has to work for localization and loop closure, on scans it was
not built from. The setup:

- **Maps,** all from run A (our SLAM's trajectory) and in A's frame:
  - the true plan (upper bound);
  - the CAD map extracted from the whole map (today's `walls.py`);
  - the CAD map merged per stretch (C1);
  - the point map (occupied 2 cm cells).
- **Test run:** a different run B. In simulation, a new seed, slower speed, 3 % dropouts and 1 % outliers. For
  OpenLORIS, cafe1-2 against cafe1-1's map; both ground truths share a frame.
- **Tests on B:**
  - relocalization without a prior: 50 random scans, brute force on the GPU, success within 30 cm and 3°;
  - loop closure: the predicted pose off by about 1 m and 8°, a ±2.5 m / ±15° window, success within 15 cm and 2°;
  - tracking the whole run with its odometry: Gauss–Newton against the map with the odometry prediction as a prior
    (5 cm, 1°); "lost" when fewer than 30 % of points fit. Errors are taken in A's frame against B's truth.

| world | map | reloc. (no prior) | loop closure | tracking median / p95 | lost |
|---|---|---|---|---|---|
| rooms | true plan | 98 % | — | 2.8 / 4.8 cm | 0 % |
| | CAD whole map | 100 % | 92 % | 2.8 / 4.9 cm | 0 % |
| | CAD merged (C1) | 100 % | 92 % | 2.8 / 4.7 cm | 0 % |
| | point map | 100 % | 92 % | 2.3 / 4.9 cm | 0 % |
| office_ring | true plan | 32 % | 76 % | 3.2 / 10.9 cm | 0 % |
| | **CAD whole map** | 22 % | 58 % | **257 / 2131 cm** | **19.6 %** |
| | **CAD merged (C1)** | 20 % | 58 % | **4.4 / 9.8 cm** | 0 % |
| | point map | 30 % | 76 % | 5.4 / 17.0 cm | 0 % |
| hub | true plan | 12 % | 66 % | 2.9 / 7.4 cm | 0 % |
| | **CAD whole map** | 10 % | 66 % | **1041 / 1638 cm** | **44.2 %** |
| | **CAD merged (C1)** | 2 % | 64 % | **4.0 / 14.8 cm** | 0 % |
| | point map | 14 % | 70 % | 5.6 / 17.4 cm | 0 % |

(Tracking from relocalization on B's first scan where that succeeded, otherwise from the truth.)

**Real data: OpenLORIS, cafe1-1's map localizing cafe1-2** (a cluttered café: tables, chairs, people; no true plan):

| map | reloc. (no prior) | loop closure | tracking median / p95 | lost | inliers |
|---|---|---|---|---|---|
| CAD whole map (56 lines, 2 arcs) | 82 % | 90 % | 5.2 / 33.3 cm | 14.8 % | 51 % |
| CAD merged (C1) (80 lines, 2 arcs) | **92 %** | 90 % | **5.1** / 31.2 cm | 12.3 % | 55 % |
| point map (394 k points) | 82 % | 92 % | 6.1 / **25.3** cm | **0 %** | 80 % |

- **The raw extraction is not a map.** Against today's whole-map CAD, tracking is lost (20–44 % of scans) and drifts by
  metres on hub and office_ring: misplaced and duplicated walls pull the scans the wrong way.
- **The verified (merged) CAD map is.** It tracks a different run better than the point map (median 4.0–4.4 against
  5.4–5.6 cm, p95 9.8–14.8 against 17.0–17.4 cm) and close to the true plan. It is also tens of primitives against half
  a million points.
- **A wall map needs the odometry along its weak direction.** Without the prior, tracking failed even on the true plan
  in office_ring: walls cannot fix a position along a corridor, and the point map survived only on clutter and door
  frames. A CAD localizer therefore needs degeneracy-aware fusion, the same as the front end (`--degen-remap`).
- **Real clutter is the CAD map's limit.** In the café, half of each scan hits furniture and people that the CAD map
  (rightly) leaves out. Tracking keeps a better median (5.1 against 6.1 cm) and relocalizes more often (92 against
  82 %), but 12 % of scans fall below the 30 % inlier test and coast on odometry, and the p95 is worse (31 against
  25 cm). The fused design answers this, and so does an inlier test relative to the structural share of a scan.
- **Loop closure is the CAD map's weak side:** 58–64 % against 70–76 % for the point map in the repetitive worlds.
  Without clutter, identical offices look alike. Relocalization without any prior fails everywhere in those worlds
  (2–32 %, all maps; four-fold symmetry and repeated rooms). Loop closure should therefore keep the point map, or
  points and primitives together (the fused design), and use the CAD map for verification and refinement.

## Q6: the common "raster envelope" recipe against our extraction

The recipe often suggested for 2-D lidar to CAD:
1. occupancy grid (5 cm, cells hit twice);
2. morphological closing;
3. the outline of the occupied area;
4. Douglas–Peucker (5 cm);
5. optionally Manhattan snapping (walls within 10° turned onto the axes).

It is scored against the true plan like ours (`scripts/bench/q6_envelope_vs_field.py`).

| world, poses | method | segments | coverage | precision | spurious | offset | arcs |
|---|---|---|---|---|---|---|---|
| rooms, true | envelope / + snap | 120 | 92.5 % | 58.8 / 63.4 % | 28.7 / 23.9 % | 3.6 cm | — |
| | **ours** | 38 | 88.4 % | **75.7 %** | **0 %** | **1.4 cm** | — |
| office_ring, true | envelope / + snap | 106 | 56.9 % | 41.0 / 44.9 % | 57.5 / 53.5 % | 3.2 cm | — |
| | **ours** | 29 | **87.1 %** | **98.3 %** | **0 %** | **1.3 cm** | — |
| hub, true | envelope / + snap | 81 | 91.2 % | 60.1 / 64.3 % | 39.9 / 35.7 % | 3.7 cm | 0 |
| | **ours** | 20 | **98.9 %** | **100 %** | **0 %** | **1.3 cm** | **4** |
| hub, SLAM | envelope / + snap | 138 | 52.6 % | 29.0 / 30.8 % | 71.0 / 69.2 % | 3.0 cm | 0 |
| | **ours** | 32 | **73.4 %** | **62.8 %** | **37.2 %** | **2.7 cm** | **4** |

- **An outline is not a wall.** Every wall gives two boundary lines, its two faces, half a thickness plus a cell away
  from the centre. Hence three to four times the segments, a 3–4 cm offset, and 40–60 % precision even at the true
  poses. Our ridge is the wall's centre, to sub-cell accuracy (1.3 cm).
- **No curves.** Douglas–Peucker turns the round hub into a polyline (0 arcs); Manhattan snapping gains only 3–4 points
  and would break oblique or curved walls.
- **Closing seals what a drawing needs.** It is meant to close small gaps, but doors are openings in a CAD drawing, and
  closing also merges clutter into walls.
- **It is fast** (0.1–0.3 s against 1–2 s for a whole map), but speed was never the gap.
- **Useful pieces:** flood-filling the free space gives room polygons (gap 8), and DXF layers (outer walls,
  partitions, obstacles).

## Q7–Q8: free space as an image (a computer-vision view of the submap)

Each run as two images at 5 cm:
- **hits**: cells hit twice or more;
- **free**: cells that every beam crossed, up to 10 cm before its hit. A hit cell is never free, because grazing beams
  cross wall faces.

Dense ray casting (every scan and beam) takes 7–13 s per run in numpy. Sparse casting (every 3rd) leaves specks between
the rays that break every topological test. Scripts: `scripts/bench/q7_freespace_clutter.py`,
`scripts/bench/q8_freespace_rooms.py`.

**Q7, clutter as islands.** A non-free component is an island (an object) when it:
- does not touch the border;
- contains hits;
- is two-dimensional (wider than 20 cm; a thin enclosed line is a wall stub between two doors);
- is smaller than an area limit.

Extracted segments lying on islands are labelled clutter (SLAM poses):

| world | all segments: clutter / precision / coverage | islands < 2.5 m² | islands < 4 m² |
|---|---|---|---|
| rooms | 24.0 % / 76.0 % / 88.5 % | **12.5 % / 87.5 % / 88.5 %** | 7.6 % / 92.4 % / 88.5 % |
| office_ring | 1.2 % / 86.3 % / 77.1 % | **0 % / 87.4 % / 77.1 %** | 0 % / 86.4 % / **70.8 %** |
| hub, corridor | — | no islands, unchanged | no islands, unchanged |

At 2.5 m², clutter is halved in rooms with no coverage lost anywhere. At 4 m², rooms meets the plan's target (≤ 8 %),
but office_ring loses six points: a small closed block seen from all sides is an "island" too. A fixed size is a
stopgap; the discriminator should be whether the island lies **inside a room or between rooms** (below).

**Q8, rooms from the free space.** The free space is eroded by half a door width (doorways close), the pieces are
labelled, and they are grown back by watershed on the distance transform.
- Entered rooms come out right: office_ring's corridor ring is one region, and the office the robot drove into is
  another.
- Rooms seen only through a door become the shape of the view (fans), not the room.
- Wide doors merge rooms: the rooms world's three rooms come out as one region at 0.9 and 1.2 m door widths.

**Verdict on "free space as a CV problem".**
- **As a complement, yes.** Free space carries what points lack, the evidence of emptiness:
  - objects enclosed by it are clutter;
  - narrow passages in it are doors;
  - it tells which cells are inside a room;
  - hits inside space another pass saw through are ghosts (the back end already flags these, `gx`).
- **As a replacement, no.** Its boundary is a wall's face, not its centre (the outline problem of Q6), and its shape
  follows what was observed rather than the room.
- **The combination:** walls from the hit ridge (ours) give the boundaries. Their arrangement (cells between walls)
  gives candidate rooms. Free space labels each cell (observed inside, outside, unknown), the doors (free passage
  between cells), and the clutter (islands inside a cell). This is Fang et al.'s space partitioning, driven by our walls
  and our free space.
- **The learned version:** a small segmentation network on (hits, free, unknown) channels per submap, trained on
  simulator labels (wall, clutter, door, free), replacing the hand rules. The learned gate of
  [cad_learned.md](cad_learned.md), now with the input it needs.

## Q9: computer vision for the initial CAD, the points to refine it, and point labels

`scripts/cvcad.py`. Every point keeps a label; none is deleted.

1. **Images (5 cm):**
   - hits;
   - free space from dense ray casting (a hit cell is never free).
2. **Point labels:**
   - *transient*: hit cells later seen through clearly more often (free ≥ 3 and free > 2 × hits; people, moved
     objects); kept, not used for the CAD or for matching;
   - *clutter*: points on islands (Q7); kept;
   - *structure*: points within 5 cm of a refined primitive;
   - *other*: the rest, kept.
3. **Initial walls by CV:** a global Hough transform on the candidate pixels (hit, not transient, not island, next to
   free space). Peaks are taken one at a time; each peak's pixels are split into runs at gaps over 0.5 m (doors), and
   runs of 0.5 m or more are kept. Each peak connects fragments across gaps, which per-chain fitting cannot.
4. **Refinement with the points:** per wall, the usable points in a 10 cm band; a robust (Huber) total-least-squares
   fit; endpoints from the inliers' extent. Arcs from the gradient field on the usable points.

**Sims** (SLAM poses; against the true plan):

| world | precision today → CV + refine | coverage | spurious | labels: structure / transient / clutter |
|---|---|---|---|---|
| rooms | 76.0 → **86.1 %** | 88.5 → **91.0 %** | 0 → 0 % | 83 / 6 / 10 % |
| office_ring | 86.3 → **88.7 %** | 77.1 → **79.9 %** | 12.5 → **10.6 %** | 77 / 16 / 1 % |
| hub | 62.8 → **69.4 %** | 73.4 → **65.9 %** | 37.2 → **30.6 %** | 79 / 18 / 0 % |
| corridor | 83.4 → **90.9 %** | 88.3 → 86.4 % | 16.6 → **9.1 %** | 95 / 3 / 0 % |

**Real: OpenLORIS, cafe1-1's map localizing cafe1-2 (Q4):**

| map | reloc. | loop closure | tracking median / p95 | lost | ATE |
|---|---|---|---|---|---|
| point map | 82 % | 90 % | 6.1 / 25.3 cm | 0 % | 9.4 cm |
| fused, C1 merging | 82 % | 90 % | **4.9** / **22.4** cm | 0 % | **8.3** cm |
| CV CAD alone (47 lines, 1 arc) | 56 % | 78 % | 5.3 / 20.3 cm | 20.5 % | 9.6 cm |
| **CV fused, transient points left out** | **84 %** | **92 %** | 5.1 / 23.2 cm | 0.2 % | 8.5 cm |

Café point labels: structure 41 %, transient 19 %, clutter 3 %, other 36 % (furniture that is not enclosed).

**Real: mit-csail** (no plan; `scripts/bench/q9_cvcad_real.py`):

| | today | CV + refine |
|---|---|---|
| walls | 257 pieces, 410 m, median 0.80 m | 217 pieces, **485 m**, median **1.37 m** |
| longer than 2 m | 53 pieces, 240 m | **69 pieces, 316 m** |
| fit | — | rms 2.3 cm, thickness 7.6 cm |
| arcs | 0 | 2, both in the clutter rooms (false), the round room still missed |

Labels: structure 59 %, transient 18 %, clutter 9 %, other 14 %.

**What it shows.**
- **CV for the start and the points for the finish is better than local chains.** Precision rises on every sim, and
  spurious walls fall on the three that have them. On real data the walls are longer and more complete (316 against
  240 m of walls over 2 m). Fused with the points, it localizes the café as well as C1's fused map and relocalizes and
  closes loops best.
- **The transient label is too loose.** In the people-free sims, 6–18 % of points are "transient". These are wall faces
  seen through by another pass because of the residual warp; that is why hub loses coverage. On mit-csail, an inner
  room's walls are flagged (glass, or the same effect).
  - Needed: a per-pass rule. A hit later seen through by several independent passes is a moved object; a face seen
    through only at grazing angles or within the pose error is kept.
  - And the threshold relative to the pose uncertainty.
- **Arcs on real data remain open.** The Hough start covers lines only, and the arcs still come from the field
  extraction (P2's verification across gaps).
- **Runtime** is 6–24 s per run in numpy (dense ray casting plus Hough). Per submap this would be under a second.

## Q10: the same pipeline in C++ with OpenCV (`cpp_frontend/cad_cv.cc`)

`cad_cv <scans.bin> <trajectory.tum> <out> [--png]` (OpenCV 4.10, built when found). It writes:
- `<out>.json`: walls, label counts, timings;
- `<out>.labels`: one byte per point (0 other, 1 structure, 2 clutter, 3 transient);
- `<out>.pts`, and with `--png`, `<out>.png`.

How it works:
- Dense free-space ray casting with OpenMP. Free space stops **25 cm before each beam's own hit**, so grazing beams and
  the pose error no longer "see through" wall faces.
- Transient = seen through at least 3× as often as hit, and at least 5 times.
- Islands: `connectedComponentsWithStats` plus `minAreaRect`.
- Initial walls: `HoughLinesP`; gaps up to 0.5 m bridged, segments ≥ 0.5 m.
- Overlapping detections clustered; each refitted with `fitLine` (Huber) on its usable points, and split at doors.
- A final merge of collinear walls.

Sims (`scripts/bench/q10_cad_cv_sim.py`; SLAM poses):

| world | today (field): precision / coverage / spurious | Python CV (Q9) | **C++ cad_cv** | transient | time |
|---|---|---|---|---|---|
| rooms | 76.0 / 88.5 / 0 % | 86.1 / 91.0 / 0 % | 79.8 / **94.5** / 0.4 % | 0.6 % | 1.3 s |
| office_ring | 86.3 / 77.1 / 12.5 % | 88.7 / 79.9 / 10.6 % | **93.2 / 95.2 / 5.9 %** | 1.6 % | 2.8 s |
| hub | 62.8 / 73.4 / 37.2 % | 69.4 / 65.9 / 30.6 % | 63.3 / 67.2 / 36.7 % | 2.3 % | 3.2 s |
| corridor | 83.4 / 88.3 / 16.6 % | 90.9 / 86.4 / 9.1 % | 84.4 / 88.4 / 15.6 % | 2.0 % | 1.0 s |

- The margin fixes the transient label: 0.6–2.3 % in the people-free sims (Python: 3–18 %).
- office_ring: coverage 77 → 95 %, and spurious walls halved.
- rooms: highest coverage. Clutter is removed less than in Python (19.8 % on clutter): with the margin, fewer boxes are
  fully enclosed by free space.
- hub stays limited by the trajectory's residual warp (C2's job).
- Runtime: 1–3 s per whole run, against 6–24 s in Python.

**Real: OpenLORIS (cafe1-1's walls localizing cafe1-2, Q4):**

| map | reloc. | loop closure | tracking median / p95 | lost | ATE |
|---|---|---|---|---|---|
| point map | 82 % | 90 % | 6.1 / 25.3 cm | 0 % | 9.4 cm |
| Python CV CAD alone | 56 % | 78 % | 5.3 / 20.3 cm | 20.5 % | 9.6 cm |
| **C++ CAD alone** (140 walls, 211 m) | 82 % | **92 %** | 5.6 / **20.3** cm | **0.3 %** | **8.1 cm** |
| C++ fused, transient points left out | 84 % | 90 % | 6.0 / 24.3 cm | 0 % | 9.5 cm |

Café labels: structure 67 %, transient 11 % (people), clutter 3 %, other 19 %.

**The CAD map alone now works as a map on real data.** It loses almost no scans (Python: 20 %), and it has the best p95
and ATE of all maps tried. Fusing it with the points no longer helps here: the café's other points (furniture) add
noise.

**Real: mit-csail.**
- 420 walls, 805 m (median 1.29 m; 101 walls over 2 m, 433 m); labels: structure 71 %, clutter 9 %, transient 8 %.
- 0.8 s for the whole run.
- The extra length against Python (485 m) comes from both faces of thick walls (seen from both sides, more than 5 cm
  apart) and from furniture edges.

**Next:**
- Pair parallel faces into one wall with a thickness.
- Arcs in C++ (`HoughCircles` or the normal-guided vote, with verification across gaps).
- A library entry point per submap, so the SLAM back end can call it (plan A3).

## Q11: arcs, gap merging, endpoint snapping, final refinement on the points (cad_cv)

What was added to `cpp_frontend/cad_cv.cc`:

- **Arcs (found before lines, so lines do not chop them into chords).**
  - A normal-guided circle vote; normals come from the Hessian of the blurred hit image.
  - Each candidate is refitted to the points (algebraic fit, then geometric Huber).
  - Each run along the circle must be long enough (0.5 m) and curved enough to tell (sagitta ≥ 5 cm). One line and a
    corner (two lines) must each fit it clearly worse.
  - Duplicates (support already used) are dropped.
  - Before the corner test, office_ring had 10 false circles and hub 30; after it, 2 and 2.
- **Short pieces merged across gaps that are not free** (occlusions); a free gap is a door and stays open.
- **Final refinement on the point cloud:** every wall and arc refitted robustly to the nearby structure points, with
  extents taken from the points.
- **Endpoint snapping** to the intersection with another wall's line within 0.35 m (L corners, T junctions).
- **Thick-wall pairing** (two faces → one centreline with a thickness) was tried and is **off** (`--thick`). The laser
  sees faces: on the café, localization against centrelines was worse (fused p95 24 → 33 cm).

Sims (SLAM poses):

| world | precision / coverage / spurious | arcs | wall ends meeting another wall (plan) | time |
|---|---|---|---|---|
| rooms | 80.0 / 93.1 / 0.1 % | 0 (none true) | 66 % (64 %) | 8 s |
| office_ring | 92.0 / 93.7 / 7.2 % | 2 false | 31 % (43 %) | 11 s |
| hub | 60.6 / 63.0 / 39.4 % | 4 true arcs of one circle: centre 0.84 cm, radius **0.08 cm**; plus one false circle | 50 % (80 %) | 16 s |
| corridor | 84.6 / 87.0 / 15.4 % | 0 | 89 % (100 %) | 4 s |

The arc vote dominates the time (Hough and arcs: 3–12 s per whole run). Per submap it is much smaller.

**Real:**
- **mit-csail.** The round room's wall is found: radius 5.75 m, 72°, 7.2 m long, rms 2.3 cm. Two more arcs follow
  curved boundaries (a lower-left room, and a rounded corner, r 0.87 m); they cannot be checked without a plan. 420
  walls, 715 m; 512 ends snapped; 4.9 s.
- **OpenLORIS (cafe1-1's walls localizing cafe1-2):** CAD alone gives relocalization 80 %, **loop closure 94 % (the best
  of all maps)**, tracking 5.5 / 20.6 cm, 1.2 % lost, ATE 8.3 cm. Fused with the points it is worse here (6.3 / 25.6 cm):
  the café's unexplained furniture points add noise.

**Open:**
- Hub's precision is limited by the trajectory (C2).
- Wall ends in office_ring and hub connect less often than in the plan: corners where one wall is missing cannot snap.
- The arc vote should be faster (a coarser accumulator, or votes only from pixels the lines do not explain).
- Fusion needs a better rule than "everything else from the points" (for example: only clutter and structure points,
  not "other").

## Q12: lines first (arcs opt-in), per-stretch extraction, islands from object outlines

Changes to `cad_cv`:
- **Arcs are opt-in** (`--arcs`). Circles are one narrow model; general curves need another (later).
- **`--chunk L`:** walls extracted per stretch of L m of path, then associated and refitted together (witnesses
  counted).
- **Islands** are filled object outlines (faces plus the unseen inside) ringed by free space. They are found with
  `findContours(RETR_CCOMP)`; an object inside the free space is itself inside a hole, which `RETR_EXTERNAL` misses.
  Islands use a second free image that stops 10 cm before each hit; the transient test keeps 25 cm.

**At the true poses the line extractor is near its ceiling.** office_ring 98.3 / 97.4 / 0.7 %, hub 99.2 / 96.7 / 0.8 %,
corridor 100 / 98.2 / 0 % (precision / coverage / spurious). The remaining errors at the SLAM poses come from the
trajectory.

SLAM poses (precision / coverage / spurious; wall ends meeting another wall, with the plan's value):

| world | whole map | per stretch (`--chunk 15`) |
|---|---|---|
| rooms | 80.0 / 93.1 / 0.1 %; ends 66 % (64) | 80.5 / **95.7** / 0.1 %; 66 % |
| office_ring | 90.3 / 93.2 / 8.9 %; 33 % (43) | **92.4** / 92.9 / **6.6 %**; 35 % |
| hub | 61.6 / 65.3 / 38.4 %; 77 % (80) | 63.4 / 60.1 / 36.6 %; 95 % |
| corridor | 84.6 / 87.0 / 15.4 %; 89 % (100) | **89.1** / 88.1 / **10.9 %**; 88 % |

- Per stretch helps where the warp is moderate (office_ring, corridor). Averaging misplaced copies cannot remove the warp
  itself (hub): that is C2's job.
- **Clutter is a 2-D ambiguity, not a bug.** rooms' larger boxes have outlines of 3–8 m². A 2 m × 2 m box and a small
  closed room look the same to a 2-D scan (raising the limit to 4 m² cost office_ring six points of coverage in Q7). The
  default stays 2.5 m² (`--island-area`). The rest is for the learned classifier, or for semantics.

**Real.**
- **OpenLORIS (cafe1-1's walls localizing cafe1-2):** the lines-only CAD map is now the best map on every tracking
  measure.

  | map | reloc. | loop closure | tracking median / p95 | lost | ATE |
  |---|---|---|---|---|---|
  | point map | 82 % | 90 % | 6.1 / 25.3 cm | 0 % | 9.4 cm |
  | **lines-only CAD, whole map** | 82 % | **96 %** | **5.2 / 17.9 cm** | 1.3 % | **7.6 cm** |
  | lines-only CAD, per stretch | 82 % | **98 %** | 5.4 / 20.7 cm | 1.7 % | 8.3 cm |

- **mit-csail:**
  - whole map: 431 walls, 747 m, 526 ends snapped, 1.0 s;
  - per stretch: 373 walls, 668 m, 108 walls seen by at least 2 stretches, 1.8 s.

## Q13: CAD knowledge as constraints (parallel, perpendicular, collinear "virtual lines", gaps)

`cad_cv` now applies constraints after the point refinement and before endpoint snapping, only where a relation already
nearly holds, as a CAD snap does (`--no-constraints` turns them off; `--c-ang 2`, `--c-off 0.05`):

1. **Parallel:** directions within 2° share one exact direction (length-weighted clusters).
2. **Perpendicular:** direction clusters within 2° of 90° apart are made exactly perpendicular.
3. **Collinear "virtual lines":** walls on one direction whose offsets agree within 5 cm share one infinite line,
   however far apart. A corridor wall split by doors becomes one line with gaps. Each wall's offset is refitted to its
   own points with the direction fixed, then the group shares the weighted offset.
4. **Gaps on a virtual line are classified:**
   - door: seen through, up to 2.5 m;
   - opening: seen through, wider (junctions, open sides);
   - occluded: never seen;
   - blocked: hits that are not the wall.
5. **Coincident corners:** endpoint snapping runs on the constrained lines.

The JSON lists the directions, the perpendicular pairs, and each virtual line with its walls and gaps.

**Sims** (`scripts/bench/q10_cad_cv_sim.py`; precision / coverage / spurious):

| world | true poses, off → on | SLAM poses, off → on |
|---|---|---|
| rooms | 79.9 / 92.3 / 0.1 → identical | 80.0 / 93.1 / 0.1 → identical |
| office_ring | 98.4 / 91.0 / 0.6 → identical | 90.3 / 93.2 / 8.9 → **92.1 / 94.5 / 7.1** |
| hub | 99.2 / 96.7 / 0.8 → identical | 61.6 / 65.3 / 38.4 → **68.3 / 69.5 / 31.7** |
| corridor | 100 / 98.2 / 0 → identical | 84.6 / 87.0 / 15.4 → 84.5 / 87.0 / 15.5 |

- **The constraints never distort:** at the true poses nothing changes.
- **They pull warped walls back where the relations are strong:** hub +6.7 points of precision, office_ring +1.8.

**Doors against the plans** (`scripts/bench/q13_doors.py`; true poses):

| world | doorways in the plan | found | false |
|---|---|---|---|
| rooms | 3 | 3 | 0 |
| hub | 4 | 4 | 0 |
| corridor | 3 | 3 | 0 |
| office_ring | 15 | 6 | 0 |

office_ring's other doors are in short office walls that form no virtual line.

**Real data.**
- **Café (cafe1-1's walls localizing cafe1-2):** neutral to positive. Loop closure 96 → 98 %; tracking 5.2 / 17.9 →
  5.3 / 17.9 cm; ATE 7.6 → 7.8 cm.
- **Virtual lines and gaps on the seven real runs** (figures in [cad_vs_points.md](cad_vs_points.md): doors green,
  openings light green, occluded grey, blocked orange):
  - mit-csail: 28 lines, 11 doors, 6 openings;
  - intel: 35 lines, 5 doors, 9 openings;
  - aces: 30 lines, 9 doors, 21 openings;
  - mit-killian: 110 lines, 76 doors, 47 openings;
  - fr079: 27 lines, 7 doors, 8 openings;
  - the café: 8 and 2 lines.
- Real maps have many small direction clusters (40–59), from short and oblique pieces. Constraints act only within
  2°, so they stay safe; a "dominant directions only" mode is an option.

## Q14: corner points left out of wall fits, and Pottmann's d_μ for collinear groups

From the two CAD papers ([papers/innovation.md](papers/innovation.md)). Both are now defaults in `cad_cv`.

- **Corner exclusion** (`--no-corner-excl` turns it off). Points within 10 cm of another, non-parallel wall's line
  belong to both walls (as at Sørensen et al.'s plane intersections). They are left out of each wall's **fit**
  (direction, offset), but still count for its **extent**. A first version also took extents from the reduced points:
  walls stopped short of their corners, wall ends connected less often (corridor 88 → 75 %) and hub's doors became
  "openings". The quick test caught it.
- **d_μ** (`--collinear offset` is the old rule). Two walls join a virtual line if their original lines (before the
  parallel snap) stay within 5 cm RMS over the walls' combined extent. A small angle difference counts more on long
  walls.

**Quick test, sims** (offset in cm; precision / coverage unchanged unless noted):

| world | true poses: offset (baseline → both) | SLAM poses |
|---|---|---|
| rooms | 0.88 → 0.87 | 1.24 → 1.22 |
| office_ring | 1.22 → 1.28 | 2.19 → 2.21; virtual lines 8 → 6 |
| hub | 1.02 → 0.97 | **coverage 69.5 → 72.4 %, offset 2.79 → 2.28** |
| corridor | 1.34 → 1.26 | 1.43 → 1.46 |

Wall-end connectivity and doors are unchanged everywhere (doors: rooms 3/3, hub 4/4, corridor 3/3, office_ring 6/15,
none false).

**Quick test, real (café, cafe1-1's walls localizing cafe1-2):**

| config | lost | median / p95 | ATE | loop closure |
|---|---|---|---|---|
| baseline | 1.2 % | 5.3 / 17.9 cm | 7.8 cm | 98 % |
| corner exclusion | 0.8 % | 5.0 / 19.0 cm | 7.5 cm | 98 % |
| **both (default)** | **0.6 %** | **5.0** / 18.6 cm | **7.4 cm** | 98 % |

**Long test (seven real runs, the figures in [cad_vs_points.md](cad_vs_points.md) regenerated).** d_μ is stricter on
large, slightly warped buildings: fewer far-apart walls are joined, so there are fewer long "openings":
- aces: virtual lines 30 → 22, openings 21 → 5;
- intel: 35 → 25, openings 9 → 2;
- mit-csail: 28 → 22.

The corner test looked at every wall for every point, so mit-killian (1,331 walls) took 34 s. A 1 m spatial index of
walls brings it back to 6 s, with identical output on mit-killian and one virtual line different on mit-csail.

## What changes in the plan

- **C1: extraction per submap, then merge.** Q1 shows this, not a better whole-map extractor, is the way to clean the map.
- **G1 and G2 look reachable.** office_ring meets G1 already. Hub needs C2, and the C2 stand-in meets G2's 20 % on hub
  and office_ring.
- **Verification against real scans is part of every milestone.** M3 and M4 now also require that the CAD map
  localizes a different run (no lost scans; median at most the point map's) and closes loops at least as well as the
  point map when fused with it (Q4).
- **Arcs are a real capability gap.** The "why others cannot" argument now rests on measurements (Q3), not citation
  only.
