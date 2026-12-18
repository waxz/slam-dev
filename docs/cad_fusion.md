# CAD mapping: design (version 2, December 2026)

A 2-D lidar SLAM that builds a line-and-arc floor plan online, verifies it against itself and against the scans, and
uses it, fused with the point map, for tracking, loop verification and the pose graph. Version 1 of this design
proposed the same two maps. Version 2 is rebuilt on the measurements in [quick_tests.md](quick_tests.md) (Q1–Q6) and
[cad_gaps.md](cad_gaps.md). The plan is [plan_cad_paper.md](plan_cad_paper.md); related work is in
[papers/innovation.md](papers/innovation.md).

## What the measurements decided

| finding | evidence | design consequence |
|---|---|---|
| Extracting from the whole map smears walls through the residual warp | Q1: whole map spurious 12–37 %; per 15 m stretch, merged: 2.3 % (office_ring), 19 % (hub) | **extract per submap, merge across submaps** |
| Raw extraction is not a map | Q4: tracking against it loses 20–44 % of scans, metres off | **a primitive is used only after verification** |
| Verified CAD alone fails in clutter and at loop closure | Q4: café 12 % lost; loop closure 58–64 % against the point map's 70–76 % | **the fused map is the matcher's map; loop detection stays on points** |
| The fused map beats both | fused: 0 % lost everywhere; sim median 4.2–4.4 cm, p95 11.8–12.6 cm (point map 5.4–5.6 / 17.0–17.4); café 4.9 / 22 cm (point map 6.1 / 25); loop closure 72–74 % | fused residuals in the front end, in loop verification and in a localization mode |
| Walls cannot see along themselves | Q4: without the odometry prior, tracking fails even on the true plan | the degeneracy prior (`--degen-remap`) in every CAD-based estimate |
| Walls from many submaps pull poses together | Q2: hub −28 %, office_ring −22 % | landmarks in the pose graph (stage C), only from verified primitives |
| Copies' disagreement tracks the pose error | Q1: Spearman 0.44–0.66 | a consistency map; disagreements trigger targeted loop searches |
| Arcs need the accumulated map | Q3: one scan's arc 3.9 cm median / 18 cm p90 at the true poses; map level 0.06–2.1 cm | arcs from submaps (accumulated), verified globally across gaps |
| Outlines are not walls | Q6: raster envelope precision 41–60 %, offset 3.2–3.7 cm, no arcs; ours 76–100 %, 1.3 cm | keep the gradient-field ridge (wall centres); take room polygons from free space, not outlines |
| CV for the start, points for the finish | Q9: precision up on every sim (rooms 76 → 86 %, corridor 83 → 91 %); mit-csail walls over 2 m 240 → 316 m; café, fused with transient points left out: relocalization 84 %, loop closure 92 % (best) | initial walls from images, refined by points; points labelled, never deleted |
| Free space is evidence points lack | Q7: islands (enclosed, hit, 2-D, < 2.5 m²) halve rooms' clutter (24 → 12.5 %) with no coverage lost; Q8: free-space regions follow the view, not the room | free space labels clutter, rooms and doors; walls stay from the hit ridge |
| Speed is not the issue | extraction about 0.1 s per submap on the CPU | no GPU in the pipeline; GPU only for multi-scan relocalization |

## Data flow

```
scan ─► FRONT END: matched against the FUSED local map
           point within 10 cm of a VERIFIED primitive  → point-to-line / point-to-arc residual
           any other point (clutter, unexplained)       → the point map's residual (each point once)
           + odometry prior along the weak direction (corridors)
   │
keyframe ─► point layer (as today)
   │
submap closes ─► SUBMAP CAD (worker thread, under 1 s):
                   images: hits + free space (dense ray casting) → POINT LABELS, nothing deleted:
                     structure (fits a primitive) · clutter (islands) · transient (seen through later: people,
                     moved objects; not matched against) · other
                   INITIAL walls by CV (global Hough on structure candidates, runs split at doors; Q9) and arcs from
                   the gradient field → REFINED by the structure points (robust TLS / circle fit, endpoints from the
                   inliers) → exact segmentation and model comparison where pieces meet
                   → clutter labels from the FREE-SPACE IMAGE (Q7): a hit, two-dimensional object enclosed by
                     free space is clutter (stays in the points); later: islands inside a room cell, and a small
                     segmentation network on (hits, free, unknown)
                   primitives stored in the SUBMAP's frame, with support, thickness, pose version
   │
GLOBAL CAD (incremental, on each closed submap and after each optimisation):
   association across submaps (angle, offset within joint thickness, overlap) → global primitives with WITNESSES
   ├─ ≥ 3 agreeing witnesses, supported       → VERIFIED   (used by the matcher and as landmarks)
   ├─ 1–2 witnesses, or along a degenerate dir → UNVERIFIED (drawn, not used)
   ├─ witnesses disagree beyond thickness      → CONFLICT   → attribution: trajectory error (a submap offset)
   │                                                           → targeted loop search between those submaps;
   │                                                           scene change → split and date; clutter → demote
   └─ arcs: global circle candidates (normal-guided vote) verified across gaps (several runs together)
   │
BACK END:
   ├─ loop DETECTION   on the point map (radius / overlap / place / BnB), plus CONFLICT triggers
   ├─ loop VERIFICATION and refinement on the fused map
   └─ STAGE C          verified primitives as landmarks: keyframes observe them (point-to-line / point-to-arc,
                       information only across a wall), robust kernel; re-verified when the graph moves
   │
DRAWING (on demand): junctions snapped (two walls → one corner); the walls' ARRANGEMENT (cells between walls) gives
   candidate rooms, and the free space labels each cell (inside / outside / unknown), the doors (free passage between
   cells) and the clutter (islands inside a cell) (Q8: free space alone follows the view, not the room);
   DXF / SVG with layers (outer walls, partitions, arcs, doors, clutter, unverified)
```

## CAD knowledge (constraints, Q13)

The drawing is a set of primitives plus their relations, as in a CAD tool. Relations are applied only where they already
nearly hold:
- parallel (within 2°);
- perpendicular (within 2° of 90°);
- collinear virtual lines (offsets within 5 cm, any distance apart): a corridor wall split by doors is one line with
  gaps;
- gaps classified as door, opening, occluded or blocked;
- coincident corners.

At the true poses they change nothing. At the SLAM poses they pull warped walls back (hub precision +6.7 points). The
doors they find match the plans with no false doors. Later these relations become soft factors in the graph (stage C):
a virtual line is one landmark seen through many doors.

## Rules

1. **Local extraction, global merging.** A primitive is fitted in its submap's frame at a known pose version. When the
   graph moves a submap, its primitives move with it; when keyframes move inside it, it is refitted.
2. **Verified before used.** Only primitives with agreeing witnesses and point support enter the matcher or the graph.
   Everything else is drawn (and flagged), never matched against.
3. **The points stay the authority.** Each point gets one residual: the primitive's if it lies within 10 cm of a
   verified primitive, the point map's otherwise. A primitive its points stop supporting is demoted.
4. **Information only where it exists.** A wall constrains only across itself; along a corridor the odometry decides.
5. **Disagreement is a signal, not noise.** A conflict is attributed (trajectory, change, clutter) or left unverified;
   never averaged away.
6. **Every stage is checked by using the map** (the Q4 protocol): localize a different run, close loops, with the
   point map as the reference.

## Switches

| `--cad` | what runs | effect on SLAM |
|---|---|---|
| `off` (default) | nothing | output unchanged |
| `viz` | submap CAD and global CAD on a worker; `cad` events to the viewers; consistency map | none (identical output) |
| `fuse` | + fused residuals in the front end and in loop verification | tracking, loop acceptance |
| `full` | + verified primitives as landmarks (stage C); conflict-triggered loop searches | the whole map |

A localization mode (`--localize map.cad`) loads a saved fused map (points plus verified primitives) and tracks with
the odometry prior.

## Interfaces

- A **map layer** gives a point's residual and Jacobian: the point layer and the CAD layer, and the fused layer that
  picks per point. The same interface as the matchers (`cpp_frontend/matchers.hpp`).
- A **submap extractor** turns a submap's points into primitives (`walls.py`'s field mode now, ported to C++ for
  `fuse` and `full`).
- An **associator** handles global primitives, witnesses, verdicts and versions.
- A **drawing exporter** writes junctions, doors, rooms and layers.

Python first, as a sidecar on the event stream for `viz`. C++ for `fuse` and `full`, where the matcher and the graph
need the primitives in-process.

## Not in the design (measured or decided)

- Raster or GAN restoration (Daher et al., GAN-SLAM, TT-OGM): no parameters, invents walls, never checked by
  localization ([cad_learned.md](cad_learned.md)).
- GPU batch refinement and GPU loop search as corrections: they made runs worse ([gpu_batch_refine.md](gpu_batch_refine.md),
  [gpu_loop_search.md](gpu_loop_search.md)).
- Evolutionary fitting of primitive parameters: least squares is exact and faster ([cad_optimizers.md](cad_optimizers.md)).
- Raster envelopes (closing, outline, Douglas–Peucker, Manhattan snap): two faces per wall, no arcs (Q6).
- CAD-only loop detection: weaker than points in repetitive buildings (Q4).
- Per-scan segments as map primitives: a single scan cannot fit arcs (Q3). Per-scan segments may still serve as a cheap
  association cue.

## Real-data notes (mit-csail, café)

- Extraction finds most walls (mit-csail: 257 segments, 410 m), but on sparse data a curved wall's ridge breaks into
  0.2–0.7 m chains that fail the arc test one by one. A normal-guided circle vote finds the round room's wall and also
  clutter circles, so verification across gaps is the work (`scripts/bench/gpu_circle_hough.py`).
- Short pieces (median 0.8 m) are real: clutter, door frames, furniture. Classify them; do not merge them (merging to a
  fixed point: 257 → 248).
- In a café, half of a scan is clutter and people. That is why the fused map, not CAD alone, is the matcher's map.
