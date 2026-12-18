# Fusing the point map and the CAD map (design)

Two maps from the same scans at the same keyframe poses: the **point map** (complete: walls, clutter, people; what the
front end matches today) and the **CAD map** (structure only: lines and arcs; compact and exact, a floor plan). Both are
used in the front end and the back end, each stage switchable. Related work: [papers/cad_mapping_review.md](papers/cad_mapping_review.md).

## Data flow

```
scan ──► [classify: structure / clutter]  (optional: a 1-D per-beam network trained on simulator labels)
   │
   ├──► FRONT END: the scan matched against the FUSED local map
   │       a point associated with a reliable primitive  → point-to-line / point-to-arc residual
   │       any other point (clutter, unknown, weak primitive)  → GICP / point-to-line on the point map
   │       (each point one residual: nothing counted twice)
   ▼
keyframe ──► point layer: its points inserted (as today)
         └─► CAD layer:   the scan's own segments (split-and-fit on the ordered beams) associated with the local
                          primitives → incremental update; unmatched segments seen for N keyframes → new primitives
   │
submap closes ──► consolidation: the gradient-field extraction (scripts/walls.py) checks and refits the submap's
                  primitives; points they do not explain = the clutter layer
   │
BACK END ──► submap nodes + primitives (local, in the submap frame)
   ├─ loop candidates: radius / overlap / place  +  CAD (a layout of corners and walls; a wall duplicated across
   │                   submaps: two copies of one wall that disagree)
   ├─ verification:    branch and bound on the point map (robust), refined by primitive-to-primitive alignment
   │                   (exact; parallel walls constrain only across them)
   └─ stage C:         primitives as landmarks: keyframes observe them, associations across submaps merge them
                       (a loop closure), soft structural priors (SoMaSLAM's rules), corridor boundaries (DeCOD)
```

## Consistency rules

1. **Same poses, same version.** Primitives live in their submap's frame, fitted at a known pose version: when the graph
   moves a submap they move with it; when keyframes move inside it, it is refitted.
2. **The point map is the authority.** Each primitive carries its support (points explained, their thickness); one the
   points do not support is demoted (display only) and the points take over.
3. **No double counting.** Near a reliable primitive a point uses its residual; elsewhere the point map. A straight wall
   says nothing along itself: corridor information stays corridor information.
4. **Disagreement is a signal.** A wall duplicated across submaps, a thick primitive: a loop-search trigger or a flagged
   region.

## Switches

| `--cad` | what runs | effect on SLAM |
|---|---|---|
| `off` (default) | nothing | output unchanged |
| `viz` | per-submap extraction on a worker thread, streamed to the viewers | none |
| `frontend` | + incremental primitives in the local map, fused residuals | tracking |
| `backend` | + CAD loop candidates, primitive-refined verification | loop closure |
| `full` | + primitives as landmarks in the graph (stage C) | the whole map |

Interfaces as for the matcher (`cpp_frontend/matchers.hpp`): a map layer (points or CAD) that gives a scan's residuals,
an extractor (per scan; per submap from the gradient field), an association.

## Phases

- **P0** `--cad viz`: interfaces, per-submap extraction, `cad` events, the viewers' live local and global CAD layers.
- **P1** `--cad frontend`: per-scan segments, incremental primitives, fused residuals, support and demotion; trajectory
  error with and without, on the simulator (where the point map alone struggles: office_ring, corridors) and the logs.
- **P2** `--cad backend`, then `full`: CAD loop candidates and verification, then stage C.

A learned extractor (gate + per-type experts, verified by the point map) is evaluated in
[cad_learned.md](cad_learned.md): one more extractor behind P0's interface.

Evaluation: the simulator's wall metrics and ATE; the Freiburg relations; OpenLORIS (2-D laser, wheel odometry, ground
truth) against 2DLIW-SLAM's published numbers.

## Where it stands (December 2026) and the order from here

Walls (`scripts/walls.py --mode field`) from the fixed SLAM's maps against the same extraction at the true poses (sim;
coverage and precision of the true walls, length-weighted, 5 cm tolerance):

| world | SLAM error | coverage SLAM / true poses | precision SLAM / true poses | spurious | offset (cm) |
|---|---|---|---|---|---|
| rooms | 0.3 cm | 88.5 / 88.4 % | 76.0 / 75.7 % | 0 % (24 % on clutter: boxes, columns) | 1.3 / 1.4 |
| corridor | 15.8 cm | 88.3 / 96.7 % | 83.4 / 100 % | 16.6 % | 1.5 / 0.9 |
| office_ring | 5.6 cm | 77.1 / 87.1 % | 86.3 / 98.3 % | 12.5 % (4.4 % thicker than 8 cm) | 2.2 / 1.3 |
| hub | 6.2 cm | 73.4 / 98.9 % | 62.8 / 100 % | 37.2 % | 2.7 / 1.3 |

- **The extractor is not the bottleneck.** At the true poses it finds the walls (87–99 % coverage, 98–100 % precision,
  arcs to 0.05 cm).
- **Consistency is.** At the SLAM poses, a residual warp of a few centimetres splits one wall into offset copies (the
  spurious 12–37 %) and costs coverage. A CAD map is only as consistent as the poses it is drawn from.
- **Clutter is the second gap.** In rooms, a quarter of the extracted length lies on boxes and columns.

Order (each step measured on these four worlds, then on OpenLORIS and a Freiburg log without a plan, by
self-consistency):

1. **Exact segmentation in `walls.py`.** Dynamic programming over line and arc pieces replaces the greedy split, which
   got the number of walls right 47 % of the time on clean chains; see [cad_optimizers.md](cad_optimizers.md). Cheap.
2. **One wall, one primitive: association across submaps** (offline, Python first). Per-submap primitives in their
   submap frames; the same wall seen in several submaps merged into one global primitive. Copies that disagree beyond
   their thickness are reported (a consistency map) instead of drawn twice. Target: spurious → near 0 without losing
   coverage.
3. **Stage C: primitives as landmarks in the pose graph** (C++, Ceres). Keyframes observe the walls they see
   (point-to-line, point-to-arc), so one wall seen from many places pulls their poses together. This is where the CAD
   map gives back to SLAM: the residual warp (5–6 cm here) should fall, and with it the duplicates. Gate: trajectory
   error and precision on the four worlds, the Freiburg relations unchanged or better.
4. **P0 live layer** (`--cad viz`): steps 1–2 run per submap on a worker thread and are streamed to both viewers.
   It can run alongside 2–3; it needs no new science.
5. **Structure against clutter**: per-primitive classification (geometric first: free space on both sides,
   length, junctions; then the learned gate of [cad_learned.md](cad_learned.md), trained on simulator labels). Target:
   rooms precision 76 → 95 %.
6. **Front-end fused residuals (P1 of this design)**: last. The corridor's along-axis gap is handled by the odometry now
   (`--degen-remap`), and a wall cannot see along itself either.

## Real data and the GPU (mit-csail, December 2026)

"Extract walls" on mit-csail looked as if it found a few lines. It found 257 segments, 410 m, along nearly every wall,
but the viewer drew them in near-black, the tone of the map points; only the red ones (thicker than 8 cm) stood out.
Now violet, with a key.

What is really missing on real data:

- **Arcs.** On sparse real scans the ridge of a curved wall breaks into chains of 0.2–0.7 m. Each is checked alone and
  none reaches the arc test's 30° / 1 m, so `complete_circles` never starts. Global evidence is needed.
  - A GPU circle Hough prototype (`scripts/bench/gpu_circle_hough.py`): each ridge point votes for the centres along
    its normal, 280 radii, 0.7 s.
  - It finds the round room's wall, but also false circles in the clutter.
  - With the checks tightened (normal towards the centre, a contiguous arc of 1.5 m) the clutter circles go, but so
    does the true wall. Its support is scattered: about 20° runs at five places, so the wall is seen only in parts.
  - Verification, not voting, is the hard part. Gather the support of a circle across gaps, and accept several runs
    when together they explain the wall and nothing else does.
- **Short pieces.** The median segment is 0.8 m. Merging collinear pieces to a fixed point changes little (257 →
  248): they are real short pieces (clutter, jambs, furniture) and gaps where the wall was not seen. Classify them
  (structure / clutter) rather than merge them.

**Is a GPU needed?** Not for speed. The whole extraction is 3.2 s on the CPU for this map (about 0.1 s per submap), and
the Hough vote (13 M votes) also fits in numpy. A GPU helps only for global voting at many scales, or for the learned
classifier later. The gaps are algorithmic: arc verification across gaps, and structure against clutter.
