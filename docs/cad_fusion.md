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
