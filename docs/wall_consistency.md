# One wall, one definition: beyond point-based loop closure (analysis, December 2026)

## The observation (mit-csail, viewer replay of run 20261219-145915, best defaults)

At the corridor wall right of the north wing (around x ≈ 23.5, y = 10–16):

1. **First pass:** the wall is one clean line.
2. **Second pass:** new points land beside it. No loop fires, and the points are not merged into the wall: the submap
   keeps its own copy.
3. **Third pass:** a loop fires at the corridor's corner. The optimiser moves the submaps, and the line and the extra
   points separate into **two walls**.

## What the run says (`scripts/bench/q15_wall_conflicts.py`)

- **Walls defined twice across passes.** Walls (≥ 1 m) were extracted per submap at the final submap poses (97
  submaps, 112 walls), and copies of the same wall were matched across submaps at least 3 apart (other passes):
  - 31 such copies: 30 agree (median 0.9 cm apart);
  - **1 conflicts: 13.1 cm apart over 3.2 m, submaps 27 and 53, exactly the reported wall**
    ([figure](figures/wall_conflicts_csail.png));
  - **no loop links submaps 27 and 53** (nor their neighbours).
- **Loop closure in this run.** 2,022 candidates; 1,939 rejected on match score (96 %), 38 as ambiguous; 43 accepted
  (5 of them corridor matches). Along the corridor there is no loop event at all; the only one nearby is at the
  corridor's top corner (t = 218 s, submap 27).
- **Unused information.** Of the 30 agreeing copies, **80 % are not linked by any loop.** A wall seen consistently on
  two passes is information the pose graph never receives.

**Mechanism.**
- A corridor scan match is ambiguous *along* the corridor, so its score fails and the loop is rejected, even though
  the wall's position *across* the corridor is unambiguous.
- Pass 2's submap drifts 13 cm sideways with nothing to pull it back.
- The points map keeps every pass's points as they are; nothing asks "is this the same wall?".
- When pass 3 closes a loop elsewhere, the optimiser distributes the correction along the chain. Pass 2's submap,
  still unconstrained against pass 1, ends up on the other side: two walls.

Point-based loop closure is all-or-nothing (a full 3-DoF match, or nothing) and has no memory of structure. The map
needs a layer that keeps **one definition per wall** and acts on every new observation of it.

## Design: wall-level consistency in the back end

Each wall is a global primitive with **witnesses**: the submaps that observed it, each in its submap frame. When a
submap closes, its walls (cad_cv, per submap) are associated with the global walls:

1. **Association with uncertainty.** Each candidate pair is tested in the Mahalanobis sense:
   - the offset and angle between the copies;
   - against the two submaps' relative pose covariance (from the graph: Ceres covariance blocks, or approximated by
     the path since their last common loop);
   - plus the walls' own thickness.
2. **Consistent → merge, as a constraint.** A **wall factor** between the two submaps (one residual across the wall
   plus one in angle; nothing along it). A corridor wall seen on two passes ties the passes sideways even when no scan
   match passes. This would have held pass 2 on the line. The global wall is refitted from all witnesses (one
   definition).
3. **Inconsistent beyond the uncertainty → conflict, resolved, never left standing:**
   - a **targeted loop search** between the two submaps (corridor-aware: information across the corridor only);
     verified → merge as in 2;
   - **evidence that one copy is wrong:** the other pass saw *through* it (free-space violation; the viewer already
     marks such points red, `gx`) → that copy is a ghost (people, a moved object, a misplaced scan). Its points are
     demoted (transient), and the wall keeps one definition;
   - neither → the wall is flagged "unverified" (two hypotheses) and drawn as such, not as two walls.
4. **The map shows one wall.** The point map's display of the losing copy is hidden (as transient points), so the
   viewer and the exports never show a doubled wall that the back end knows is one.

What the parts of the plan already measured:
- C1 witnesses: per-submap extraction plus merging cut spurious walls 12.5 → 2.3 % on office_ring (Q1).
- Wall landmarks cut trajectory error 22–28 % (Q2 stand-in).
- Disagreement between witnesses tracks the pose error (Spearman 0.44–0.66).
- Free-space labels catch transient points (Q10, Q14).

This design joins them into the back end, with the submap uncertainty deciding merge or conflict.

## Quick test before building it

On this run and the simulator's office_ring and hub:
1. Add the wall factors (2.) for every cross-pass association consistent with the uncertainty to the exported pose
   graph, and re-optimise.
2. Check:
   - the 13 cm conflict disappears;
   - the agreeing copies stay agreed;
   - the Freiburg relations and the simulator trajectory error do not get worse.
3. On the simulator, inject a ghost wall (a pass with a moved box) and check it is demoted, not merged.

This is the plan's B1 (stage C), now with a concrete failure it must fix, and the uncertainty test as the gate between
merge and conflict.
