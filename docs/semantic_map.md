# Semantic map management: one object, one definition (design, December 2026)

## The problem, in general

A SLAM map today is the point cloud and the free space, kept **per submap** and composited when needed. That is safe
for raw data: points from two passes are two observations, and drawing both is honest.

It is not safe for **semantic objects** (walls, doors, rooms, clutter objects). If each submap keeps its own wall, the
map holds *copies* of one real wall. The copies drift apart as poses change, and the map ends up asserting two walls
where there is one. This was seen on mit-csail ([wall_consistency.md](wall_consistency.md)):
- one corridor wall became two after a later loop closure (13 cm apart);
- 80 % of walls seen consistently on two passes were not linked by any loop;
- 96 % of loop candidates were rejected, so point-based loop closure alone will not keep copies together.

The same happens to every semantic type:
- a door detected on two passes becomes two doors;
- a room traced twice becomes two overlapping rooms;
- a box moved between passes becomes a ghost box beside the real one.

**Requirement:** each real object has exactly **one definition** in the map, and every observation of it either updates
that definition, or is resolved as something else (another object, a change, a ghost). Never a second copy. Local
merging (inside a submap) and global merging (across submaps, after loop closures) maintain the semantic objects
together with the points and the free space.

## Principles (as in modern software)

| principle | in software | in the map |
|---|---|---|
| **Single source of truth** | one owner of each piece of state; everything else holds a reference | one global object per real entity, with a stable id. Submaps hold **observations** that reference the id, never their own copy of the definition |
| **Immutable inputs, derived state** | pure functions; derived values recomputed when inputs change (memoized, reactive) | observations are immutable, in their submap's frame. An object's definition is *derived* from its observations and the current poses, recomputed when either changes; it has a version number |
| **References, not copies** | pointers or ids | points, free-space cells, graph factors and relations hold object ids |
| **Explicit lifecycle** | create, update, delete; tombstones; migrations | candidate → confirmed → (conflict) → merged / split / retired. A merge leaves an alias (old id → new id) so references stay valid; a retired object leaves a tombstone |
| **Transactions and an event log** | atomic commits; event sourcing | each submap close, loop closure or optimisation is one transaction of semantic operations, written to the event stream (`sem` events). The viewer and the exporters follow the log; a run can be replayed |
| **Branch, merge, rebase** | git | the **local map** is a working branch with provisional objects. Closing a submap is a **merge** into the global map, with conflicts resolved, not duplicated. A loop closure is a **rebase**: poses change, so derived definitions are recomputed and associations re-checked for the affected objects |
| **Invariants checked, not hoped for** | assertions, type system | the invariants below, checked after every transaction (counters in the stats) |

## Data model

```
Observation   (immutable; owned by its submap)
  id, submap, type, params in the submap frame (line: normal, offset, extent; arc; door gap; island polygon ...),
  covariance (from the fit), supporting points (indices), free-space evidence (cells seen through near it),
  object -> id or "unexplained"

Object        (the single definition; owned by the global map)
  id (stable), type, state: candidate | confirmed | conflict | retired, version
  anchor: the submap (or keyframe) whose frame holds the params (the most-witnessed), params, covariance
  witnesses: [observation ids] (submaps that saw it), first / last seen
  relations: [relation ids]          aliases: [old ids merged into it]

Relation      (an object too: CAD knowledge as data)
  parallel | perpendicular | collinear (a virtual line: ordered walls and their gaps) | door-in-wall | corner (two walls
  meet) | room (a cycle of walls bounding a free-space cell) | contains (a room contains clutter objects)
```

Points and free space keep their own storage per submap, as now, plus one field: each point's **object id** (or
transient, clutter-object id, unexplained). Rendering and matching read the objects through that reference.

## Operations

| operation | when | what it does |
|---|---|---|
| `observe` | a submap closes (local map → global map) | the submap's observations (cad_cv per submap: lines, islands, gaps; later learned) are produced in its frame |
| `associate` | inside `observe` | each observation against the objects near it: a Mahalanobis test on the parameter difference with the covariance of the **relative pose between the observation's submap and the object's anchor** (from the graph), plus both fits' covariances |
| `update` | consistent with exactly one object | the observation becomes a witness; the definition is re-derived; a **factor** observation–object enters the graph (across a wall only: the corridor case) |
| `create` | consistent with none | a candidate object; confirmed after N witnesses from different submaps (or N keyframes) |
| `conflict` | inconsistent with an object it overlaps, beyond the uncertainty | the object enters `conflict` with both hypotheses kept. A targeted check follows: a loop search between the two submaps (corridor-aware), and free-space evidence |
| `merge` | two objects shown to be one (a verified loop, or association after a rebase) | one survives (the older id); the other becomes an alias; witnesses, relations and point references move over |
| `split` | one object's witnesses form two consistent groups (two walls close together, a door that is really two) | two objects; references re-pointed |
| `retire` | free-space evidence: another pass saw through it (people, a moved box, a ghost from a misplaced scan) | a tombstone; its points are re-labelled transient (kept, not drawn, not matched) |
| `rebase` | a loop closure or optimisation moved submaps | derived definitions recomputed for objects whose witnesses moved; their associations re-checked; possible merges and splits |

## Invariants (checked after every transaction)

1. **One definition:** no two confirmed objects of one type overlap within their joint uncertainty. Otherwise the
   pair must be merged or marked `conflict`, never left as two.
2. **Every observation is accounted for:** it belongs to exactly one object, or is explicitly unexplained.
3. **Only confirmed objects are used:** for matching (fused residuals), as landmarks, and in exports. Candidates and
   conflicts are drawn as such.
4. **Consistency:** a confirmed object's definition agrees with each witness within the uncertainty. Otherwise it is in
   `conflict`.
5. **The map shows what the objects say:** the points referenced by a retired object, or by a losing hypothesis, are not
   drawn as structure.

## Local and global merging together

```
scan ─► local map (current submap): points, free space, provisional observations (front end)
            │  submap closes  ── MERGE (transaction) ──►  global map
            │                     points/free space: stored in the submap (as now), labelled with object ids
            │                     semantics: observe → associate → update | create | conflict | retire
            │                     graph: new observation–object factors (confirmed objects only)
loop closure / optimisation ── REBASE (transaction) ──► affected objects re-derived; associations re-checked;
                                                         merges / splits; invariants checked; events emitted
```

**How this fixes the mit-csail corridor wall:**
- In pass 2 the new wall observation is associated with the pass-1 wall. The relative pose uncertainty after a
  corridor's length of odometry covers 13 cm, so it is an **update**, and a factor across the wall ties the passes
  sideways, with no scan match needed.
- If it were outside the uncertainty, it would be a **conflict**. That triggers a targeted loop search, or retires the
  copy the free space saw through.
- It is never a second wall.

## What exists, and what is new

- **Existing pieces, measured:**
  - per-submap extraction plus cross-submap association (Q1: office_ring spurious 12.5 → 2.3 %);
  - landmarks from walls (Q2: −22 to −28 % error);
  - point labels and free-space evidence (Q9–Q14);
  - constraints as relations (Q13: virtual lines, doors);
  - the analysis of the failure (Q15).
- **New:** the store, the lifecycle with the invariants, the uncertainty-gated association, the transaction and event
  model, and rebase on loop closure. It is generic over object types: walls first, then doors, rooms and clutter
  objects with the same machinery.
- **Related:** "When to Trust the BIM" (witness counting against a prior; here against the map itself), S-Graphs
  (walls and rooms as graph nodes; no lifecycle against copies), C-Blox (merge submaps only when the relative pose is
  certain: the same gate, for TSDF volumes).

## Related work, feasibility and what is new (search, December 2026)

| work | what it does | relation to this design |
|---|---|---|
| **Hydra** (Hughes, Chang, Carlone, RSS 2022, [2201.13360](https://arxiv.org/abs/2201.13360)) | 3-D scene graph (objects, places, rooms) built online; after a loop closure **all layers are corrected at once by an embedded deformation graph**, not rebuilt | our **rebase**. Proven at scale; it corrects geometry, not identity (copies are not reconciled in single-robot Hydra) |
| **Hydra-Multi** (Chang et al., IROS 2023, [2304.13487](https://arxiv.org/abs/2304.13487)) | joins several robots' scene graphs; **redundant object nodes are reconciled**: candidates aligned by ICP, merges added to the deformation graph, kept only if robust inlier selection (GNC) accepts them | our **merge** with verification. Across robots, for objects; the merge feeds back into the optimisation |
| **Khronos** (Schmid et al., RSS 2024, [2402.13817](https://arxiv.org/abs/2402.13817)) | spatio-temporal metric-semantic SLAM: short-term **fragments** reconciled into objects, with changes over time | our observations → objects, and **retire / split** for changes |
| **Panoptic Multi-TSDFs** (Schmid et al., ICRA 2022, [2109.10165](https://arxiv.org/abs/2109.10165)) | one submap per object, background, free space; **the object is the unit of change**; long-term consistency online | objects as the unit of maintenance; free space as evidence |
| **RFS-SLAM** (Mullane et al., T-RO 2011) and PMBM filters | landmarks as random finite sets: **birth, death and existence probability** inside the estimator; data association folded in | the principled form of our **lifecycle** (candidate → confirmed → retired); ours is a rule-based approximation |
| Constellation map merging (Frey, Steiner, How, 2019, [1809.09646](https://arxiv.org/abs/1809.09646)) | duplicate object landmarks found as consistent constellations when merging maps | association by groups, not single objects: a guard against repetitive structure |
| Redundant line merging, 2-D lidar (CAE-RLSM, [1901.01766](https://arxiv.org/abs/1901.01766)) | online clustering and merging of line segments that are the same wall, **independent of loop closure and optimisation** | the closest 2-D work: merging for compactness, with no feedback to the poses and no uncertainty gate |
| Multi-session lidar lines and planes ([2307.07126](https://arxiv.org/abs/2307.07126)) | landmark instances repeated across submaps merged (graph matching or centroid distance) to shrink the map | merge for size, 3-D |
| S-Graphs; "When to Trust the BIM"; C-Blox | walls and rooms as graph nodes; witness counting against a prior; merging submaps only when certain | earlier in [papers/innovation.md](papers/innovation.md) |

**Feasibility.** Every mechanism has been shown to work somewhere:
- deformation-based correction after loop closure (Hydra);
- verified, robust object merging feeding the optimisation (Hydra-Multi);
- fragments into objects, with change (Khronos);
- object-level change in submaps (Panoptic Multi-TSDFs);
- a principled existence lifecycle (RFS / PMBM);
- line merging in 2-D lidar (CAE-RLSM).

Our scale is small (hundreds of walls, 2-D), and we have measured the pieces (Q1, Q2, Q13–Q15). The open technical
risks are:
- **association under repetition** (doors at a fixed spacing, symmetric rooms): mitigated by constellations (Frey) and
  by factors across a wall only;
- **the uncertainty** for the gate: Ceres covariance blocks are costly, so an approximation from the path since the
  last common loop is the start;
- **churn** after rebases (objects merging and splitting back and forth): hysteresis, and confirmation by several
  witnesses.

**What is new, honestly.**
- **Not new:**
  - objects with identity, and merging duplicates (Hydra-Multi, constellations, line merging);
  - an existence lifecycle (RFS);
  - correction after loop closure (Hydra);
  - object-level change (Panoptic, Khronos).
- **New as far as found:**
  1. **Structure as a loop source where scan matching fails.** A wall seen on two passes, consistent within the
     submaps' relative uncertainty, becomes a factor **across the wall only**. On mit-csail 96 % of loop candidates
     were rejected, and 80 % of consistent cross-pass walls had no loop; Hydra-Multi's merges are verified by ICP
     alignment, which is what fails in a corridor.
  2. **One-definition invariants enforced in the SLAM loop**, for the whole 2-D CAD layer, with the submap uncertainty
     as the gate between update, conflict and retire. Line merging in 2-D lidar (CAE-RLSM) is for compactness, with no
     feedback, no gate, no conflict state.
  3. **Free space as the evidence that retires an object** (another pass saw through it), in 2-D, so a moved object or
     a ghost becomes transient instead of a second wall.
  4. **CAD relations as maintained objects:** virtual lines, doors, corners, rooms survive merges and rebases.
  5. **Verification by use** (Q4): the maintained map must localize another run at least as well as the point map.
- **The software framing** (single source of truth, event sourcing, merge / rebase) is a clear way to specify and
  test the system (the invariants become counters). It is presentation, not the scientific claim.

**Suggested claim.** *2-D lidar SLAM with single-definition structural objects: uncertainty-gated merging that turns
consistent walls into across-wall loop constraints, free-space retirement of ghosts, and CAD relations maintained
through loop closures.* Baselines:
- our point-only SLAM;
- the per-run CAD extraction (`cad_cv`);
- a CAE-RLSM-style merge without feedback;
- landmarks without the uncertainty gate (expected: wrong merges in repetitive corridors).

## Quick tests before building it (as before: short, then long)

- **Q16 (offline, Python, on exported runs: mit-csail and the simulator's office_ring, hub, rooms).**
  - **Build:** the store with walls only (`observe`, `associate`, `update`, `create`, `conflict`, `retire`), fed
    submap by submap from the event stream.
  - **Uncertainty:** the relative pose uncertainty approximated by path length since the last common loop.
  - **Measure:**
    - walls defined twice (Q15's measure; target 0);
    - conflicts and how they were resolved;
    - wall precision and coverage against the plans;
    - stability: walls found per pass.
- **Q17: the factors.** Re-optimise the exported graph with the update factors and check that the 13 cm conflict
  closes, with no regression on the Freiburg relations or the simulator's trajectory error.
- **Q18: a planted ghost.** A box moved between passes in the simulator must be retired, not merged.

Then, in C++ (plan A2 and B1): the store in the back end, `sem` events, and the viewer's CAD tab drawing objects by
state (candidate, confirmed, conflict, retired) instead of a per-run extraction.
