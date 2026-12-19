# Revisits as events: a map that grows with area, not with time (evaluation, December 2026)

**Question.** When the robot drives the same corridor many times, the front end opens a new submap on every pass, and
loop closure then ties each new submap to the old ones. Could a *revisit event* replace this: a count and the
trajectory of the pass, attached to the submap already there?

**Short answer.** Yes, and the measurements say it matters:

- On mit-killian, half of all submaps add almost no new area.
- The loop closures pile onto a few submaps.
- Time, memory and the viewer's output all grow with them.

The idea is established in the literature as the *reduced pose graph*, together with submap trimming and graph
compression. It also fits our semantic-map rule, "one object, one definition" ([semantic_map.md](semantic_map.md)):
a place is one submap, and each pass through it is an observation of that submap, not a new copy.

## Measured (mit-killian, the viewer's options, 17,480 scans)

The submaps are placed by the final poses and rasterised at 0.5 m. "New area" is the share of a submap's cells that
no earlier submap covered.

| | value |
|---|---|
| submaps | 504, over 2,008 m² mapped |
| submaps adding < 10 % new area | 196 (39 %) |
| submaps adding < 25 % new area | 255 (51 %) |
| submaps adding < 50 % new area | 434 (86 %) |
| accepted loops | 2,420, onto 139 target submaps; up to 79 onto one |
| loop search time (worker) | 140–261 s per run |
| viewer events | 271 MB per run; +6.6 ms per scan on the tracking thread (16.8 → 23.3 ms) |

What this costs:

- **Map memory and rendering.** These grow with time spent, not area covered.
- **The pose graph.** It grows the same way: 504 submaps where about 250 would cover the place.
- **Loop search.** Every new submap in a known corridor is searched against its predecessors again. Each accepted loop
  adds edges that say what the previous loops already said.
- **One definition.** Overlapping submaps are what produced the doubled walls examined in
  [wall_consistency.md](wall_consistency.md).

## What others do

| approach | idea | relation to a revisit event |
|---|---|---|
| Reduced pose graph (Johannsson, Kaess, Fallon, Leonard, ICRA 2013) | when the robot is in a mapped place, no new map nodes; the trajectory is tied to the existing ones | the same idea; the graph grows with area |
| Cartographer `overlapping_submaps_trimmer_2d` | removes older submaps covered by newer ones (minimum covered area) | the opposite direction: keeps the newest copy and still builds the duplicates first |
| Information-theoretic compression (Kretzschmar, Stachniss, IJRR 2012) | removes the laser scans and nodes that add the least information | a principled removal rule; applied after the fact |
| Generic node removal (Carlevaris-Bianco, Kaess, Eustice, T-RO 2014) | marginalises removed nodes into consistent factors | how to remove a node without losing its constraints |
| RTAB-Map memory management (Labbé, Michaud, T-RO 2013) | working vs long-term memory; revisited locations are recalled | bounds the cost of loop search over a long run |

## Design: the revisit event

**State.** The tracker is either *exploring* (builds the open submap, as now) or *revisiting* submap S.

**Entering a revisit.** The current scan matches S well over several keyframes:
- the share of the scan explained by S is high;
- the match is unambiguous (the loop verifier's tests).

This is the one loop closure for the pass, verified once.

**During a revisit:**
- No new submap is opened. Keyframes are localised against S, and each gets one constraint to S's origin.
- Keyframe poses are stored relative to S, like `scan_rel` today.
- The event records:
  `{submap S, pass n, keyframes k0..k1, trajectory relative to S, match quality, t0..t1}`.
- S is updated in place, with a bounded rule: free space clears ghosts, and new structure is added only where S has
  none. Change is an observation of S, not a new submap.

**Leaving a revisit.** The share of points that S cannot explain stays above a threshold, so the robot has reached new
ground. Exploring resumes and a new submap opens.

**Loop search.** Searching inside S's area is not needed while revisiting S. Searches run when exploring, or when the
pass-to-pass consistency of S degrades.

## Risks

1. **A false revisit**, for example in a repetitive corridor. The pass is locked to the wrong submap.
   - Mitigation: enter only with the verifier's ambiguity tests.
   - Leave when the match share drops.
   - Keep the odometry continuity prior, so a wrong lock shows up as a residual.
2. **Corridor degeneracy:** localisation slides along the corridor axis. The existing degenerate handling, wheel
   odometry along the weak direction, applies unchanged.
3. **Change in the environment.** A submap that is never re-opened misses changes unless updated in place. The update
   rule must be conservative, and its history kept.
4. **Error already in S.** A revisit trusts S. If S is distorted, passes inherit the distortion, whereas new submaps plus
   optimisation could have corrected it. Mitigation: allow re-opening S when consecutive passes disagree with it.

## Quick tests before building it

| test | what it shows | gate |
|---|---|---|
| Q1: offline replay of the killian run with the "revisit" decision only (the share of each new submap explained by earlier ones, from the existing points) | how many submaps a revisit rule would not create; whether the rule is stable (no flicker in and out) | ≥ 40 % fewer submaps; < 1 switch per 10 keyframes |
| Q2: localisation-only passes on killian and aces (the existing localisation mode against the first-pass map) | the error of a pass localised against S compared with a pass built as its own submap | relation error not worse than 5 % |
| Q3: the full revisit mode on the five Freiburg logs | accuracy, run time, graph size, events size | accuracy within ±3 %, time and graph size down |
