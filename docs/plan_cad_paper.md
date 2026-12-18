# Plan: self-consistent CAD mapping (steps, verification milestones, risks)

Goal: the paper in [papers/innovation.md](papers/innovation.md). 2-D lidar SLAM that builds a line-and-arc floor plan
online, checks it against itself (C1: self-witnessed structure), and uses it as landmarks (C2), evaluated on a
wall-level benchmark (C3), with the lap-consistent corridor error (C4) as motivation. Written December 2026. Times are
working days, rough.

## Baseline (frozen before any change)

| set | trajectory | walls (SLAM poses / true poses) |
|---|---|---|
| sim rooms | 0.32 cm | precision 76 / 76 %, spurious 0 % (24 % on clutter) |
| sim corridor | 15.8 cm | precision 83 / 100 %, spurious 17 % |
| sim hub | 6.2 cm | precision 63 / 100 %, spurious 37 %, coverage 73 / 99 % |
| sim office_ring | 5.6 cm | precision 86 / 98 %, spurious 12 %, coverage 77 / 87 % |
| OpenLORIS cafe1-1 / cafe1-2 | 4.5 / 5.4 cm | (no plan) |
| Freiburg relations (translation) | intel 1.52, aces 3.45, mit-killian 2.79, mit-csail 2.80, fr079 4.31 cm | (no plan) |
| mit-csail walls | — | 257 segments, 410 m, median piece 0.8 m, arcs 0 (a round room exists) |

Configuration: the viewer's defaults for sims and OpenLORIS (Ceres, `--lc-adaptive --lc-bnb --async --free-space`,
`--degen-remap` automatic); the published CARMEN settings for Freiburg.

## Quick tests (done first; [quick_tests.md](quick_tests.md))

- Q1, C1 stand-in: per-stretch extraction and merging. office_ring spurious 12.5 → 2.3 %, hub 37 → 19 %; witness
  spread correlates with pose error (Spearman 0.44–0.66).
- Q2, C2 stand-in: wall landmarks with rigid corrections per stretch. hub 6.21 → 4.45 cm (−28 %), office_ring 5.57 →
  4.35 cm (−22 %).
- Q3: single-scan arcs are off by 3.9 cm median and 18 cm p90 even at true poses; the map-level fit is within
  0.06–2.1 cm.

## Phases

Each phase ends at a milestone (M) with measurable checks. A phase is done only when every check holds, and the numbers
are in this file.

### P0. Benchmark harness (1 day)

- One script runs every set (four sims, two OpenLORIS, five Freiburg) with fixed settings. It writes one table:
  trajectory metrics, wall metrics and runtime, with the commit hash.
- Held-out sims: four new generated worlds, never looked at while tuning (they guard against tuning on the test).

**M0**
- The harness reproduces the baseline table within ±2 % (trajectory) and ±1 point (wall metrics) on two consecutive runs.
- The held-out worlds exist, and their baseline is recorded and sealed (not inspected again until M4).

### P1. Exact segmentation (1–2 days)

- Dynamic programming over ordered ridge chains with line and arc pieces. Cost: residual / σ² plus a per-parameter
  penalty. It replaces the greedy split in `walls.py`.

**M1**
- Synthetic chains (`scripts/bench/cad_fit_ea_vs_ls.py`): right number of pieces ≥ 95 % (greedy: 47 %); breakpoint error
  ≤ 5 cm median.
- Sims at true poses: coverage and precision within 1 point of the baseline or better; arc centre and radius ≤ 1 cm.
- Runtime: the whole mit-csail extraction ≤ 6 s (now 3.2 s).

### P2. Arcs on real data (2–3 days)

- Global circle candidates: a Hough vote along the normals (numpy or GPU; `scripts/bench/gpu_circle_hough.py`).
- Verification across gaps: the support gathered in several arc runs. Accept when the runs together explain the points
  better than lines (model comparison, as in P1), and no line explains them as well.
- A new sim world with partial round walls and clutter next to them.

**M2**
- The new world: the round walls found, centre and radius ≤ 2 cm; false circles = 0.
- mit-csail: the round room's wall is detected; false circles in the clutter rooms = 0 (visual check, recorded with a
  figure).
- Freiburg intel, aces, fr079 (few or no round walls): false circles ≤ 1 per log.

### P3. C1: self-witnessed structure, offline (5–7 days)

- Per-submap extraction (P1 + P2) in each submap's frame, from the run's event stream or graph dump.
- Association across submaps: overlap along the wall, angle, offset within the joint thickness. Merge to global
  primitives, each with its witnesses.
- Attribution of disagreeing copies:
  - a trajectory error (consistent offset of a whole submap);
  - clutter (low support, free space on both sides);
  - unverified (fewer than 3 witnesses, or along a degenerate direction).
- Outputs: the merged CAD map, and a consistency map (per primitive: witnesses, spread, verdict).
- Injected-error test: shift or rotate chosen submaps by known amounts and check the attribution.

**M3 (gate G1)**
- Four sims: spurious walls ≤ 3 % (baseline 0–37 %) with coverage no lower than the baseline minus 2 points.
- Injected errors (≥ 20 cases, 5–30 cm, 0.5–3°): detection precision ≥ 0.9 and recall ≥ 0.7. Attribution names the right
  submap pair in ≥ 80 %.
- Real data (mit-csail, OpenLORIS): the consistency map is shown in the viewer; the walls flagged as disagreeing are
  checked by eye (figure).
- **Used as a map (Q4 protocol, `scripts/bench/q4_localize_on_map.py`):** a different run localized against the merged
  CAD map, with the odometry as a prior.
  - No lost scans; tracking median ≤ the point map's on every sim (Q4: 4.0–4.4 against 5.4–5.6 cm).
  - On OpenLORIS (cafe1-1's map, cafe1-2's scans): no worse than the point map by more than 20 %.
  - The raw extraction is reported alongside, as the failure it is (Q4: 20–44 % lost).
  - Quick test on OpenLORIS (Q4): merged CAD median 5.1 cm (point map 6.1), but 12 % lost in the café's clutter. The
    real-data criterion therefore applies to the **fused** map (points plus verified primitives), or to CAD with an
    inlier test relative to the scan's structural share.

**G1: go / pivot.** If spurious walls do not fall below 10 %, or detection precision stays below 0.8, the
self-consistency claim is weak. Pivot to C3 + C4 (benchmark and analysis paper) and keep C1 as a tool.

### P4. C2: walls and arcs as landmarks in the back end (C++, Ceres; 7–10 days)

- Landmark nodes from C1's verified primitives (≥ 3 witnesses, long and supported only). Point-to-line and point-to-arc
  factors from keyframes, weighted by support, with a robust kernel. A wall constrains only across itself.
- Incremental association as submaps close; primitives re-verified when the graph moves.
- Switch: `--cad backend`; off by default until M4 holds.

**M4 (gate G2)**
- Sims: hub and office_ring trajectory error ≥ 20 % lower (≤ 5.0 / 4.5 cm), wall precision ≥ 90 %. rooms and corridor
  no worse than +5 %.
- Held-out sims (unsealed now): the same direction of improvement on at least 3 of 4.
- Freiburg relations: no log worse by more than 3 %. OpenLORIS no worse by more than 5 %.
- Runtime: SLAM time ≤ +20 %; still real time at 10× on mit-csail.
- Ablations run: landmarks off, arcs off, witnesses off (raw extraction as landmarks; expected to hurt, as the GPU loops
  did).
- **Map use (Q4 protocol):** the final CAD map localizes a different run as in M3, now from the improved trajectory.
- **Loop closure** with the fused map (points and verified primitives) ≥ the point map's success, at the same windows
  (Q4: point map 70–76 %, CAD alone 58–64 % in the repetitive worlds). The CAD map alone is not required to close loops.

**G2: go / reduce.** If trajectory error does not improve, the paper claims C1 + C3 (a verified CAD map and its
consistency map) without "structure improves SLAM".

### P5. Live layer in the viewers (2–3 days; may run alongside P4)

- `--cad viz`: P1–P3 per submap on a worker thread; `cad` events. Both viewers draw the live local and global CAD map
  and the consistency map. DXF/SVG export of the merged map.

**M5**
- Live on mit-csail at 10×: the CAD layer lags the run by ≤ 1 submap. SLAM output is identical with and without the
  layer (`viz` changes nothing).

### P6. C3: the benchmark (4–5 days)

- Procedural generator: ≥ 20 buildings. Manhattan and oblique walls, round halls, corridors with repeated doors, clutter.
- Degradation profiles: odometry freezes, late stamps, scale and bias, laser noise and dropouts.
- Metrics (wall level and trajectory) and a runner. Baselines: ours points-only, ours with CAD, Cartographer
  (`build_carto`), post-hoc `walls.py`; SLAM Toolbox if it can be wrapped.

**M6**
- One command regenerates every world and runs every baseline; the results table is reproducible.
- Documentation and licences checked (only our own data in the package).

### P7. Real data (3–4 days, partly alongside)

- OpenLORIS office (9.3 GB, motion-capture ground truth), corridor and home.
- Freiburg (relations), mit-csail and aces.
- One hand-drawn floor plan for a spot check of wall metrics (intel or fr079, from a published drawing or careful
  manual tracing).
- Cartographer's Magazino hallway bags (no ground truth: consistency only).

**M7**
- Trajectory: no regression against the baseline on OpenLORIS and Freiburg (M4 thresholds).
- The hand-drawn plan's wall metrics are within 10 points of the sim results, or the gap is explained.

### P8. Writing (7–10 days)

- Paper, figures (consistency maps, before / after walls, ablations), supplementary video from the viewer.
- Related-work search repeated before submission (risk R1).

**M8**
- Draft complete. Every number in the paper reproducible from the harness at a tagged commit.

## Timeline (rough)

```
P0 ▏1d
P1  ▏▏2d
P2    ▏▏▏3d
P3       ▏▏▏▏▏▏▏7d ── G1
P4              ▏▏▏▏▏▏▏▏▏▏10d ── G2
P5              ▏▏▏3d (parallel)
P6                        ▏▏▏▏▏5d
P7                  ▏▏▏▏4d (parallel)
P8                             ▏▏▏▏▏▏▏▏▏▏10d
```

About 40 working days end to end; G1 after about 2 weeks, G2 after about 4.

## Risks

Likelihood (L) and impact (I): low, medium, high.

| # | risk | L | I | mitigation | early signal / trigger |
|---|---|---|---|---|---|
| R1 | Concurrent work claims online line-and-arc 2-D SLAM or prior-free self-checking (the field moves fast: several related 2026 preprints) | M | H | Repeat the search at G1, G2 and before writing. Lead with self-witnessing (C1) and the benchmark (C3), which are harder to scoop together | A new paper with the same claims → reframe around what remains distinct |
| R2 | Wrong associations make landmarks pull poses the wrong way (as the GPU loops did: office_ring 5.6 → 105 cm) | M | H | Only verified primitives (≥ 3 witnesses) become landmarks; robust kernels; support-based information; a wall constrains only across itself; ablation "witnesses off" | Any sim or Freiburg log worse by > 3 % at M4 → stop and inspect before tuning |
| R3 | Witness attribution is ambiguous: corridors, symmetric layouts, repeated doors | H | M | An explicit "unverified" verdict (as "When to Trust the BIM" does); never attribute along a degenerate direction | Attribution accuracy < 80 % at M3 |
| R4 | Arcs are rare in real buildings, so the arc contribution looks thin | M | M | Keep arcs as a capability (sim plus the mit-csail round room), not the headline. Find one more real round space (OpenLORIS, own recording) | Fewer than 2 real arcs by M7 → move arcs to "also supported" |
| R5 | Clutter becomes walls and corrupts C1/C2 | M | M | Demotion by support and free space; only long, supported primitives as landmarks; the learned gate later | rooms precision stays ≈ 76 % after P3 |
| R6 | Results hold in simulation only (sim-to-real gap) | M | H | OpenLORIS office (motion capture), Freiburg relations, a hand-drawn plan; degradation profiles from the real logs | M7 shows no effect or a regression |
| R7 | No wall ground truth on real data, so the claims there are qualitative | H | M | The hand-drawn plan (P7); consistency metrics that need no plan; report honestly as qualitative | — |
| R8 | Tuning on the test: Freiburg and the four sims were used during development | H | M | Held-out sims sealed at M0; OpenLORIS office and the Magazino bags unused until M7 | — |
| R9 | Runtime: association and re-verification on every optimisation make the back end too slow | M | M | Incremental association per closed submap; re-verify only moved submaps; worker thread as for loop search | > +20 % SLAM time at M4 |
| R10 | Baselines unavailable (SoMaSLAM, GAN-SLAM code) | M | L | Ablations as proxies (lines only with a Manhattan prior; post-hoc extraction); cite the published failures | — |
| R11 | Data licences: OpenLORIS is CC BY-ND (no redistributed derived datasets); Cartographer bags Apache 2.0 | L | M | The benchmark ships only our generated data and scripts that read the originals | Before M6 |
| R12 | Scope creep (live layer, learned gate, GPU) delays the core claims | H | M | P5 only alongside P4; the learned gate and GPU work are out of scope until after M4; gates G1 / G2 decide | P3 not done by day 12 → cut P2 to sim only |
| R13 | Gains come from the front-end fix (`--degen-remap`), not from CAD | M | M | Every comparison at the same front end. The baseline table above already includes it | — |

## Decisions already made (do not revisit)

- GAN or pixel restoration: no ([cad_learned.md](cad_learned.md)).
- GPU batch refinement and GPU loop search as corrections: no, measured worse ([gpu_batch_refine.md](gpu_batch_refine.md),
  [gpu_loop_search.md](gpu_loop_search.md)); they stay as diagnostics.
- Corridor motion from the wheels: done (`--degen-remap`, automatic); not a contribution.
- Least squares, not evolution, for each primitive's parameters ([cad_optimizers.md](cad_optimizers.md)).
