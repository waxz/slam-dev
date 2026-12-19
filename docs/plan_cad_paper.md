# Plan: CAD mapping (version 2: steps, verification milestones, risks)

Design: [cad_fusion.md](cad_fusion.md) (version 2). Evidence: [quick_tests.md](quick_tests.md) (Q1–Q6),
[cad_gaps.md](cad_gaps.md). Paper idea: [papers/innovation.md](papers/innovation.md). Written December 2026; times are
working days, rough.

Three tracks, in order:
- **A. A working system (≈ 3 weeks):** an online, verified CAD map that, fused with the points, tracks, verifies loops
  and localizes at least as well as the point map, on simulated and real data.
- **B. The paper's claims (≈ 3 weeks):** walls as landmarks improve the trajectory (C2), arcs on real data, the
  wall-level benchmark (C3).
- **C. The product (later):** drawing structure, relocalization, change over time.

## Baseline (frozen; every milestone compares against it)

| set | trajectory | walls (SLAM / true poses) | map use (Q4: another run tracked, median / p95, lost; loop closure) |
|---|---|---|---|
| sim rooms | 0.32 cm | precision 76 / 76 %, spurious 0 % (24 % on clutter) | point map 2.3 / 4.9 cm, 0 %; 92 % |
| sim corridor | 15.8 cm | precision 83 / 100 %, spurious 17 % | — |
| sim office_ring | 5.6 cm | precision 86 / 98 %, spurious 12 % | point map 5.4 / 17.0 cm, 0 %; 76 % · raw CAD 2.6 m, 20 % lost · fused (prototype) 4.4 / 11.8 cm, 0 %; 74 % |
| sim hub | 6.2 cm | precision 63 / 100 %, spurious 37 % | point map 5.6 / 17.4 cm, 0 %; 70 % · raw CAD 10 m, 44 % lost · fused (prototype) 4.2 / 12.6 cm, 0 %; 72 % |
| OpenLORIS cafe1-1 / cafe1-2 | 4.5 / 5.4 cm | (no plan) | cafe1-1 map, cafe1-2 scans: point map 6.1 / 25.3 cm, 0 %; 92 % · fused (prototype) 4.9 / 22.4 cm, 0 %; 90 % |
| Freiburg relations | intel 1.52, aces 3.45, mit-killian 2.79, mit-csail 2.80, fr079 4.31 cm | mit-csail: 257 pieces, median 0.8 m, 0 arcs | — |

Configuration: the viewer's defaults (Ceres, `--lc-adaptive --lc-bnb --async --free-space`, `--degen-remap` automatic);
the published CARMEN settings for Freiburg. Q4 runs B are generated with seed 7, speed 0.5, 3 % dropouts and 1 %
outliers.

## Track A: a working system

### A0. Harness (1–2 days)

- One script runs every set and writes one table at a commit:
  - trajectory;
  - wall metrics (coverage, precision, spurious, offset, arcs);
  - map use (Q4: tracking a different run, lost share, loop closure, relocalization);
  - runtime.
- Four held-out generated worlds, sealed (not inspected until B1's milestone).

**MA0**
- Two consecutive runs reproduce the baseline within ±2 % (trajectory and map use) and ±1 point (walls).
- The held-out worlds' baseline is recorded and sealed.

### A1. Clean submap primitives (3–4 days)

- Exact segmentation: dynamic programming over ridge chains, line, corner and arc pieces with model comparison. It
  replaces the greedy split (47 % right).
- Clutter labels: free space on both sides (from the run's beams), length, support. Clutter stays in the point layer.

**MA1**
- Synthetic chains: right number of pieces ≥ 95 %.
- Sims at the true poses: coverage within 1 point of the baseline; arcs ≤ 1 cm; rooms' length on clutter
  24 % → ≤ 8 %.
- mit-csail: pieces labelled clutter checked by eye (figure).
- Runtime ≤ 0.2 s per submap.

### A2. Online C1: global CAD with witnesses (5–7 days)

Now built as the generic semantic store of [semantic_map.md](semantic_map.md): walls first, with observations,
objects, lifecycle and invariants. The quick tests Q16–Q18 come first.


- Python sidecar on the event stream (`--cad viz`): submap primitives in submap frames; incremental association as
  submaps close and after optimisations. Witnesses and verdicts: verified, unverified, conflict.
- Conflict attribution (trajectory, change, clutter).
- The live layer in both viewers (local and global CAD, consistency map); DXF export.

**MA2 (gate G1)**
- Sims: spurious ≤ 3 % on office_ring and rooms, ≤ 10 % on hub (needs B1 for ≤ 3 %); coverage ≥ the baseline − 2 points.
- Injected submap errors (≥ 20; 5–30 cm, 0.5–3°): conflict detection precision ≥ 0.9, recall ≥ 0.7; attribution names
  the right pair ≥ 80 %.
- Map use (Q4), verified CAD alone: no lost scans on the sims; tracking median ≤ the point map's.
- `viz` leaves SLAM output identical; the live layer lags by ≤ 1 submap at 10× on mit-csail.

**G1: go / pivot.** If hub's spurious stays above 15 %, or conflict precision below 0.8, the self-verification claim is
weak. Keep C1 as a tool, and lead with the fused map (A3) and the benchmark (B3).

### A3. Fused map in the C++ matcher, and a localization mode (5–7 days)

- Port the submap extractor and the associator's verified set to C++ (in-process primitives).
- Fused residuals: per point, a verified primitive within 10 cm, otherwise the point map, each point once. Used in the
  front end (`--cad fuse`) and in loop verification. Loop detection stays on points.
- `--localize map.cad`: a saved fused map, tracking with the odometry prior along the weak direction.

**MA3 (the system works)**
- Q4 inside SLAM and in the localization mode, fused against the point map, on every set (the sims, and OpenLORIS
  cafe1-1 → cafe1-2):
  - no lost scans;
  - tracking median and p95 ≤ the point map's;
  - loop-closure success ≥ the point map's − 2 points.
- SLAM trajectory with `fuse`: no set worse than +3 % (Freiburg, OpenLORIS, sims).
- Runtime ≤ +20 %.

## Track B: the paper's claims

### B1. Stage C: verified walls and arcs as landmarks (7–10 days)

- Landmarks from verified primitives. Point-to-line and point-to-arc factors from keyframes, information only across a
  wall, robust kernel; re-verification when the graph moves. Conflict-triggered loop searches. `--cad full`.

**MB1 (gate G2)**
- Sims: hub and office_ring trajectory ≥ 20 % lower (≤ 5.0 / 4.5 cm; the Q2 stand-in reached −28 / −22 %); hub
  spurious ≤ 3 %; rooms and corridor no worse than +5 %.
- Held-out worlds (unsealed now): the same direction on at least 3 of 4.
- Freiburg: no log worse than +3 %; OpenLORIS no worse than +5 %.
- Map use (Q4) from the improved map: at least MA3's numbers.
- Ablations: landmarks off, arcs off, witnesses off (raw primitives as landmarks: expected to hurt).

**G2: go / reduce.** If the trajectory does not improve, the paper claims C1 + the fused map + C3, without "structure
improves SLAM".

### B2. Arcs on real data (2–3 days)

- Global circle candidates (normal-guided vote), verified across gaps: several arc runs together, against lines (model
  comparison). A new sim world with partial round walls next to clutter.

**MB2**
- New world: round walls found, centre and radius ≤ 2 cm, false circles 0.
- mit-csail: the round room found, no false circles in clutter (figure).
- intel, aces, fr079: false circles ≤ 1 per log.

### B3. The benchmark (C3) (4–5 days)

- ≥ 20 generated buildings: Manhattan and oblique, round halls, repeated doors, clutter.
- Degradation profiles: odometry freezes, late stamps, scale and bias, laser noise and dropouts.
- Metrics: walls, trajectory, and map use (Q4).
- Baselines:
  - ours: points only, `fuse`, `full`;
  - Cartographer;
  - post-hoc `walls.py`;
  - the raster envelope (Q6);
  - Occupancy-SLAM (joint poses and dense grid) if its code is available;
  - a lines-only, Manhattan-prior ablation (SoMaSLAM-like).

**MB3**
- One command regenerates and runs everything; the table is reproducible.
- Licences checked (only our generated data ships).

### B4. Real data (3–4 days, alongside B1–B3)

- OpenLORIS office (motion capture), corridor and home.
- Freiburg relations.
- One hand-drawn plan (intel or fr079).
- Magazino bags (consistency only).

**MB4**
- No trajectory regression (MB1's thresholds).
- Map use (Q4) on at least two real pairs (two sequences of the same place).
- The hand-drawn plan's wall metrics within 10 points of the sims', or the gap explained.

### B5. Writing (7–10 days)

- Figures: consistency maps, before / after walls, map-use tables, ablations; a video from the viewer.
- Related-work search repeated (R1).

**MB5**
- Draft complete; every number reproducible from the harness at a tagged commit.

## Track C: the product (after B)

- **Drawing structure:** junctions snapped (two walls → one corner), doors as openings, rooms as closed polygons from
  the free space (flood fill), DXF layers (outer, partitions, arcs, clutter, unverified). Room polygons can be checked
  against space partitioning (Fang et al. 2021).
- **Relocalization without a prior:** several scans or particles on the GPU. Every map fails single-scan relocalization
  in repetitive buildings (2–32 %).
- **Change over time:** primitives dated; split when witnesses disagree over time (the café's moved chairs); multi-session.

## Timeline (rough)

```
A0 ▏▏2d
A1   ▏▏▏▏4d
A2       ▏▏▏▏▏▏▏7d ── G1
A3              ▏▏▏▏▏▏▏7d ── the system works (≈ day 20)
B1                     ▏▏▏▏▏▏▏▏▏▏10d ── G2
B2                     ▏▏▏3d (parallel)
B4                     ▏▏▏▏4d (parallel)
B3                               ▏▏▏▏▏5d
B5                                    ▏▏▏▏▏▏▏▏▏▏10d
```

About 20 days to a working system, about 45 to a draft.

## Risks

Likelihood (L) and impact (I): low, medium, high.

| # | risk | L | I | mitigation | trigger |
|---|---|---|---|---|---|
| R1 | Concurrent work: online line-and-arc 2-D SLAM, prior-free self-checking, or joint pose-and-primitive optimization (Occupancy-SLAM, T-RO 2025, does it with a dense grid) | M | H | Repeat the search at G1, G2 and before writing. Lead with what is measured and hard to copy: verification by use (Q4), witnesses, arcs | a paper with the same claims → reframe |
| R2 | Wrong associations pull poses (the GPU loops did: office_ring 5.6 → 105 cm) | M | H | Only verified primitives; robust kernels; information only across walls; ablation "witnesses off" | any set worse by > 3 % at MA3 / MB1 → stop and inspect |
| R3 | Attribution is ambiguous: corridors, symmetric layouts, repeated doors | H | M | An explicit "unverified" verdict; never attribute along a degenerate direction | attribution < 80 % at MA2 |
| R4 | Real clutter: half of a café scan; CAD alone lost 12 % | H | M | The fused map is the matcher's map (prototype: 0 % lost); clutter labels (A1) | fused lost > 0 % at MA3 |
| R5 | Porting the extractor and associator to C++ takes longer than planned | M | M | Python sidecar first (`viz`); port only the verified set's evaluation (residuals), keep extraction in the sidecar if needed (primitives passed through the control channel) | A3 not done by day 25 |
| R6 | Loop closure weaker with CAD | M | M | Detection stays on points; CAD only verifies and refines | fused loop success < point map − 2 points |
| R7 | Arcs rare in real buildings | M | M | Arcs as a capability (sim plus mit-csail's round room), not the headline; one more real round space | < 2 real arcs by MB4 → "also supported" |
| R8 | Results hold in simulation only | M | H | OpenLORIS office (motion capture), Freiburg, a hand-drawn plan; Q4 on real pairs | MB4 shows no effect |
| R9 | Tuning on the test (Freiburg and the four sims were used during development) | H | M | Held-out worlds sealed at MA0; OpenLORIS office and Magazino unused until B4 | — |
| R10 | Runtime of association and re-verification | M | M | Incremental per closed submap; re-verify only moved submaps; worker thread | > +20 % at MA3 / MB1 |
| R11 | Baselines unavailable (SoMaSLAM, GAN-SLAM, Occupancy-SLAM code) | M | L | Ablations as proxies; cite published failures; the raster envelope (Q6) as the classical post-hoc baseline | — |
| R12 | Data licences (OpenLORIS CC BY-ND) | L | M | Ship only generated data and scripts that read the originals | before MB3 |
| R13 | Scope creep (drawing, relocalization, learned gate, GPU) | H | M | Track C only after B; gates decide | A2 not done by day 13 → cut B2 to sim only |
| R14 | Gains come from the front-end fix, not from CAD | M | M | Same front end in every comparison (the baseline includes `--degen-remap`) | — |
| R15 | The Q4 prototype's fused gains do not carry over into SLAM (offline map built from a finished run; online the map grows) | M | H | MA3 measures inside SLAM; if smaller, report both (localization mode vs online) | MA3 below the point map |

## Decisions already made (do not revisit)

- Extract per submap and merge; never use raw extraction as a map (Q1, Q4).
- The fused map, not CAD alone, is the matcher's map; loop detection stays on points (Q4).
- The degeneracy prior in every CAD-based estimate (Q4).
- Gradient-field ridges, not raster envelopes (Q6); arcs from accumulated submaps, not single scans (Q3).
- No GAN or raster restoration ([cad_learned.md](cad_learned.md)); no GPU batch refinement or GPU loop search as
  corrections; least squares, not evolution, for primitive parameters ([cad_optimizers.md](cad_optimizers.md)).
- Corridor motion from the wheels: done (`--degen-remap`), not a contribution.
