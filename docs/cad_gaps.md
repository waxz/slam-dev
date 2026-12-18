# The gap to a working CAD map (December 2026)

"Working" means five things. The CAD map:
1. is built online and consistent with itself;
2. localizes another run (no lost scans, accuracy at least the point map's);
3. supports loop closure at least as well as the point map;
4. exports a usable drawing;
5. does all of this on real data.

Each gap below rests on a measurement ([quick_tests.md](quick_tests.md): Q1–Q4; Q5 and the fused map below).

## Where it stands

| requirement | sim (hub, office_ring, rooms) | real (OpenLORIS café, mit-csail) | status |
|---|---|---|---|
| consistent map | raw extraction: spurious 12–37 %. Merged per stretch (C1): office_ring 2.3 %, hub 19 % (misplaced by the trajectory's 5 cm) | not measured (no plan) | **half**: C1 works offline; hub needs better poses (C2) |
| localizes another run | raw: lost 20–44 %, metres off. C1: 0 % lost, median 4.0–4.4 cm (point map 5.4–5.6). **Fused: 0 % lost, 4.2–4.4 cm, p95 11.8–12.6 cm (point map 17.0–17.4)** | C1: median 5.1 cm, but 12 % lost in clutter. **Fused: 0 % lost, median 4.9, p95 22 cm (point map 6.1 / 25 cm)** | **solved by the fused map** (offline prototype) |
| loop closure (window search) | C1 alone 58–64 %; **fused 72–74 %**; point map 70–76 % | C1 90 %, fused 90 %, point map 92 % | **fused ≈ point map**; CAD alone is weaker |
| relocalization without a prior | 2–32 % for every map (repeated rooms, four-fold symmetry) | 82–92 % (C1 best) | **open**, for every map type; needs several scans or particles |
| drawing | ends meeting another wall: 63 % (plan 64 %) in rooms, 39 % (plan 43 %) in office_ring | mit-csail: 257 pieces, median 0.8 m, no arcs, clutter included | **extraction yes; structure no** (no explicit corners, doors, rooms) |
| online | everything is offline (Python, fixed trajectory) | — | **not started** |

## The fused map (the result that changes the design)

The fused map uses the exact wall near a verified primitive (within 10 cm), and the points everywhere else (clutter,
structure no primitive explains). It keeps the CAD map's accuracy and the point map's robustness:

| | office_ring tracking / loop | hub tracking / loop | café tracking / lost |
|---|---|---|---|
| point map | 5.4 / 17.0 cm · 76 % | 5.6 / 17.4 cm · 70 % | 6.1 / 25.3 cm · 0 % |
| CAD merged (C1) | 4.4 / 9.8 cm · 58 % | 4.0 / 14.8 cm · 64 % | 5.1 / 31.2 cm · 12 % |
| **fused** | **4.4 / 11.8 cm · 74 %** | **4.2 / 12.6 cm · 72 %** | **4.9 / 22.4 cm · 0 %** |

Tracking is median / p95 against the truth in the map's frame; loop is success in the window search.

So the CAD map should not replace the point map: it should **upgrade the parts it has verified**, which is the
[cad_fusion.md](cad_fusion.md) design, now measured.

## The gaps, by what blocks "working"

| # | gap | evidence | work | size |
|---|---|---|---|---|
| 1 | **Online C1**: per-submap extraction in the submap's frame; association as submaps close; re-anchoring when the graph moves; versions | Q1 is offline, on a fixed trajectory, in the world frame | worker thread (≈ 0.1 s per submap); association on closed submaps; primitives stored relative to their submaps | 5–7 d (P3 + P5) |
| 2 | **Fused residuals in the matcher** (front end and loop verification) | fused map: best tracking, 0 % lost on real data | the matcher's residual chosen per point: primitive if within 10 cm of a verified one, otherwise the point map (each point once) | 3–4 d |
| 3 | **Clutter labelling** | rooms: 24 % of extracted length on boxes and columns; café: half the scan is clutter | primitives with free space on both sides, short and unsupported → clutter (stays in the point layer); later the learned gate | 2 d |
| 4 | **Arcs on real data** | mit-csail's round room: chains of 0.2–0.7 m, no arc; the Hough prototype finds it but also clutter circles | verification across gaps (P2) | 2–3 d |
| 5 | **C2: walls as landmarks** (poses) | hub keeps 19 % misplaced walls; C2 stand-in −22–28 % error | C++ landmark factors (P4) | 7–10 d |
| 6 | **Degeneracy-aware CAD localization** | without the odometry prior even the true plan fails along corridors | the prior along the weak direction (exists in the front end: `--degen-remap`; the localization mode needs it too) | 1 d |
| 7 | **Relocalization without a prior** | 2–32 % in repetitive worlds for every map | multi-scan or particle relocalization on the GPU (the one place the GPU search is useful) | 3 d |
| 8 | **Drawing structure** | ends meet as often as in the plan, but corners are not shared points; doors are gaps; no rooms | junction snapping (two walls → one corner), door openings as entities, rooms as closed polygons, DXF layers | 3–4 d |
| 9 | **Real-data evaluation** | no plan for any real log | OpenLORIS office (motion capture); one hand-drawn plan (intel or fr079); the Magazino bags | 3–4 d (P7) |
| 10 | **Change** | café: people and moved chairs | lifelong: primitives dated, split when they disagree over time (C1 "changed scene") | later |

## The shortest path to "working"

(Now Track A of [plan_cad_paper.md](plan_cad_paper.md), version 2.)

1. **Gap 3 + P1** (clutter labelling, exact segmentation), 3–4 days: clean inputs for C1.
2. **Gap 1** (online C1) with the live viewer layer, about 1 week: the CAD map built and verified as SLAM runs.
3. **Gap 2 + 6** (fused residuals, degeneracy prior), about 4 days. Gate: the Q4 protocol inside SLAM and in a
   localization mode; fused ≥ point map on every set.
4. **Gap 9** alongside: OpenLORIS office and a hand-drawn plan.
5. **Gap 5** (C2) and **4** (arcs), about 2 weeks: the paper's second claim.
6. **Gaps 8, 7, 10**: a professional drawing, relocalization, lifelong; after the core works.

Steps 1–3 (about 2.5 weeks) give a working system: an online, verified CAD map that localizes and closes loops at
least as well as the point map, with better accuracy, on simulated and real data. Steps 4–5 make it a paper; step 6
makes it a product.

## Scripts

- `scripts/bench/q4_localize_on_map.py`: map use; `--maps` picks maps, including "fused (C1 + points)".
- `scripts/bench/q5_wall_topology.py`: the share of wall ends that meet another wall, against the plan.
