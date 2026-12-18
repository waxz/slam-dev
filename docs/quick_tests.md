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

## What changes in the plan

- **C1: extraction per submap, then merge.** Q1 shows this, not a better whole-map extractor, is the way to clean the map.
- **G1 and G2 look reachable.** office_ring meets G1 already. Hub needs C2, and the C2 stand-in meets G2's 20 % on hub
  and office_ring.
- **Arcs are a real capability gap.** The "why others cannot" argument now rests on measurements (Q3), not citation
  only.
