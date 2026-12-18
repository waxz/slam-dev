# Structure in lidar SLAM: lines, walls, polygons, floor plans (review, December 2026)

What has been done with structural (CAD-style) maps in lidar SLAM, and what it means for ours: a point map and a
parametric line / arc map built together, both used in the front end and the back end (see [../cad_fusion.md](../cad_fusion.md)).
A targeted search (twelve queries) and four papers read in full; not a systematic review. Local PDFs (arXiv only) in
`docs/papers/pdf/` (not kept in the repository).

## The work found

| work | sensor | map | front end | back end | points and structure together |
|---|---|---|---|---|---|
| 2DLIW-SLAM ([2404.07644](https://arxiv.org/abs/2404.07644)) | 2-D lidar, IMU, wheels | probability grid as output; lines for odometry only | lines grown per scan (angle test, non-maximum suppression, least squares); residual = both endpoints' distance to the matched line, with IMU and wheel terms over a sliding window | loops from corners (pairwise distance and angle descriptor) | no: lines are not kept as a map |
| SoMaSLAM ([2409.15736](https://arxiv.org/abs/2409.15736)) | sparse ranges (4–11 beams) | line landmarks (ρ, θ) only | point-to-landmark residual | soft Manhattan: wall pairs pushed towards kπ/2, error on one angle, information ∝ the two walls' lengths; created only for near, significant, recent pairs, not repeated; g2o LM | no: the landmarks are the map |
| S-Graphs / S-Graphs+ ([2202.12197](https://arxiv.org/abs/2202.12197), [2212.11770](https://arxiv.org/abs/2212.11770)) | 3-D lidar | wall planes, rooms, floors: a layered factor graph | planes from scans | walls tied to rooms and corridors | planes (3-D) |
| Floorplan-SLAM ([2503.00397](https://arxiv.org/abs/2503.00397)) | stereo camera | points and planes; the floor plan chosen by binary linear programming over wall candidates | point and plane features | multi-session, plane landmarks | points and planes coexist (camera) |
| ERPoT ([2409.14723](https://arxiv.org/abs/2409.14723)) | 3-D lidar, flattened to a 2-D scan | prior polygon map (0.28 MB on KITTI 00) | point-to-vertex and point-to-edge residuals | none (localization) | polygons only; 13 cm mean error |
| DeCOD ([2609.36753](https://arxiv.org/abs/2609.36753)) | 3-D lidar, tunnels and pipes | submaps, cross-section boundaries | (odometry from other systems) | boundary factors: position along the passage and its axis; strict acceptance (few, reliable factors) | the corridor problem |
| Boniardi et al. (IROS 2017, RAS 2019) | 2-D lidar | a CAD floor plan and a pose graph built online | — | the graph aligned to the plan | the plan is given; symmetric plans are ambiguous |
| PolySLAM / PolyMap (Dichtl) | 2-D lidar | polygons | — | — | polygons only |
| grid + line map (COB 2003) | sonar | grid and lines built together | both | — | an early hybrid |
| line / arc extraction: Nguyen et al. 2005, Xavier et al. 2005, maximum-likelihood polylines ([1910.10711](https://arxiv.org/abs/1910.10711)) | 2-D lidar | — | split-and-merge, iterative end-point fit; lines and arcs (Xavier) | — | extraction only |
| learned 2-D scan labelling: DROW ([1603.02636](https://arxiv.org/abs/1603.02636)), DR-SPAAM ([2004.14079](https://arxiv.org/abs/2004.14079)), Semantic2D ([2409.09899](https://arxiv.org/abs/2409.09899)) | 2-D lidar | — | per-beam labels (1-D networks; Semantic2D: a real labelled 2-D lidar dataset) | — | |
| floor plans from point clouds: HEAT, RoomFormer ([2211.15658](https://arxiv.org/abs/2211.15658)) | 3-D point clouds as density maps | room polygons | — | — | offline |

Numbers to keep in mind: SoMaSLAM on the Freiburg logs with 11 of 180 beams (Kümmerle-style mean error): aces 4 cm,
intel 9 cm, mit-killian 7 cm (ours with full scans: 3.5, 1.5, 2.8 cm); a different setting, not a comparison.
2DLIW-SLAM on OpenLORIS (absolute trajectory error RMSE): office 6.0 cm, home 11.5, cafe 17.0, corridor 12.6 cm
(Cartographer 9.6, 11.4, 17.6, 12.9; GMapping 6.3, 11.1, 17.4, 14.5).

## What to take

- Per-scan segments (2DLIW-SLAM, split-and-merge): cheap, from the ordered beams; the endpoint-to-line residual.
- Soft structural priors with SoMaSLAM's rules: encourage, do not force; weight by wall length; only near, significant
  pairs; no duplicates.
- Corridor boundaries (DeCOD): doors, joints, alcoves constrain the position along a featureless corridor; accept
  strictly.
- Matching against a parametric map works (ERPoT): point-to-edge and point-to-vertex residuals.
- Walls into rooms (S-Graphs): a layer above walls, a strong loop cue.
- Keep the point map (Boniardi): floor plans are symmetric and miss clutter; points disambiguate.
- Consolidate globally by selecting walls among candidates (Floorplan-SLAM, binary linear programming).
- Validate a per-beam classifier trained in simulation on real labelled scans (Semantic2D).

## What is new in our design (as far as found)

1. Fused residuals: each point uses a primitive or the point map, never both (others use one map, or add the costs).
2. The point map's support decides a primitive's trust (demotion), and disagreement between submaps' copies of a wall
   triggers loop searches.
3. Arcs as primitives, from the gradient field.
4. Wall-level ground truth from the simulator, besides trajectory error.
