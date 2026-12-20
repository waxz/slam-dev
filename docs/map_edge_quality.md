# Wall edges in the point map: thick and broken. Does it matter for localization? (evaluation, December 2026)

The viewer shows walls as bands of scattered 1 cm points, several centimetres wide and with gaps. The question: how to
make the edges thin and continuous, and does that improve localization accuracy? Measured on aces (`slam.tum`,
Freiburg log: SICK, 180 beams at 1°, ranges rounded to 1 cm). Scripts:
`/tmp/claude-1000/s/696032926316/scratchpad/edge/{thickness.py,variants.py}` (scratch).

## 1. What the viewer draws

`ev_submap` (`cpp_frontend/ct_kfmap.hpp`) sends the **raw keyframe scans, every 6th beam, rounded to 1 cm**, placed at
the keyframe poses. It is the union of single scans, not a fused surface. The localizer does not use these points as
drawn: its `VoxelMap` keeps per-voxel means and covariances (GICP). So the picture shows sensor noise that the matcher
averages away. The pale free area is a 20 cm grid, hence its staircase edge a few cells short of the wall.

## 2. Where the thickness comes from

Per wall patch (radius 15 cm, line-like, ≥ 4 scans): the spread of points along the normal, split into
**within-scan** (one scan's points around their own mean: sensor) and **between-scan** (the scans' mean offsets:
pose error and per-view bias).

| | p50 | p90 |
|---|---|---|
| total sd | 16.8 mm | 18.7 mm |
| within-scan sd (sensor) | **16.3 mm** | 18.3 mm |
| between-scan sd (pose / view) | **9.1 mm** | 11.9 mm |

| range | within-scan sd | between-scan sd (patch p50) |
|---|---|---|
| 0–1 m | 19.0 mm | – |
| 1–2 m | 15.6 mm | 7.8 mm (0–2 m) |
| 2–4 m | 12.4 mm | 9.2 mm |
| 4–6 m | 10.6 mm | 10.9 mm |
| 6–12 m | 14.4 mm | 14.2 mm |

- **The band is mostly the sensor:** ~16 mm sd per beam (SICK LMS ±15 mm class, plus 1 cm rounding), i.e. a visible
  band of ±3 sd ≈ 8–10 cm. No pose correction makes a raw-point band thinner than that.
- **The pose part is 9 mm and grows with range** (7.8 → 14 mm): a small heading error times the lever arm. This is the
  part that is a real map error, and the part a map optimizer can reduce.
- Near-range beams are noisier (19 mm under 1 m); incidence angle matters little on this log (12–15 mm across bins).
- **Gaps:** beams land every 6.4 cm on the wall (p50), 55 cm at grazing incidence (p90); the viewer then drops 5 of 6
  beams. Most of the discontinuity is display decimation and beam spacing, not missing data.

## 3. Does a thinner wall localize better? (`loc_eval`, 369 held-out scans, 8 restarts at 5 cm / 2°)

Map = the even scans; test = odd scans (always raw). Only the map points change.

| map | sigma weak p50 / p90 (mm) | ambiguous | offset p50 / p90 (mm) | yaw offset p50 (mdeg) |
|---|---|---|---|---|
| raw points | 6.31 / 10.09 | 3.3 % | **10.8** / 41.0 | **81** |
| thinned: points projected onto the local line (MLS, r = 25 cm; 77 % moved) | **6.05** / 10.12 | 3.5 % | 12.4 / 40.4 | 97 |
| 5 cm voxel centroids, ≥ 2 hits (as `map_export` default) | 7.05 / 10.41 | **6.2 %** | 13.1 / 42.3 | 89 |
| raw + 1.5 cm extra noise | 6.51 / 10.10 | 4.3 % | 10.9 / 43.9 | 83 |

- **Wall thickness from sensor noise is not what limits localization here.** Adding 1.5 cm more noise to every map
  point changes the offset by 0.1 mm: the GICP map already averages hundreds of hits per wall.
- **Thinning makes the localizer more certain and less consistent.** MLS lowers sigma (6.31 → 6.05 mm) but the offset
  to the trajectory grows (10.8 → 12.4 mm, yaw 81 → 97 mdeg): it rounds corners and door jambs, the features that
  pin the pose, and moves points by a smoothing radius that is wider than the pose error. The same trap as before:
  sharper and more confident ≠ more accurate.
- **5 cm voxel centroids are worse on every column** (ambiguous scans doubled). Part of this is the localizer's own
  voxel covariance estimate getting fewer points, but it is a warning for `map_export`'s default
  `--voxel 0.05 --voxel-min 2` when the consumer is an ICP/GICP localizer: check the exported map with `loc_eval`.
- Caveats: aces has no ground-truth trajectory, so "offset" is consistency with our own SLAM trajectory (which was
  built from raw scans and may favour the raw map slightly); one log. The decisive rerun is in the simulator built
  from a map (`map_sim`, exact truth), and on Stata.

The aces localization problems are elsewhere: 3.3 % of scans are ambiguous (restarts converge > 1 cm / 0.1° apart),
and the offset p90 is 41 mm. Those are corridor degeneracy and the between-scan (pose) error, not edge scatter.

## 4. What to do, by goal

| goal | do | not |
|---|---|---|
| localization accuracy | reduce the **between-scan** part: multi-view alignment that minimises wall thickness over the **poses** (`--map-opt` is this; extend it with an eigenvalue / entropy cost over all keyframes, BALM-style); range-dependent beam sigma in the matcher and the voxel covariances | delete or move points to make walls thin |
| a thin, continuous wall for display and CAD | draw a **fused** surface: per-cell line fit with covariance (total least squares), or a ridge on the hit-density field with sub-pixel position (Steger), or a TSDF / SDF zero crossing; show raw points only on demand | MLS / learned denoising of the stored map |
| the exported map (AMCL, NDT, ICP) | a sub-cell representation: SDF / line-per-cell (Fu et al. report ~5 mm localization with a line-fitted 2-D SDF), or points at 1–2 cm; validate each export with `loc_eval` | 5 cm centroids without a check |
| gaps | the fused representation fills along-wall gaps; the viewer could draw every beam at low zoom cost (`j += 6` in `ev_submap`) | interpolate fake points |
| noise outliers (isolated spikes, mixed pixels) | the existing `map_clean` isolated rule; a range / incidence noise model | |

## 5. The research, by field

**Point-cloud processing (denoising).** PointCleanNet (Rakotosaona et al., CGF 2019/20: outlier classifier + per-point
offsets), Score-based denoising (Luo & Hu, ICCV 2021: gradient ascent on a learned score of the noisy distribution),
Total Denoising (unsupervised: denser neighbourhoods are more likely on the surface). All target dense 3-D object scans
and optimise closeness to a clean surface. On our maps they would do what MLS did: thinner walls, rounded corners. Low
value for localization; possible for display.

**Lidar mapping (pose refinement by crispness).** BALM (Liu & Zhang 2021): bundle adjustment that minimises the
smallest eigenvalue of each plane / edge's point covariance, i.e. wall thickness, **over the poses**, with the
features solved in closed form. 2-D analogue: the smallest eigenvalue per wall patch over all keyframes. This attacks
the 9 mm between-scan part, the only part that is a map error.

**Information / entropy.** Sheehan, Harrison & Newman (self-calibration of a 3-D laser, IJRR 2012): Rényi quadratic
entropy of the cloud as "crispness", minimised over calibration parameters. Mean Map Entropy (Droeschel & Behnke; Razlaw
et al., ECMR 2015): a no-ground-truth map quality score (our `map_quality.py` reports it). CorAl (2021): entropy to
check whether clouds are aligned. Rule from all of them: minimise entropy over **parameters that explain the data**
(poses, calibration), not over the points themselves; deleting or moving points always lowers entropy and is a gamed
objective (section 3, MLS row). Learned compression for the task: Wei et al., *Learning to Localize Through Compressed
Binary Maps* (CVPR 2019): loss = localization loss + λ · entropy (code length) of the map, trained end-to-end; the
template for a map that is small *and* localizes well (see [map_learned_optimizer.md](map_learned_optimizer.md)).

**Computer vision (edges from rasters).** Steger's unbiased curvilinear-structure detector (PAMI 1998): line position
and width at sub-pixel accuracy from Gaussian derivatives, with the smoothing bias removed; junction linking. Applied to
the hit-density image (`walls.py --mode field` already builds one), it gives a thin, continuous, unbiased centreline
and a per-point width (= the uncertainty to store). 2-D SDF maps (Fossel et al. IROS 2015; Daun et al. SSRR 2019; Fu et
al. 2021, line fit per cell) are the mapping-side version of the same idea.

## 6. Next steps

1. Rerun section 3 in the `map_sim` world (exact truth) and on Stata; add a fused-line map and an SDF map as variants.
2. A 2-D BALM term in `--map-opt` (thickness per wall patch over keyframe poses); success = between-scan sd and
   `loc_eval` offset down, Freiburg relation error not worse.
3. Range-dependent beam sigma (19 mm near, 11 mm at 4–6 m on aces) in the matcher and the voxel covariances.
4. Viewer: draw the fused centreline (from `walls.py` ridge / cell lines) with raw points as a toggle.
5. `map_export`: check the 5 cm voxel default with `loc_eval`; offer a 2 cm or SDF export.

## References

- Liu, Zhang: *BALM: Bundle Adjustment for Lidar Mapping*, RA-L 2021, [2010.08215](https://arxiv.org/abs/2010.08215).
- Sheehan, Harrison, Newman: *Self-calibration for a 3D laser*, IJRR 2012 ([ORA](https://ora.ox.ac.uk/objects/uuid:ee597eb3-b687-490f-be52-204e50447eb6)).
- Razlaw, Droeschel, Holz, Behnke: *Evaluation of registration methods for sparse 3D laser scans*, ECMR 2015 (MME);
  Adolfsson et al.: *CorAl*, [2109.09820](https://arxiv.org/abs/2109.09820).
- Wei et al.: *Learning to Localize Through Compressed Binary Maps*, CVPR 2019, [2012.10942](https://arxiv.org/abs/2012.10942).
- Rakotosaona et al.: *PointCleanNet*, CGF 2020, [1901.01060](https://arxiv.org/abs/1901.01060); Luo, Hu:
  *Score-Based Point Cloud Denoising*, ICCV 2021, [2107.10981](https://arxiv.org/abs/2107.10981).
- Steger: *An Unbiased Detector of Curvilinear Structures*, IEEE PAMI 1998.
- Fossel et al.: *2D-SDF-SLAM*, IROS 2015; Daun et al.: *Large Scale 2D Laser SLAM using TSDF*, SSRR 2019; Fu et al.:
  *Improved Signed Distance Function for 2D Real-time SLAM and Accurate Localization*, [2101.08018](https://arxiv.org/abs/2101.08018).
