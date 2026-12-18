# Simulator, wall extraction, sources

## Simulator (`scripts/sim2d.py`)

A 2-D laser and odometry simulator driven by files, numpy only.

```
python sim_envs/make_envs.py                                  # the example environments
python scripts/sim2d.py sim_envs/office_ring.json /mnt/disk-1/datasets/slam_sim/office_ring \
    --set lidar.fov_deg=180 lidar.beams=361 odom.freeze_prob=0.01
```

- **Environment** (`sim_envs/*.json`): `walls` (structure, the ground truth for wall extraction), `arcs`
  (`[cx, cy, r, a0, a1]`, curved walls, counter-clockwise in degrees), `obstacles` (clutter: seen by the laser, not
  structure), `route` (waypoints), `laps`, `about`. Examples: `rooms` (three rooms, boxes), `office_ring` (a 2.4 m ring
  corridor around offices, two laps and a visit), `corridor` (60 m, nearly featureless), `hub` (corridors meeting at a
  round hub of radius 4 m inside a square ring, as in aces).
- **Configuration** (`--config cfg.json`, `--set section.key=value`):
  laser `fov_deg, beams, range, sigma, rate_hz, sweep, dropout, outlier`;
  robot `speed, turn_rate_deg, start_heading_deg`;
  odometry `sigma_trans, sigma_rot, sigma_rot_per_m, scale_error, gyro_bias_deg_s, jitter_ms, freeze_prob`;
  `seed`, `laps`. The robot turns in place towards each waypoint, then drives; the sweep moves with it (deskewing
  matters); odometry noise grows with distance and turning; freezes hold the translation for 2–4 scans, then catch up.
- **Output**: `scans_odom_imu_bt.bin` (the SLAM input), `gt.tum` (true pose at each scan), `env.json`,
  `config.json`, `meta.json`. The run manager lists every directory under `/mnt/disk-1/datasets/slam_sim`
  (`SLAM_SIM_DIR`) as a simulation source, scored on its ground truth (ATE) and its walls.

## Wall extraction (`scripts/walls.py`)

Stage B of the parametric (CAD-style) map: lines and arcs from a SLAM map.

```
python scripts/walls.py <scans.bin> <trajectory.tum> <out_dir> [--env env.json --gt gt.tum] [--mode field|lines] [--snap]
```

Two modes. **`--mode field`** (the default): lines and arcs from the map's gradient field.

1. The density field: the deskewed map points counted on a 2.5 cm grid, smoothed (Gaussian, 3 cm).
2. Wall-centre points: at each cell the Hessian gives the normal (its most negative eigenvalue: across a wall); a cell
   is on the ridge when it is a maximum along that normal (non-maximum suppression), its point at the peak of a
   parabola through the three samples (sub-cell). A threshold of 3 points per 5 cm of wall.
3. Chains: ridge points within 8 cm whose walls run the same way, walked in order.
4. Split and fit, by comparing models: an arc when it explains the points clearly better than one line or better than
   a corner (and is at least 1 m long, 30° wide, radius 0.5–25 m: smoothing rounds every corner, and a rounded
   corner fits a small arc); else a line or a corner within tolerance; else split at the point farthest from the
   chord. Tolerances scale with the map's noise (the ridge points' scatter about their local line).
5. Circles completed (hypothesise and verify): the arcs of one circle refitted together to every ridge point near it;
   its angular runs become its arcs, and line pieces lying on it are dropped.
6. Lines merged and arcs refitted to the raw points in their band (thickness from them).

**`--mode lines`**: lines only:

1. The map: every scan's beams at the trajectory's poses, each beam at the pose of its own time (deskewed).
2. Occupied 5 cm cells; per cell the local line direction and how line-like it is (PCA of a 25 cm neighbourhood).
3. Dominant directions: peaks of the direction histogram (mod 180°), refined to their cells' mean direction.
4. Walls along the dominant directions: cells of that direction projected on its normal, the offset histogram's peaks
   (one wall line each), cut at gaps (doors). Other directions by region growing. Collinear pieces merged.
5. Each segment refitted to the raw points in its 5 cm band; its thickness is the 5–95 % spread of their offsets (a
   doubled wall: > 8 cm). `--snap` turns walls within 4° of a dominant direction onto it.

Metrics: segments, length, median thickness, doubled length, share on the dominant axes; with a simulation's floor plan
(the map placed in the world by the rigid fit of the trajectory on the ground truth; only the walls the laser saw):
coverage of the true walls, length on true walls / obstacles / nothing, offset and angle error.
Outputs: `walls.json`, `walls.svg`, `walls.dxf` (LINE and ARC entities, layer WALLS, metres).

Field mode, true poses: rooms 88 % of the true walls found, corridor 97 %, office_ring 87 %, hub 99 % with its 4 arcs
(centre and radius within 0.06 cm); offsets 0.9–1.4 cm. On aces (real data) the hub's four quadrants come out as arcs
of one circle (radius 3.9–4.0 m, centres within 4 cm of each other).

Lines mode:

| SLAM poses | coverage | precision (+ obstacles) | spurious | offset | thickness | doubled |
|---|---|---|---|---|---|---|
| rooms | 88 % | 78 % (+ 22 %) | 0 % | 1.1 cm | 2.8 cm | 0 % |
| corridor | 91 % | 97 % | 4 % | 1.5 cm | 3.2 cm | 4 % |
| office_ring (SLAM fails: 1.5 m ATE) | 11 % | 10 % | 90 % | 3.0 cm | 4.1 cm | 23 % |

With the true poses: offset 1.0–1.1 cm (the simulated 1 cm range noise), angle error ≤ 0.03°, nothing spurious.

## Sources in the viewers

A source is where the data comes from; what runs on it follows from its kind: a **log** (recorded sensor data) and a
**simulation** run SLAM; a **record** (a finished run's events or an exported record) is replayed. The viser example's
Run tab picks the source; the Simulator tab edits environments (preview, upload) and the laser / robot / odometry
settings and generates a simulation source; the Map tab extracts and scores the walls of the shown run and downloads
them as SVG or DXF.
