# Datasets: in use and for future tests

## In use

| data | sensors | reference | where | notes |
|---|---|---|---|---|
| Freiburg logs (intel, aces, mit-killian, mit-csail, fr079) | 2-D laser (180°), wheel odometry, CARMEN | manually verified relations (Kümmerle et al. 2009) | `/mnt/disk-1/datasets/freiburg` | the benchmark: [benchmark.md](benchmark.md) |
| OpenLORIS-Scene cafe1-1, cafe1-2 | 2-D laser (UTM-30LX, 40 Hz, 180°), wheel odometry, cameras, IMU | ground truth (offline laser SLAM) | `/mnt/disk-1/datasets/openloris` | [openloris.md](openloris.md); office (motion capture), corridor, home still to download |
| simulator (`scripts/sim2d.py`): rooms, office_ring, corridor, hub | any 2-D laser / odometry model | exact trajectory and floor plan (walls, arcs) | `/mnt/disk-1/datasets/slam_sim` | [simulator_and_walls.md](simulator_and_walls.md) |

## Cartographer's public data (for future tests)

Listed at <https://google-cartographer-ros.readthedocs.io/en/latest/data.html>: 88 ROS1 bags in five groups, hosted at
`https://storage.googleapis.com/cartographer-public-data/bags/<group>/<file>` (links checked December 2026: they
resolve). **No ground truth** for any of them (the page mentions none), so they test robustness, map quality and
speed, not accuracy against a reference. Licences: the backpacks and MiR, Apache 2.0 (The Cartographer Authors); PR2, a
BSD-style Willow Garage licence; Magazino, see the cartographer_magazino repository's `LICENSE`.

| group | sensors | size | what it would test for us | value |
|---|---|---|---|---|
| **2D backpack, Deutsches Museum** (`backpack_2d/`, 56 bags) | IMU, a horizontal 2-D lidar, a vertical push-broom lidar; **no odometry** | 38–613 MB each, 149–2376 s; floors OG / EG / UG | SLAM without odometry (handheld: walking motion, tilt) on large, cluttered museum halls; many revisits of the same floors over 2014–2016 (multi-session, lifelong); the walls metrics without ground truth (thickness, doubled walls); speed against Cartographer's own published runs | **high**: the standard demo set, long and hard; our gap is no IMU fusion and no odometry |
| **3D backpack** (`backpack_3d/`, 25 bags) | IMU, two VLP-16 (horizontal, push-broom) | 231 MB – 25 GB | 3-D; only via a 2-D slice of the horizontal VLP-16 | low (not our sensor) |
| **MiR** (`mir/landmarks_demo_uncalibrated.bag`) | MiR100 robot, a webcam for landmarks; lidar / odometry not described | 41.7 MB, 180 s | a small wheeled-robot bag; landmarks (Cartographer's landmark input) | low–medium: a quick smoke test |
| **PR2, Willow Garage** (`pr2/`, 65 bags, 2011) | PR2 (base laser, tilting laser, odometry); the page gives no sensors or sizes (a bag is about 3.9 GB) | about 250 GB in all | **long-term (lifelong) mapping** of one office over six weeks (Mason & Marthi, IROS 2012; Mason, Marthi, Parr, ICRA 2014) | medium–high for lifelong and multi-session; large |
| **Magazino** (`toru/hallway_return.bag`, `hallway_localization.bag`) | Magazino TORU robot (laser, odometry; not described on the page) | 102.8 MB (350 s), 40.4 MB (137 s) | a hallway there and back (a corridor revisit, our weak case); pure localization in a saved map | **high per byte**: small, a corridor, a localization run |

**Recommended first picks.**

1. `toru/hallway_return.bag` (103 MB) and `toru/hallway_localization.bag` (40 MB): a wheeled robot in a hallway, a
   revisit, then localization against the map. The corridor case and a localization mode.
2. `backpack_2d/b0-2014-07-11-10-58-16.bag` (38 MB, 149 s, the smallest) and `b2-2016-04-05-14-44-52.bag` (94 MB,
   360 s): the backpack without odometry; needs a constant-velocity or IMU-driven prediction (`--odom none`-style input
   and IMU yaw rate). Then a long one, e.g. `b2-2015-04-28-13-17-23.bag` (613 MB, 2376 s), for scale.
3. Two or three PR2 bags (about 4 GB each) for multi-session work later.

**How to score without ground truth.**

- Map self-consistency: the walls metrics (`scripts/walls.py`: thickness, doubled walls, axis share) and duplicated
  walls across submaps.
- Revisit consistency: the same place seen in two passes (relative pose between passes from a scan-to-map match on the
  final map; the "early-late" check used on mit-csail).
- Multi-session: bags of the same floor merged; their maps' overlap.
- Speed: cycle time at the sensor rate, against Cartographer's published real-time factors.

**What a reader needs.** ROS1 bags, read with `rosbags` (as `scripts/openloris_reader.py`). Topic names and frames
differ per group and are not on the page: inspect each bag first (`/horizontal_laser_2d`, `/imu`, `/vertical_laser_2d`
are the backpack's topics in Cartographer's demo launch files; to be checked). The backpack has no odometry: the input
file's odometry would be the IMU-integrated yaw with zero translation, or constant velocity.
