# OpenLORIS-Scene

Lifelong SLAM data from a wheeled service robot (Shi et al., ICRA 2020, [1911.05603](https://arxiv.org/abs/1911.05603)):
a Hokuyo UTM-30LX laser, wheel odometry, RealSense cameras and IMUs; office, corridor, home, cafe and market scenes.
Licence CC BY-ND 4.0 (any use, including commercial; no redistribution of derived datasets). Hosted on
[Hugging Face](https://huggingface.co/datasets/shixuesong/openloris-scene) since December 2025 (the Google Drive links
are gone).

## Download and conversion

| archive (Hugging Face `rosbag/`) | size | sequences |
|---|---|---|
| `cafe1-1_2-rosbag.tar` | 6.7 GB | cafe1-1 (57 s, 26 m), cafe1-2 (90 s, 34 m) |
| `office1-1_7-rosbag.tar` | 9.3 GB | office1-1 … 1-7 (ground truth by motion capture) |
| `corridor1-3_5-rosbag.tar`, `corridor1-1_2-rosbag.tar` | 11.1, 16.2 GB | corridor1-1 … 1-5 |
| `home1-1_5-rosbag.tar` | 16.4 GB | home1-1 … 1-5 |
| `market1-*.bag` | 9.7–13.9 GB each | no laser in the standard bags |

`package/groundtruth.zip` (11 MB) has every sequence's ground truth (`per-sequence/<seq>/groundtruth.txt`, TUM).

```
cd /mnt/disk-1/datasets/openloris && tar xf cafe1-1_2-rosbag.tar -C cafe
python scripts/openloris_reader.py cafe/cafe1-1.bag cafe1-1      # -> scans_odom_imu_bt.bin, gt.tum, gt_mount.tum
```

The bags (ROS1, read with `rosbags`, no ROS needed): `/scan` (frame `laser`, 40 Hz, 720 beams over 180°, 0.25°, a
12.5 ms sweep, range to 60 m), `/odom` (`base_odom -> base_link`, 20 Hz), `/gt` (tf `gt_map -> base_link` at the scan
stamps; the same as `groundtruth.txt`), `/tf_static` (`base_link -> laser`: 0.144, -0.096 m, 0.1°).

**The ground truth's frame.** It comes from offline laser SLAM on these scans and is labelled `base_link`. Our laser
trajectories agree with it as given far better than with it moved by the mount (cafe1-1 front end: 5.5 cm against
22 cm), so it is in effect the laser's pose: `gt.tum` is as given, `gt_mount.tum` the moved version.

## Results (cafe)

Trajectory error RMSE after a rigid fit, against `gt.tum`:

| sequence | odometry | front end | SLAM |
|---|---|---|---|
| cafe1-1 | 12.0 cm | 5.5 cm | **4.8 cm** |
| cafe1-2 | 34.4 cm | 6.6 cm | **5.5 cm** (5 loops) |

Configuration: `--slam --lc-adaptive --lc-degenerate --lc-free-side --rescue 3 --odom-stall 2 --odom-seed 0.1
--kp g_sig_turn=0.03 --lc-bnb` (Ceres); about 1 ms per scan.

Published for "cafe" (2DLIW-SLAM, [2404.07644](https://arxiv.org/abs/2404.07644), absolute trajectory error RMSE):
2DLIW-SLAM 17.0 cm, Cartographer 17.6 cm, GMapping 17.4 cm, ORB-SLAM3 16.4 cm. Not the same protocol: which cafe
sequence(s), their alignment and their reference frame are not stated; read it as an order of magnitude.

**Not with `--odom-tau`.** The timing-jitter prior (and the heading search it triggers) suits the CARMEN logs, whose
odometry runs up to 180 ms late. This robot's odometry is timely; the prior only weakens the heading, and in a tight
turn (cafe1-2, t = 28 s, 35°/s with walls 1 m away) the front end spun: with it, 82 cm (cafe1-1) and 232 cm (cafe1-2).
The viewers' run manager leaves `--odom-tau` and `--rot-search` out for OpenLORIS and simulated sources.

The wheel odometry here under-reads distance by 2–3 % (against the ground truth); the front end's odometry prior
follows it partly (front end 0.990–0.996 of the true distance). `--odom-calib` does not find it (it calibrates against
the scan matching, which the prior pulls towards the odometry).
