# lio: 3-D lidar-inertial SLAM on fastmq

Design and milestones: [docs/lio_design.md](../docs/lio_design.md). Status: **L0** (recordings and replay) and **L2** (front-end diagnostics,
recorder, web UI) done; **L1** (`lio_ref`, FAST-LIO2 without ROS, in `~/dev/lio_ref`) built and checked: ATE 0.0705 m on Newer College quad-easy, as published.

```
cmake -S lio -B lio/build && cmake --build lio/build -j            # loader3d (needs a fastmq checkout next to slam-dev)
pip install rosbags fastmq numpy                                    # the Python tools (fastmq: pip install ~/dev/fastmq)

python lio/tools/lid.py convert <bag> <out.lid>                     # ROS 1 .bag, ROS 2 directory or .mcap -> LID1
python lio/tools/lid.py info <file.lid>                             # metadata and the checks made while converting
lio/build/loader3d <file.lid> --prefix lio --speed 1                # replay over fastmq (--speed 0: as fast as taken)
python lio/tools/lid.py play-bag <bag> --prefix lio --speed 1       # or the bag, decoded live (same topics)
python lio/tools/lid.py check <file.lid> --prefix lio               # receive a replay, compare with the file
python -m pytest lio/tests

# accuracy: a front end on a recording, against ground truth (Newer College 2021, see docs/lio_design.md section 6)
python lio/tools/lid.py convert quad-easy.bag quad-easy.lid --lidar /os_cloud_node/points --imu /os_cloud_node/imu \
    --extrinsics extrinsics_ncd2021.json                            # the bag has no /tf_static
python lio/tools/eval_ref.py quad-easy.lid gt-nc-quad-easy.csv --config ~/dev/lio_ref/config/os0_128.yaml --out eval/qe --runs 3
python lio/tools/ate.py traj.tum gt.csv --interp [--T-est-gt ...] # ATE / RPE alone

# diagnosis: why an estimate fails (docs/glim_lessons.md, the stairs root cause)
python lio/tools/checkup.py rec.lid                                # first: is the recording fit? ok / warn / FAIL, no ground truth needed
python lio/tools/diagnose.py audit rec.lid [--gt gt.csv]            # timing, IMU health, IMU-lidar clock and rotation from the data
python lio/tools/diagnose.py explain rec.lid gt.csv est1.tum est2.tum [--state state.csv ...] --plot why.png
python lio/tools/analyze.py lio/cases/ncd_stairs.json --out <dir>  # the whole root-cause workflow: <dir>/report.md (docs/diagnosis.md)
python lio/tools/gap.py lio/cases/gap_ncd_math_hard.json --out <dir>  # the gap between two working systems
python lio/tools/events.py rec.lid [--run runs/<id>] [--gt gt.csv] [--scene scene.npz]  # events: sudden changes and warnings (the web UI's Events tab)
```

| file | what |
|---|---|
| `include/lio_msgs.hpp` | the topics (`PREFIX.meta`, `.lidar`, `.imu`, `.odom`, `.ctl`; a front end's `OUT.odom`, `.scan`, `.diag`) and their message structs, `LioDiag` |
| `include/lid_file.hpp` | the LID1 recording format (memory-mapped reader) |
| `src/loader3d.cc` | replay: stamp-paced, back-pressure, pause / resume / speed / stop on `PREFIX.ctl` |
| `tools/lid.py` | converter, live bag player, reader, replay check, `parse_diag` (Python, `rosbags`: no ROS) |
| `tools/ate.py`, `tools/eval_ref.py` | ATE / RPE against ground truth; run a front end on a recording and score it (L1) |
| `tools/analyze.py`, `cases/` | root-cause analysis from a case file (recording, ground truth, controls, eval_ref runs): audit, accuracy, localise, describe, attribute, configuration against the data, differential runs, causes per system; writes a report ([docs/diagnosis.md](../docs/diagnosis.md)) |
| `tools/events.py` | events in a recording and a run: IMU (jolt, fast turn, gap, saturation), lidar (frame gap, point drop, scene change, weak geometry), wheel odometry (jump, stall, gap), the estimate (pose / rotation jump, speed spike, the front end's flags, σ jump), drift onsets against ground truth; robust thresholds (median + k·MAD) |
| `tools/checkup.py` | the check before any tuning: stamps, gaps, time per point, units, gravity, saturation, rest at the start, clock offset and rotation of the IMU against the lidar; `--plant` puts a known defect in ([guide](../docs/cookbook/30-troubleshooting.md)) |
| `tools/diagnose.py` | `audit` (the recording), `scene` (per-frame geometry from the scans: degeneracy, vertical information), `explain` (where and in which component an estimate fails, and the conditions that differ there) |
| `tools/gap.py`, `cases/gap_*.json` | why one *working* system is a little worse than another: reference check, shared and own error, episodes with repair / spoil tests, tilt or matching, variants judged inside the episodes ([method](../docs/cookbook/27-diagnosing-a-gap.md), [case](../docs/cases/gap_math_hard.md)) |
| `tools/faults.py` | a recording with injected faults (missing, empty, sparse, covered, noisy, turned, doubled sweeps; IMU gap) as a stream for `slam3d -` ([case](../docs/cases/lost_sweeps.md)) |
| `tests/test_gap.py` | planted errors that `gap.py` must find, and none where there is none |
| `tests/test_lid.py` | L0 checks on the smallest recording with everything (MOLA's `husky_benches_fragment.mcap`) |

The web UI's LIO tab (viser-webui `examples/slam_viewer`, `lio_view.py`) converts bags, replays recordings or plays
bags live, and shows the scans, the wheel-odometry path and the IMU while they arrive. With a front end (our
`slam3d`, FAST-LIO2 or GLIM) it runs that on the replay, records each run to `runs/<id>/` in the data folder, and shows the registered scan, the
map, the trajectory against the wheel odometry and the per-scan diagnostics; finished runs are shown again, scan by scan.
