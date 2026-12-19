# Three processes over fastmq: data loader, SLAM, web UI (design, December 2026)

**Today** one `ct_frontend` process does three jobs:
- it reads the whole input file;
- it runs SLAM;
- it writes viewer events (JSON lines) that the web UI tails.

The viewer output ran on the tracking thread and caused the 1.7 s frames on mit-killian. It now runs on a writer
thread, but it still shares the process, its memory and its CPU.

**Proposal.** Split it into three processes connected by [fastmq](https://github.com/waxz/fastmq), lock-free shared
memory queues:

```
 data loader (real time)              SLAM (real time)                       web UI (not real time)
 ─ replays a log at its stamps   ──►  ─ /sensor/scan  (queue: step / queue)  ─ subscribes to /slam/*, draws,
   × speed, or a live driver          ─ /sensor/odom  (stream, stamped)        records events.jsonl for replay
 ─ /sensor/scan, /sensor/odom,        ─ publishes /slam/pose, /slam/scan,   ──► ─ never slows SLAM: broadcast
   /sensor/imu                          /slam/event, /slam/submap, ...          topics, it may drop
                                      ◄── /slam/control (start, stop, params)
```

## Why it fits

| need | fastmq |
|---|---|
| a slow viewer must never slow SLAM | **broadcast** topics: the publisher never waits; a slow subscriber skips to the oldest message still there and counts what it missed (`dropped()`) |
| SLAM in "step" mode must see every scan, with the sensor clock waiting for it | **queue** topics: one subscriber, back-pressure. The loader blocks when the ring is full, so `--realtime-mode step` falls out of the transport |
| "drop" (a live system works on the newest frame) | broadcast scan topic: SLAM reads the newest and counts the dropped |
| the odometry stream with its own stamps (`ODS1`) | an inline topic of stamped messages. "Arrived" becomes literal: the causal query of [odometry_sync_and_threads.md](odometry_sync_and_threads.md) uses what the topic has delivered |
| crash isolation and restarts | each process can crash or restart. Subscribers re-attach (pid, pidfd and inode checks); the web UI can be restarted during a run |
| Python on the web UI side | the pybind11 module: `Publisher` / `Subscriber` (inline, ≤ 64 KB), `ArenaSubscriber` (large frames, zero-copy into numpy) |
| one SLAM binary for logs and the robot | the loader is just another driver; a real lidar driver publishes the same topics |

Measured in fastmq's README: inline messages 0.3 µs p50 cross-process (busy spin), about 93 µs with hybrid sleep; a
1.2 MB arena frame 0.6 ms.

## Topics

Topic names are flat: `shm_open` accepts no slash after the leading one (`/slam/pose` fails with `EINVAL`), so the
names are dotted.

| topic | mode | content | rate |
|---|---|---|---|
| `sensor.scan` | queue (step, queue) or broadcast (drop), inline 16 KB | stamp, beam count, angles id, ranges (f32) | 5–40 Hz |
| `sensor.odom` | queue, inline 256 B | stamp, x, y, θ, optional 3×3 covariance | 10–100 Hz |
| `slam.control` | queue, inline 1 KB | start, stop, pause, parameter changes (replaces `control.txt`) | rare |
| `slam.pose` | broadcast, inline 256 B | scan stamp, pose, covariance, status (ok / degraded / lost) | per scan |
| `slam.scan` | broadcast, inline 16 KB | the live scan in the map frame (int16 cm) | per scan, the viewer may drop |
| `slam.event` | broadcast, inline 4 KB | loop, stats, perf, param: today's small JSON events | ~10 Hz |
| `slam.poses` | broadcast, inline 64 KB, or arena | submap origins and the trajectory (decimated) | after an optimisation |
| `slam.submap` | arena, single subscriber | a submap's points and clear area in its own frame, with id and version | when a submap closes or changes |

- Submap points are sent once per version, in the submap's frame. An optimisation sends only `slam.poses`, and the
  viewer re-places what it has, as the events do today.
- Arena topics have one subscriber, which is the web UI. The recorder (`events.jsonl` for replay and export) lives in
  the web UI, off the real-time path.

## Design points

1. **The sweep end.** The front end treats a scan as the sweep from its stamp to the next scan's (`d.t[i+1]`). Live,
   scan i is processed when scan i+1 arrives (one scan of latency), or at tᵢ plus the nominal period. Both are
   causal. The first keeps file-mode results identical, so it is the default.
2. **Determinism in replay.** The loader publishes scans and odometry merged by stamp, on queue topics. SLAM drains the
   odometry topic up to the scan's stamp before processing it. Then a loader-driven run reproduces the file-driven run
   byte for byte (the M2 gate).
3. **Benchmarks keep the file path.** `ct_frontend in.bin` stays; the topics are a second input source behind one
   interface.
4. **Back-pressure belongs to the sensors, never to the viewer.** Only the loader → SLAM topics are queue mode, and
   every SLAM → viewer topic is broadcast.
5. **Binary messages, shared definitions.** One C++ header of message structs (`slam_msgs.hpp`, standard layout) and
   matching numpy dtypes in Python. JSON stays only for the rare event records.

## Milestones (each with its check)

| | work | check |
|---|---|---|
| M0 ✓ | fastmq's broadcast mode (upstream `main`, 3 commits ahead of the local checkout) built for `cpp_frontend` and the web UI's environment; a scan-sized and a submap-sized message between C++ and Python | **done**: 400/400 scans (1,080 ranges, 40 Hz, broadcast) decoded in numpy and equal, 0 dropped, latency C++ → Python 101 µs p50 / 188 µs p99 (hybrid wait); 10/10 submaps of 400 kB zero-copy and equal. The Python module builds from source in 18 s |
| M1 ✓ | `data_loader` (C++): the scan file (with `ODS1`) replayed at its stamps × speed, queue topics with back-pressure (drop and `slam.control` later) | **done** (aces): 7,374/7,374 scans and 7,375/7,375 odometry messages equal to the file, at full speed and 10×; rate 10.05× measured by the subscriber (10.00× by the loader). The upstream Python module reads the local C++ build's queue topics |
| M2 ✓ | `ct_frontend fastmq:PREFIX`: scans and odometry from topics through the same loop (scan i once scan i+1 is there; an odometry query once the stream has passed it) | **done**: byte-identical to the file run on aces, front end alone at full speed and 10×, full SLAM synchronous and `--async-delay 3`. intel differs slightly (3.6° vs 3.3° worst heading, the same 1.5 cm): its stamps are rejected after 339 message pairs instead of at load |
| M3 | SLAM publishes `/slam/*` (the writer thread becomes the publisher thread) | the viewer killed and restarted mid-run: SLAM cycle time unchanged; the viewer catches up |
| M4 | web UI: `Feed` subscribes instead of tailing `events.jsonl`; the recorder writes `events.jsonl` (replay and export unchanged) | a recorded run replays as before; the five Freiburg logs give the same scores |
| M5 | measurements: cycle time by phase with and without the viewer, end-to-end latency (sensor stamp to pose on the page) | the tracking thread's worst frame below the budget on mit-killian at 10× |

## Risks

- **Arena topics are single-subscriber.** A second consumer of submaps (a second viewer, a separate recorder) needs
  either a broadcast arena (not in fastmq yet) or the web UI forwarding them. For now the web UI is the only consumer.
- **Message size limits.** Inline topics carry at most 64 KB. A 1,080-beam scan is about 4 KB and fits easily; a
  long trajectory or a large submap goes over the arena.
- **Same user.** fastmq segments are private to their user (mode 0600), so the three processes must run as one user.
  They do today: the web UI starts SLAM.
- **Live sweep end** (point 1) adds one scan period of latency. For 40 Hz lidars that is 25 ms; for the 0.44 s CARMEN
  logs it matters only in replay at 1×.
