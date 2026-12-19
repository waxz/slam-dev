# A front end that never waits: local SLAM and global SLAM decoupled (plan, December 2026)

> **Status (December 2026):** done. The decoupled back end is the only back end. The coupled modes (free `--async`, `--async-delay`) are retired, `--decouple` is accepted and does nothing, and the viewer runs `--async`.

**Goal.** The front end estimates the robot's pose against its local map and never waits for the back end. The back
end optimises the submap poses at its own pace. The front end publishes the global pose with the newest correction
the back end has delivered, and never uses a correction for tracking.

Two properties should hold at once:
- **the results are reproducible:** the same input gives the same local and global trajectories, at any speed,
  synchronous or asynchronous;
- **nothing waits.**

Today we can have one or the other: `--async-delay D` is reproducible but blocks, free `--async` never blocks but
varies between runs.

## Where they are coupled today

| coupling | what happens | effect |
|---|---|---|
| `KeyframeMap::apply()` | the optimised poses are written into **every** keyframe's pose (`kf_[k].pose`), the newest ones by the last keyframe's correction | the tracking map is rendered from these poses |
| `add()` returns `corr` | the newest keyframe's correction is applied to the tracker's state (`b = comp(corr, b)`) | the tracker's pose jumps with each applied optimisation |
| the tracking map | `render_into` uses the keyframes of the **last 2 submaps** (`render_submaps`) | the tracker never matches old areas: loop corrections reach it only through its 2 recent submaps |
| free space, viewer output | read `kf_[k].pose` | global quantities, computed on the tracking thread |

Because the tracking map holds only 2 recent submaps, an optimisation that moves them **rigidly** changes nothing for
tracking: it is a change of frame. Only the non-rigid part of a correction inside that window (the window bending)
can matter. Q1 measures it.

## Design

```
            sensor data
                 │
   ┌─────────────▼──────────────┐    keyframes (immutable: scan, local pose,    ┌──────────────────────────────┐
   │ LOCAL SLAM (tracking thread)│ ── points, uncertainty), in order, queued ──► │ GLOBAL SLAM (back-end thread) │
   │  local poses L_k, never     │                                              │  its own graph: submap nodes, │
   │  written by the back end;   │ ◄── corrections C_s = G_s ∘ L_s⁻¹ (per        │  loop search, optimisation,   │
   │  local map = last 2 submaps │     submap, versioned): read for OUTPUT only  │  free space, viewer output    │
   └─────────────┬──────────────┘                                              └──────────────────────────────┘
                 │ pose: local L_robot, global C_newest ∘ L_robot
```

- **Local SLAM** owns the local poses `L_k`: registration, the window refinement (regret), the open submap, the local
  map. No back-end result enters it, so its trajectory depends on the sensor data only.
- **Keyframe records are immutable** once handed over: scan, local pose, points, uncertainty, the submap they belong
  to. The back end reads them; nobody writes them.
- **Global SLAM** owns the global poses `G` (submap origins and keyframes) in its own arrays:
  - it consumes keyframes **in order** from a single-producer, single-consumer queue;
  - its schedule is counted in keyframes (search every `lc_every`, optimise every `opt_every`), never in wall time.

  Its results therefore depend only on the keyframe sequence, so they are the same synchronous or asynchronous, at
  any speed.
- **Corrections** `C_s = G_s ∘ L_s⁻¹` per submap (the newest one for the robot) are published under a version number.
  The front end reads the newest version without waiting and composes it with its local pose for output only.
- **The final trajectory** is `G` after the back end has consumed every keyframe and run its final optimisation. It is
  identical between runs; only *when* the published global pose updated during a run varies.
- **Moved to the back end:** free space (a global quantity) and the viewer's submaps and poses (they are global).
  Later they move behind the fastmq topics of [process_split.md](process_split.md).

## Quick tests before building it

| | test | gate |
|---|---|---|
| Q1 | probe in `apply()`: for every applied optimisation, the **non-rigid** part of the correction within the active window (2 submaps). Fit the rigid transform of the newest keyframe; the deviation of every other active keyframe from it; distribution over aces, mit-killian, intel | p99 below the scan matcher's noise (about 1 cm, 0.1°): then decoupling cannot change tracking |
| Q1 ✗ | *(measured)* | **fails the gate**: the window bends. Over aces / intel / mit-killian / fr079 (100 / 479 / 595 / 169 applied optimisations) the non-rigid part is p50 0.5–0.9 cm, p99 8–11 cm, max 12–22 cm (rotation p99 0.5–1.3°); 32–46 % of the corrections bend the window by more than 1 cm. The back end corrects drift inside the 2 active submaps, which a fully decoupled tracker would no longer see. Q2 decides whether that costs accuracy; if it does, the fallback is to adopt corrections at submap boundaries (below) |
| Q2 | prototype `--decouple`: `apply()` writes `G` into a separate array; the front end keeps `L`; no `corr` to the tracker; output `G` | relation error within ±3 % of today's synchronous run on the five Freiburg logs; synchronous and asynchronous runs byte-identical |
| Q2 ✓ | *(measured, `--decouple`: per-keyframe corrections, global = D_k ∘ local; the tracker keeps its local poses and map; synchronous)* | **passes**: the same accuracy on every log (cm / deg, coupled → decoupled): intel 1.5 / 0.26 → 1.5 / 0.25, aces 3.4 / 0.31 → 3.4 / 0.31, mit-killian 2.6 / 0.29 → 2.6 / 0.29, mit-csail 3.0 / 0.37 → 3.0 / 0.38, fr079 4.3 / 0.45 → 4.3 / 0.46. The window bending of Q1 does not cost accuracy: the tracker does as well in its own local frame, and the submap-boundary fallback is not needed. Without the flag the runs are byte-identical to before (five logs). Decoupled synchronous and `--async-delay 3` are not identical yet: the back end still runs on the tracker's schedule (D2) |
| Q3 ✓ | mit-killian at 10×, asynchronous, decoupled (D2, viewer options, free space, events) | **done**: cycle mean 9.8 ms, worst frame 56 ms, p99 17 ms (`--async-delay 3`: 17.4 / 252 / 149 ms; before the free-space fix 33.4 / 2,125 / 1,450 ms); the back end's time on the tracking thread 0.0 ms per frame (max 2.1 ms) |
| *(was)* | mit-killian at 10×, asynchronous, decoupled | the tracking thread's worst frame: no back-end wait at all (today up to 252 ms with `--async-delay 3`) |

## Milestones (after the quick tests)

| | work | check |
|---|---|---|
| D1 ✓ | *(done with D2)* the keyframe handed over once it leaves the refinement window (its local pose final); the back end reads only the record pointer and its own copies | — |
| *(was)* D1 | split `KfRec`: an immutable record plus the back end's pose arrays; the front end's window refinement on local poses | file runs byte-identical to Q2's prototype |
| D2 ✓ | `--decouple`: the back end processes the hand-overs in order (inline synchronous, or on its thread with `--async`), keyframe-counted schedule, its own edges, submap starts, places, loop pairs, corrections (published under a lock) | **done**: synchronous = asynchronous byte-identical on all five Freiburg logs, and on mit-killian with the viewer's options, free space and events at 10×; accuracy unchanged; default runs (no `--decouple`) byte-identical to before |
| *(was)* D2 | the back end on its own thread, fed by a keyframe queue, with a keyframe-counted schedule; free `--async` and `--async-delay` removed (one mode); `--sync` runs the same back end inline | sync = async byte-identical on all logs, at any speed; worst frame on killian at 10× within the budget |
| D3 | free space and the viewer output on the back end | the viewer unchanged; the tracking thread's viewer phase 0 |
| D4 | the back end behind fastmq (`slam.pose`, `slam.submap`, ...) as in process_split | M3–M5 of process_split |

## If Q2 shows a cost: corrections at submap boundaries

The front end adopts the back end's poses for its local map only when a new submap opens: it takes the result for the
keyframes up to one submap back, counted in keyframes, so it stays reproducible. It waits only if the back end has
fallen a whole submap behind, which is rare, against every `--async-delay` keyframes today. Between boundaries it
tracks undisturbed. The window then gets the back end's in-window corrections, one submap late.

## Risks

- **Non-rigid corrections.** If Q1 finds the window bending noticeably (a loop closing inside the 2 active submaps,
  as on a short loop around a block), the local map keeps the uncorrected shape. Mitigation: re-anchor the local map
  when the back end reports a large non-rigid change in the active window. That is a rare, explicit event, applied at
  the next submap boundary, which is deterministic because it is counted in keyframes.
- **Local drift in the output.** Between corrections the global pose is `C_newest ∘ L`. The local pose drifts as
  usual, and the global pose jumps when a correction arrives, as it does today.
- **Memory.** The local and global poses are both kept: 2 × 24 bytes per keyframe (negligible).
- **The localisation and lifelong modes** use a prior map, not the back end: unchanged.
