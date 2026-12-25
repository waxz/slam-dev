# Case: what slam3d does with a lost sweep

Follows [research_workflow.md](../research_workflow.md). 24 December 2026. **State: fixed, on by default.**
Tool: [`lio/tools/faults.py`](../../lio/tools/faults.py) damages a recording on the fly and streams it to `slam3d -`.

```bash
python lio/tools/faults.py REC.lid --fault blocked:45:3 --until 70 | slam3d - --config lidar3d_slam/config/lidar_imu.conf --out p.txt
```

## The defect
A sweep without an acceptable match has only a *predicted* pose. `slam3d` inserted it into the map all the same, and it could become a keyframe. Healthy recordings never lose a sweep, so no benchmark showed it.

## Measure
Faults at 4 to 5 start times on math-hard and stairs. **Harm** = distance from the pose of the undamaged run, median of the last 30 sweeps, about 22 s after the fault ends.

## What was wrong, and what we first believed

| step | result |
|---|---|
| "never insert a lost sweep" | sensor covered for 1 s: 14.6 m → 1 mm. But 1 s of missing sweeps: 2.5 → **32 m** |
| idea: search wider the longer the loss lasts | **much worse**, up to 445 m: false matches are accepted. Removed |
| the true cause of the 32 m | when the match returned, the correction of *all* lost sweeps was booked as the motion of *one* and became the next velocity |
| missing sweeps | the prediction covered one sweep instead of the gap, started the rotation at the wrong time, and stretched the point times of the sweep before |
| our gap fix, first version | an *empty* sweep has no duration, so the next looked like a gap of 100 000 sweeps: kilometres off. The unit test missed it, the fault grid found it |

## The fix
1. A lost sweep stays out of the map and is no keyframe (`lost_skip=30`). After 30 in a row one is inserted, if it has 200 points: in a place the map does not know, the track could otherwise never continue.
2. Found again after n lost sweeps, the correction is spread over n + 1 sweeps (`lost_spread=1`).
3. Missing sweeps: prediction, rotation and point times follow the real time (`ImuOdometry`).

## Result (runs that end within 5 cm of the healthy run)

| fault | before | after | median harm before → after | worst |
|---|---|---|---|---|
| sweeps missing, 1–2 s | 7 of 14 | **12 of 14** | 0.064 → 0.002 m | 3.5 → 0.17 m |
| sensor covered, 1–8 s | 5 of 20 | **11 of 20** | 1.9 → 0.008 m | 80 → 7.2 m |
| empty sweeps, 1–8 s | 13 of 20 | 13 of 20 | 0.008 → 0.007 m | 17.5 → 8.1 m |

`lost_skip` 20 / 30 / 50: 9 / 11 / 11 of 20 covered cases recovered, worst 17.5 / 7.2 / 14.4 m.

**Healthy recordings are unchanged.** math-hard, quad-easy, stairs, quad-medium and quad-hard (9 411 sweeps, none lost) give byte-identical poses before and after, odometry and back end, at the same speed. All published scores of slam3d stand.

## What it does not fix
- **Bad sweeps that match: solved in the next case, [match_quality.md](match_quality.md).** Noise, or a covered sensor at close walls (stairs, 20 s), can pass as a match and is not marked lost. Of five starts with 1 s of noise four end 1.5–4.7 m off, as before.
- **Long losses** (a little more frequent since `pre.voxel=0.5`: 2 instead of 4 of 8 cases of 3 s end within 0.5 m). After 3 s or more the walker is often too far from the prediction (over 1 m). That needs relocalisation.
- **Stairs is slightly worse in small numbers:** 1 s of missing sweeps 0.03 / 0.06 → 0.07 / 0.17 m at two of four starts, 3 s of empty sweeps 0.07 / 0.11 → 0.13 / 0.18 m. This recording reacts to any small change by several centimetres (chapter 24), so four starts cannot tell noise from harm.
- One start of math-hard (32 s, 1 s of noise): 3.5 → 4.7 m.
- The edge of the pose graph that spans a loss keeps its normal weight.
- Measured with `lidar_imu.conf` only. The defaults hold for the other configurations too, untested there under faults.
