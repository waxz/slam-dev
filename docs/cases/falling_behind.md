# Case: too slow, and still in time (step R2)

Follows [research_workflow.md](../research_workflow.md); design: [realtime_design.md](../realtime_design.md), section 3, rule 5; theory: [chapter 33](../cookbook/33-slam-in-real-time.md). Begun 26 December 2026.

## Audit
| | `vslam` | `slam3d` (live: `slam3d_fastmq`) |
|---|---|---|
| when it is behind | works off every image, in order | 16 sweeps may wait, all are worked off |
| who does what | loop search and the window adjustment run in the image's own time; only corners, descriptors and the whole-map adjustment run beside it | all in one thread, the back end too |

So level B waits for level C in both.

## How slowness is made
No ARM board. [`scripts/arm/arm.sh`](../../scripts/arm/arm.sh) runs a program in a cgroup (v2) that behaves like one:

| | how |
|---|---|
| every thread *S* times slower | a group of its own for each thread, with 1/S of a core (`cpu.max`, dealt out every 4 ms) |
| *C* cores | the group above it gets C/S cores in all; `taskset` |
| memory | `memory.max`, no swap: too much ends the program |

Checked with a counting loop: 3 x slower gives 3.0 to 3.5 for one thread, 3.0 to 3.3 for four on four cores, 7 for four on two; longest pause 3.5 ms. *Tried before and dropped:* one quota for the whole program (a single thread then runs at the PC's full speed) and the freezer (3 to 10 times slower, by chance).
*Not like a board:* caches, memory bandwidth, vector units, heat. 3 is a guess from FAST-LIVO2's published times.

## Rules (written before any policy was built)
Budgets: *full* (no limit), **arm4** (4 cores 3 x slower, 4 GB: the whole board), **arm2** (2 cores 3 x slower, 2 GB: this program's share of it, design section 3), *arm1* (1 core, 1.5 GB: half of that). Recordings: quad-hard and math-hard to develop, the other four to confirm.
*Age:* how old the newest pose is when it is ready, counted from the image or the end of the sweep.

- (a) at *arm2*: age 95 % under 150 ms, worst under 500 ms; never more than one item waiting;
- (b) accuracy at *arm2*: final ATE at most 20 % worse than unlimited (medians of three), no recording lost;
- (c) at *arm1* it may be worse, but must not break: 95 % covered, age 95 % under 300 ms;
- (d) without a limit, and when played as fast as possible, the same poses as before, byte for byte;
- (e) what was given up is counted and printed.

## What was built, in the order of what it brought
Measured on quad-hard, **arm2**; age of the pose in ms, images used of 5 640:

| `vslam` | age 95 % | worst | images used | final ATE |
|---|---|---|---|---|
| every image, as before (first 60 s) | 23 400 | 25 400, growing | all | – |
| 1. one image waits, the newest | 194 | 1 201 | 2 753 | 10.3 cm |
| 2. loop search beside the images; whole-map result taken when ready | 145 | 666 | 3 998 | 11.3 |
| 3. searches queue up; not a loop correction *and* a keyframe in one image | 161 | 433 | 3 798 | 10.8 |
| 4. the ladder | **73** | **194** | **5 202** | 13.4 |

(One run each: differences of 10 % in age and 2 cm in accuracy mean nothing.) Skipped images are not even unpacked.

**What to give up first is not what one thinks.** Offline, on the PC:

| given up | time per keyframe, quad-hard / math-hard | final ATE |
|---|---|---|
| nothing | 33 / 33 ms | 11.6 / 47.5 cm |
| 6 → 3 iterations | 34 / 41 (other work beside it) | 11.5 / 47.4: nothing saved |
| 40 → **15 older keyframes** in the window adjustment | **23 / 24** | 11.9 / 48.5 |
| window 8 → 5 | 28 / 27 | 11.1 / 50.2 |
| both, and 3 iterations | 20 / – | 11.8 / – |
| 300 → 150 points followed | 40 / – | **35.9** / –: and four times as many keyframes |

So the ladder (`StereoOdometry::Ladder`): level 1, 15 older keyframes; level 2, window 5 and 3 iterations as well; up when a keyframe takes over 100 ms on average, down below 50. The points are never touched. This replaces the order guessed in the design (viewer, images, voxel, sweeps).

`slam3d` needs no ladder since `pre.voxel=0.5`: on *arm2* math-hard has 24 ms per sweep, 95 % of the poses within 45 ms. `slam3d_fastmq --newest` leaves out waiting sweeps all the same: 28 of 2 440, worst 305 instead of 322 ms.

## Result (26 December 2026)
`vslam` on the slow board. Accuracy: three runs (280, 300, 320 points), three jobs side by side (so slower than meant). Age: one run each, alone.

| | quad-easy | quad-medium | quad-hard | math-hard | cloister | stairs |
|---|---|---|---|---|---|---|
| final ATE, unlimited → **arm2**, cm | 9.0 → 9.1 | 10.9 → 11.0 | 11.5 → 11.4 | 46.3 → **54.6** | 6.9 → 6.8 | 8.0 → 9.0 |
| change | +1 % | +1 % | −1 % | **+18 %** | −1 % | +12 % |
| live ATE, change | 0 | +10 % | +13 % | +9 % | −46 % | +20 % |
| **arm2**: age 95 %, worst, ms | 80, 149 | 80, 159 | 74, 216 | 104, 331 | **159**, 478 ¹ | 71, 179 |
| images used | 91 % | 90 % | 92 % | 76 % | 61 % | 91 % |
| **arm1**: age 95 %, worst, ms | 125, 479 | 185, 448 | 121, 393 | 131, 451 | 214, 671 | 124, 309 |
| **arm1**: final ATE, one run, cm | 9.1 | 10.3 | 11.4 | 59.8 | 6.1 | 10.5 |

¹ In its three other runs: 83, 88, 89. It is read straight from the bag, whose unpacking takes part of the same two cores.

| rule | |
|---|---|
| (a) *arm2*: 95 % under 150 ms, worst under 500 | **met on five, just missed on cloister in one run of four.** After the last corrections (below) quad-hard 104, 309 and math-hard 71, **574**: one image of 6 653, not explained |
| (b) final ATE within 20 % | **met** |
| (c) *arm1*: 95 % under 300 ms, 95 % covered | **met** |
| (d) offline the same bytes | **met**, all six recordings: live path, final path, loops |
| (e) counted and printed | `skipped`, `age_ms`, `keyframes_by_level`, `put_off`, `loops_second_try` |

`slam3d` on *arm2*, math-hard: 95 % within 45 ms of the quickest pose, 398 MB. Nothing given up but 28 sweeps.

## Two errors that only a late result shows
The unit test for the live mode failed once in three runs, then not in 55. Slowed down on purpose (`search_pause`), it failed always: 2.5 m off *after* all loops were in.
1. **A right loop was set aside.** The camera is carried away in the dark; the link across the dark claimed 10 cm and 0.2°. For the graph the loop was the outlier. In time, the next window adjustment happens to pull the newest keyframe right; too late, nothing does. Now: a loop that the images have confirmed and the graph ignores is tried again, with the links across blind stretches set loose (live only: offline it took part in math-hard at second 228 and moved the path by 0.7 mm, with the same score; rule (d) comes first).
2. **A right correction was undone.** The adjustment of the whole map works on a copy. A loop accepted meanwhile was overwritten when the copy came back. Now such loops are applied again after the merge (live only). *Offline the newest keyframes may lose part of a correction the same way, until the next loop. Both corrections offline: a test of its own, since it changes published numbers.*

After both: 0.13 m, with results 20 s of images late.

## Limits
- A PC pretending to be a board (above). R0 is still open. *Against real boards:* FAST-LIVO2 is 4.3 to 4.5 times slower on *arm4* than on the PC; its authors measured 2.1 to 2.6 between PC and ARM. So this board is stricter (part of it: unpacking the bag on the same cores).
- **Memory:** math-hard came to 1.7 GB of the 2 GB (page cache included). An hour would not fit: step R3.
- The level is chosen by the clock: live runs are not repeatable, and were not meant to be.
- The web UI plays at a pace: there `vslam` now leaves images out when it is late. `--all` gives the old behaviour.
