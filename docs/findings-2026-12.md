# Findings, December 2026

What was measured in this round, with the numbers. Scores are Kümmerle et al.'s Eq. 4 on the Freiburg relations (mean
translation norm / absolute rotation of the relative-pose error over all relations), the same metric the published
results use.

## Against published results

See [benchmark.md](benchmark.md): with one configuration the mean relation error is below the published Cartographer
and graph mapping results on four of the five logs; graph mapping keeps mit-csail.

## The front end

- **Odometry timing jitter.** Each CARMEN scan carries the last odometry message, 50–180 ms old: in fast turns the
  odometry's turn per scan is off by up to ±6–9°. Re-timing from the log does not help (the ODOM stamps jitter too).
- **Lost basins.** A 6° prediction error at 4 m is 0.45 m, beyond the 0.3 m correspondence gate: the scan keeps the wrong
  odometry heading (residual scale 10× normal). On killian two such scans at a door jog cost 14° (18° in all).
- **Fixes:** `--odom-tau` (heading sigma grows with turn rate × 60 ms), `--rot-search` (1-D correlative heading search
  when that sigma exceeds 1°), `--rescue` (rotated re-seeds when a scan still fails). Failed scans aces 28 → 2,
  killian 58 → 8; killian 6.40 → 2.87 cm (revisits within 1 m 95 → 100 %).
- **Turn-aware chain edges** (`g_sig_turn`): a spin in place was the stiffest heading edge in the graph; heading
  corrections bent straight corridors instead. aces live heading change across a spin +6.6° → −2.0°.
- **Edge filters** (`--shadow-filter`, `--graze-min`): no accuracy gain (the robust kernel already discounts mixed
  pixels); not on by default.

## Loop closure

- **Corridor-aware pairing** (`--lc-pair-info`): at the killian corner (segment test) 34 correct big corridor
  corrections had been rejected outright; with it the correction is confirmed 36 s after the first correct match
  instead of 112 s, no wrong confirmation in that window. Over the whole log, though, big candidates are less reliable
  (64 % of big corridor corrections correct, 16 % of neighbourhood-rejected ones), and a looser replayed rule made
  10 wrong pairs: run the whole log before using it by default.
- **Degeneracy ratio:** in the front end the GICP-regularised ratio is not the problem (floor 0.02–0.03; at 5–10 cm noise
  the front end switches to point-to-line). In the loop matcher it is: a 14.5 m corridor slide rated 0.187
  (non-corridor); the normals-only ratio flags it (0.031).
- **Interactive loop editor** (viser-webui example, `--dump-graph`): accept / reject / pair events, manual ICP loops
  between submaps, re-optimised at once. A never-closed corner (286 cm between passes) is repaired by one manual loop at
  a junction (5.0 cm); a corridor-only loop recovers heading but not the along-corridor offset (167 cm).

## Odometry freezes (mit-csail)

- mit-csail's odometry freezes while the robot moves (catch-ups up to 0.94 m / 86° after 1.1 s); elsewhere freezes are
  stops. `--odom-stall` gives frozen increments and their catch-ups a weak prior: the front end's worst short-term
  heading error 70° → 3.9°. The remaining failure was one wrong big loop confirmed by two matches sliding 8 m along a
  corridor; with corridor matches and the free-side check mit-csail scores 2.97 cm (from 19.9 cm).

## Baselines

- **GMapping** (OpenSLAM, fr079): 124.7 cm near its defaults, 49.6 cm tuned, 4.58 cm with our front end's poses as
  odometry, which is how the published RBPF results were made (scan-matching preprocessing).
- **Cartographer** (now in [cartographer-dev](https://github.com/waxz/cartographer-dev)): works on intel, aces and fr079 (2.2 / 5.0 / 5.8 cm)
  after four fixes; mit-csail and mit-killian still fail in places. Details in [benchmark.md](benchmark.md).

## Maps

- **Free space** (`--free-space`): 6.6 % of the aces hub's points were ghosts (people's walking trails, wall copies
  from slightly misplaced scans); the beams now clear them per submap and across overlapping submaps at the current
  poses. aces 3.56 → 3.43 cm, 46 093 ghost points removed.

## Real time

- `--realtime S`: frames arrive at their log time × S. Budget = the sensor's frame period / S (aces 160 ms at 1×).
  Policies: `step` (every frame, the clock waits: aces at a 20× target reaches 9.3×, 100 % of frames), `latest` (newest
  frame: 19.4×, 39 % of frames), `queue` (every frame, lag grows). Worst cycles (100–600 ms) are the synchronous loop
  search and optimisation: moving the back end to a worker thread is the open item.

## Tools

`tools/analysis/`: `loop_truth.py` (ground truth for every loop event and pairing rules replayed), `corner_ratio.py`
(degeneracy ratios re-scored offline), `relocal.py` / `cmpref.py` / `drift_all.py` (dense heading reference and drift),
`odomage.py` (odometry age in CARMEN logs), `rays.py` (free-space ghost analysis), `compare.py` (published comparison),
`shortrel.py` (short-term relation errors). They expect their inputs and outputs under `work/` (paths are examples).
