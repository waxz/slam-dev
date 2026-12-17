# Results, December 2026

What was measured in this round, with the numbers. Scores are Kümmerle et al.'s Eq. 4 on the Freiburg relations (mean
translation norm / absolute rotation of the relative-pose error over all relations), the same metric the published
results use.

## Against published results

One configuration for every log (`--slam --lc-adaptive --odom-tau 0.06 --rot-search 1 --rescue 3`, killian also
`--lc-degenerate --lc-free-side --kp g_sig_turn=0.03`, aces also `g_sig_turn=0.03`):

| log | graph mapping [K09] | Cartographer [H16] | ours |
|---|---|---|---|
| aces | 4.4 cm / 0.40° | 3.75 cm / 0.37° | **3.56 cm / 0.32°** |
| intel | 3.1 cm / 1.3° | 2.29 cm / 0.45° | **1.59 cm / 0.24°** |
| mit-killian | 5.0 cm / 0.50° | 3.95 cm / 0.35° | **2.73 cm / 0.32°** |
| fr079 | 5.6 cm / 0.60° | 4.52 cm / 0.54° | **4.14 cm / 0.45°** |
| mit-csail (original odometry) | **0.4 cm / 0.05°** | 3.19 cm / 0.37° | 19.9 cm / 1.85° |
| mit-csail (repaired odometry) | – | – | 3.3 cm / 0.37° (not comparable: changed input) |

Caveats: the settings were developed on these logs (not held out); Cartographer's numbers come from its authors' tuning;
one deterministic run per log. Our own Cartographer runs (official settings) do not reproduce its paper: intel's
timestamps (1479 scans under 1 ms apart) break its pose extrapolator.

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
