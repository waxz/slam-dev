# Scan matching against the CAD map on the GPU (evaluation, December 2026)

Can the scan matcher run on the GPU, matching scans against the CAD map? Measured with
`scripts/bench/gpu_cad_match.py <sim_dir>` (PyTorch, RTX 3070; `~/.venv-robot`'s PyTorch used read-only).

## Method

- **The CAD map becomes a distance field.** Lines and arcs are rasterised to an exact distance field at 2 cm on the
  GPU: 2,200 × 2,200 cells in about 0.1 s. The field is exact because it comes from the primitives, not from noisy
  points.
- **Matching is bilinear lookups.** Each scan point looks up its distance and gradient in the field.
  Gauss–Newton (Huber weights, 15 iterations) runs for every scan of a run at once.
- **Deskewing.** Each beam is carried back to the scan's stamp with the odometry twist (the simulator's 270° sweep
  takes 75 ms). Without it, all scans taken while turning at 45°/s failed: 15 % of the rooms run, about 2° off.
- **Global localization.** A brute-force search over (x, y, heading): 10 cm and 2° steps, 91 of 541 beams, truncated
  distance score. The best pose is then refined by Gauss–Newton.

Data: the simulator's rooms (2,328 scans) and hub (6,462 scans; four arcs), with their exact floor plans as the CAD map.
In simulation the CAD map is the truth; on real data it carries the extraction's own error, so these are upper bounds.

## Results

Tracking, every scan from its true pose plus noise:

| world, start noise | converged (< 5 cm, < 1°) | median error | time, all scans in one batch |
|---|---|---|---|
| rooms, 5 cm / 2° | 99.9 % | 0.2 mm, 0.056° | 153 ms (first call) |
| rooms, 20 cm / 5° | 99.9 % | 0.2 mm, 0.056° | 52 ms (22 µs per scan) |
| rooms, 50 cm / 10° | 99.6 % | 0.2 mm, 0.054° | 52 ms |
| hub, 5 cm / 2° | 94.6 % | 0.2 mm, 0.045° | 234 ms |
| hub, 20 cm / 5° | 89.0 % | 0.2 mm, 0.045° | 136 ms (21 µs per scan) |
| hub, 50 cm / 10° | 84.3 % | 0.2 mm, 0.046° | 136 ms |

Latency of one call (15 iterations): **18 ms for 1 scan**, 18.5 ms for 64 scans, 22 ms for 1,024 scans. Kernel
launches from Python dominate. Our C++ front end takes about 1 ms per scan on the CPU.

Global localization, no prior, 50 random scans:

| world | poses searched | success | time per scan |
|---|---|---|---|
| rooms | 13 M | **100 %** | 0.46 s |
| hub | 26 M | **16 %** | 0.89 s |

The hub's failures are 90° from the truth and about 25 m away, with the same cost as the true pose (ratio 1.01).
The hub is four-fold symmetric, so one scan cannot tell the copies apart. That is a limit of the map, not of the
matcher; only several scans together (particles, a sequence) can resolve it.

## What it means

- **Per-scan tracking: no gain from the GPU.** One scan costs 18 ms of launch overhead against about 1 ms on the CPU.
  CUDA graphs or a fused kernel would bring it under a millisecond, but no further.
- **Batches: a large gain.** 1,000 scans in 22 ms. That suits work over the whole run:
  - re-localizing every scan against the final CAD map, as a consistency check of the map and the trajectory;
  - scoring candidate CAD maps by matching against all their scans ([cad_optimizers.md](cad_optimizers.md));
  - Monte Carlo localization with thousands of particles in a CAD map.
- **Global search: practical.** 13–26 M poses in under a second, unoptimized and without branch and bound. It needs
  a sequence of scans where the map is symmetric.
- **Matching against an exact CAD distance field is accurate and smooth**: sub-millimetre in simulation, no
  point-map noise. The open question is real data, where the CAD map is extracted and incomplete (clutter, missing
  walls). That is the fused design in [cad_fusion.md](cad_fusion.md): points near a reliable primitive use the field,
  the others use the point map.

## Next

1. Real data: extract the CAD map with `walls.py` from the OpenLORIS cafe runs and a Freiburg log. Re-localize every
   scan against it on the GPU and score against the ground truth or the relations, alongside the point-map front end.
2. If useful, a CAD localization mode (localization only, in a saved CAD map) with particles on the GPU for the
   symmetric cases.
3. The C++ front end stays on the CPU. The CAD distance field also helps there: it is a lookup table, cheap on any
   device.
