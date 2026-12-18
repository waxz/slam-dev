# A learned CAD restorer: a lightweight generative mixture of experts? (evaluation, December 2026)

The question: can a small generative model with a mixture of experts (MoE) turn our SLAM map into a CAD-style map
(lines, arcs, corners, doors) better than the geometric extractor (`scripts/walls.py --mode field`)? It would be one
more extractor in the CAD fusion design ([cad_fusion.md](cad_fusion.md)), switchable, not a replacement.

## The starting point: SLAM-to-CAD with a GAN (Daher, Chakhachiro, Asmar, ICPR 2022)

*From SLAM to CAD Maps and Back Using Generative Models* (DOI 10.1109/ICPR56361.2022.9956606; IEEE, local copy only).

- **Method.** Image to image: the occupancy grid in, a CAD-style raster out. A pix2pix-style conditional GAN (the
  Anime2Clothing variant: a U-Net generator, multi-scale real/fake and "domain" discriminators, spectral normalisation,
  feature-matching and L1 losses). The SLAM-to-CAD model works at **32 × 32 pixels** ("global structure only"), then
  upsampled. Also the reverse (CAD to a synthetic SLAM map), by a GAN or by a parametric lidar and odometry error model.
- **Data.** HouseExpo floor plans → Gazebo worlds → TurtleBot3, GMapping, explore_lite: **17 days** on a cluster;
  after automatic and manual cleaning, 4,225 pairs; 21 test maps.
- **Results.** 70 % of test maps closer to the plan than the SLAM map (image MSE after a similarity fit; also an
  edge-point metric). It **fails on round and non-perpendicular walls** (too few in training) and **on real maps**
  (scale; cropped halves "better but still not satisfactory"). The authors call it a proof of concept.

What it tells us:

1. The output is still a raster: a CAD drawing needs vectorising afterwards. At 32 px over a house, one pixel is tens
   of centimetres; our maps are consistent to 2–3 cm. A raster generator throws away the accuracy we have.
2. The GAN learns a prior "rooms are rectangles": it straightens, deletes and invents walls. That hides SLAM errors
   instead of fixing them: a map that no longer matches the scans breaks localization (our rule: the point map is the
   authority, [cad_fusion.md](cad_fusion.md)).
3. Generalisation follows the training layouts (arcs and odd angles fail). Whatever we train must see arcs, angles and
   clutter by construction.
4. Their bottleneck was data (17 days). Ours is not: `scripts/sim2d.py` simulates a four-minute run (2,328 scans) in
   **4.6 s** on one core, with the exact floor plan (walls and arcs) as labels. 10,000 runs ≈ 13 CPU-hours, about an
   hour on this machine's 12 threads.

## Is a mixture of experts the right shape?

**Yes for the structure, no for the efficiency argument.**

- Our geometric extractor already is a mixture of experts with a hand-written gate: each ridge chain is fitted by a
  line, a corner and an arc model, and model comparison picks one (`fit_primitives`); circles are completed by another
  expert (`complete_circles`). A learned version keeps that shape: a **gate** that says what a piece of map is, and
  **experts** that output that type's parameters.
- The usual reason for MoE, more capacity at the same compute by routing sparsely, does not apply at our size (under a
  million parameters, a few ms per submap on a CPU). A dense network with a type head and per-type parameter heads,
  routed hard by the type, is the same thing; it is simpler to train (no load balancing, no expert collapse). Call it
  MoE-shaped; make it sparse only if the number of experts grows (doors, windows, columns, stairs, furniture).
- **"Generative" where it pays: hypotheses, not images.** A wall behind clutter, a door gap, an arc seen over 40°:
  the answer is ambiguous, so the model should give several weighted hypotheses. A *mixture density* head does this
  cheaply (each expert outputs a few weighted parameter sets: itself a mixture of experts in output space). A small
  conditional diffusion or flow model over primitive parameters is the heavier alternative, only if the mixture heads
  turn out too coarse. Not a GAN over pixels.

## Proposed design

```
submap ──► density field + gradient (walls.py, 5 cm cells), free-space count (raycast)
             │  patches 64 × 64 (3.2 m), rotated to the dominant direction (or rotation-augmented)
             ▼
        encoder (small CNN, ~0.3 M parameters)
             ├─ gate:     per patch / per ridge chain: wall · corner/junction · arc · door/opening · clutter · none
             └─ experts:  wall (ρ, θ, end points, thickness) · corner (point, two angles) · arc (centre, radius, span)
                          · door (gap end points); each a mixture-density head: K weighted hypotheses
             ▼
        VERIFY against the point map (deterministic, as now):
             · a hypothesis must be supported by ridge points (support, thickness)          → accepted
             · a hypothesised wall across observed free space (raycast counts)              → rejected
             · a completion through unobserved space                                         → "inferred" (display,
                                                                                                 CAD export; never
                                                                                                 used for matching)
             ▼
        primitives → the CAD layer (same events, same viewers); global consolidation as in cad_fusion.md
```

The network proposes; the scans decide. That keeps the CAD map consistent with localization: anything the matcher
uses is supported by points; what was only inferred is labelled as such.

**Training data from the simulator.**

- A procedural floor-plan generator (needed in any case for the simulator): rooms and corridors, Manhattan and
  oblique walls, arcs and round halls (as `hub.json`), doors, columns, furniture against walls, people. HouseExpo
  (35,000 plans) can seed the layouts if its licence allows; it is all axis-aligned, so arcs and angles must be added.
- Labels from `env.json`: per ridge point its type and primitive; per patch the primitives' parameters.
- Inputs from **our own SLAM run** on the simulated data (not from the true poses): the network then sees our real
  error patterns (doubled walls from a missed loop, thickness from drift), not a hand-made noise model.
- Sensor models varied per run (beam count, noise, range, field of view) so it is not tied to one laser.

**Size and cost.** Under 1 M parameters; training on the RTX 3070 (8 GB) in hours; inference on CPU, a few ms per
submap; Python first (offline and `--cad viz`), ONNX into the C++ only if it earns its place. PyTorch exists in
other venvs here; an experiment would get its own venv (not `~/.venv-isaac` or `~/.venv-studio`).

## How to decide (go / no-go)

On held-out simulated environments (layouts never seen in training), against `walls.py --mode field`, from the same
SLAM maps:

| metric | why |
|---|---|
| coverage and precision of true walls (length-weighted) | completion without invention |
| end-point error, wall angle, arc centre and radius error (cm, °) | accuracy is the point of a CAD map |
| clutter accepted as wall (m) | the main weakness of the geometric extractor |
| walls across observed free space after verification | must be 0 |
| `--cad frontend` trajectory error with each extractor | does it help SLAM, not only the drawing |

Real data without CAD truth: the self-consistency metrics (thickness, doubled walls) on the Freiburg logs and
OpenLORIS; a hand-drawn plan of one log (intel or fr079) for a spot check; Semantic2D (real per-beam labels) for the
clutter / structure gate.

**Go** if the learned extractor beats the geometric one on clutter rejection and completion on held-out simulations
and on the real spot check, with no loss in end-point accuracy. Otherwise keep it as a display-only "inferred" layer.

## Verdict

- A pixel GAN like Daher et al.: **no**. Raster at a coarse scale, invented and deleted walls, fails on arcs and real
  maps; it would undo the accuracy and the consistency our maps have.
- A lightweight MoE-shaped model that outputs **primitive hypotheses** and is **verified by the point map**:
  **worth an experiment**, because the hard parts of CAD restoration (clutter against walls, occluded walls, door gaps,
  short arcs) are where the geometric extractor guesses and a learned prior helps, and because our simulator makes
  labelled data cheap (seconds per run, not days).
- Order: after CAD fusion P0 (`--cad viz`, the extractor interface and the live CAD layer), since the learned model is
  one more extractor behind that interface. Steps: (1) procedural floor plans in the simulator; (2) a dataset from our
  SLAM runs; (3) the gate alone (clutter / structure / type) against the model comparison in `walls.py`; (4) the
  parameter heads; (5) the go / no-go table.

## References

- R. Daher, T. Chakhachiro, D. Asmar: *From SLAM to CAD Maps and Back Using Generative Models*, ICPR 2022.
- Isola et al.: *Image-to-Image Translation with Conditional Adversarial Networks* (pix2pix), CVPR 2017.
- Li et al.: *HouseExpo: a large-scale 2D indoor layout dataset*, [1903.09845](https://arxiv.org/abs/1903.09845).
- Jacobs, Jordan, Nowlan, Hinton: *Adaptive Mixtures of Local Experts*, Neural Computation 1991; Bishop: *Mixture
  Density Networks*, 1994; Shazeer et al.: *Outrageously Large Neural Networks: the Sparsely-Gated Mixture-of-Experts
  Layer*, [1701.06538](https://arxiv.org/abs/1701.06538).
- Vector floor plans from raster or points: Liu et al., *Raster-to-Vector*, ICCV 2017; HEAT, CVPR 2022; RoomFormer,
  [2211.15658](https://arxiv.org/abs/2211.15658) (see [papers/cad_mapping_review.md](papers/cad_mapping_review.md)).
