# CAD map vs point map on real data (December 2026)

Seven real runs: OpenLORIS cafe1-1 and cafe1-2 (our SLAM, the viewer's defaults) and the five Freiburg logs (the
benchmark's settings). The CAD map is `cpp_frontend/cad_cv` with its defaults: lines only, whole map. Arcs are opt-in;
per-stretch extraction is `--chunk`.

Reproduce:
```
python scripts/cad_vs_points.py docs/figures/cad_vs_points name=<scans.bin>:<trajectory.tum> ...
```

**Summary** (`scripts/cad_vs_points_summary.py`). Storage on the seven runs, and localization on OpenLORIS (cafe1-1's
map localizing cafe1-2) with the same protocol for both maps:

![summary](figures/cad_vs_points/summary.png)

The CAD map is 770–9,700 times smaller, and localizes better on four of the six measures: loop closure 98 against 90 %,
tracking median 5.0 against 6.1 cm, p95 18.6 against 25.3 cm, ATE 7.4 against 9.4 cm. Relocalization is equal (82 %).
It loses 0.6 % of scans against none for the points.

The viewer's **CAD** tab builds the same map for the shown run and draws it in 3-D: walls, doors and gaps, points by
label. It has the same options, the same statistics, and DXF / SVG / JSON downloads.

Each figure has three panels:
1. the point map (every scan point at the SLAM poses);
2. the CAD map alone;
3. the walls overlaid on the points, with the points coloured by label (structure, clutter, transient: seen through
   later, such as people; other). No point is deleted.

The CAD maps are also exported as DXF and SVG next to the figures.

| run | point map | CAD map | smaller by | structure / clutter / transient / other | cad_cv |
|---|---|---|---|---|---|
| [openloris-cafe1-1](figures/cad_vs_points/openloris-cafe1-1.png) | 1,572,998 points, 12.58 MB | 124 walls, 170 m, 1.98 kB | 6,354× | 65.0 / 3.3 / 10.7 / 20.9 % | 2.84 s |
| [openloris-cafe1-2](figures/cad_vs_points/openloris-cafe1-2.png) | 2,535,221 points, 20.28 MB | 131 walls, 164 m, 2.1 kB | 9,657× | 68.7 / 2.1 / 9.0 / 20.2 % | 5.18 s |
| [mit-csail](figures/cad_vs_points/mit-csail.png) | 688,894 points, 5.51 MB | 447 walls, 762 m, 7.15 kB | 771× | 72.6 / 8.9 / 7.6 / 10.9 % | 1.16 s |
| [intel](figures/cad_vs_points/intel.png) | 2,367,334 points, 18.94 MB | 399 walls, 666 m, 6.38 kB | 2,969× | 80.1 / 1.1 / 4.5 / 14.3 % | 3.85 s |
| [aces](figures/cad_vs_points/aces.png) | 1,270,210 points, 10.16 MB | 341 walls, 702 m, 5.46 kB | 1,861× | 73.6 / 2.1 / 8.1 / 16.2 % | 1.89 s |
| [mit-killian](figures/cad_vs_points/mit-killian.png) | 3,034,592 points, 24.28 MB | 1331 walls, 3475 m, 21.3 kB | 1,140× | 80.6 / 0.5 / 7.4 / 11.6 % | 6.2 s |
| [fr079](figures/cad_vs_points/fr079.png) | 1,726,449 points, 13.81 MB | 384 walls, 584 m, 6.14 kB | 2,249× | 64.8 / 12.3 / 7.6 / 15.3 % | 2.88 s |

Sizes: points as two float32 each, walls as four float32 each.

The CAD panel also shows the CAD knowledge ([quick_tests.md](quick_tests.md), Q13). Virtual lines (collinear walls
sharing one line) are drawn through their gaps: doors green, openings light green, occluded grey dotted, blocked
orange. The summary records directions, perpendicular pairs, virtual lines and gap counts.

**What the figures show.**
- **The structure is captured in kilobytes.** 65–81 % of all points lie on an extracted wall, and the walls take 770 to
  9,700 times less storage than the points.
- **Used as a map, the CAD map is better than the points** (OpenLORIS, [quick_tests.md](quick_tests.md), Q12):
  cafe1-1's walls localize cafe1-2 with loop closure 96 % against 90 %, tracking 5.2 / 17.9 cm against
  6.1 / 25.3 cm, and ATE 7.6 against 9.4 cm.
- **What the points keep and the CAD map leaves out.** Furniture and people appear as "other" and "transient" (the café:
  9–11 % transient). Objects enclosed by free space are "clutter" (fr079: 12 %).
- **Where the CAD map is still rough.**
  - Curved walls are chains of short lines (intel's curve, aces's round hub; arcs are opt-in).
  - Some walls come out as fragments where the laser saw a wall only in pieces (aces's lower rooms).
  - Thick walls have two faces. mit-killian's 1,331 walls and 3.5 km include long corridors seen from both sides.

![intel](figures/cad_vs_points/intel.png)
![aces](figures/cad_vs_points/aces.png)
![mit-csail](figures/cad_vs_points/mit-csail.png)
![fr079](figures/cad_vs_points/fr079.png)
![mit-killian](figures/cad_vs_points/mit-killian.png)
![openloris-cafe1-1](figures/cad_vs_points/openloris-cafe1-1.png)
![openloris-cafe1-2](figures/cad_vs_points/openloris-cafe1-2.png)
