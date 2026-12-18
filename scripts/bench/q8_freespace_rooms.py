"""Q8: rooms from the free-space image (morphological segmentation): free space eroded by half a door width ->
connected pieces = room seeds -> grown back over the free space (watershed on the distance transform)."""
import sys, math, numpy as np
from scipy import ndimage
exec(open(__file__.replace("q8_freespace_rooms.py", "q7_freespace_clutter.py")).read().split("# non-free components")[0])          # builds F (free), HIT, lo, RES, P, pts
dt = ndimage.distance_transform_edt(F) * RES
for door in (0.9, 1.2):
    core = dt > door / 2                                                       # doorways (narrower than `door`) close
    seeds, n = ndimage.label(core)
    sizes = ndimage.sum(np.ones_like(seeds), seeds, index=np.arange(1, n + 1)) * RES * RES
    keep = np.flatnonzero(sizes >= 1.0) + 1; seeds = np.where(np.isin(seeds, keep), seeds, 0)
    mk = np.zeros_like(seeds, np.int32); mk[seeds > 0] = seeds[seeds > 0]; mk[~F] = -1
    rooms = ndimage.watershed_ift((255 * (1 - np.clip(dt / max(dt.max(), 1e-9), 0, 1))).astype(np.uint8), mk)
    areas = sorted([float((rooms == k).sum() * RES * RES) for k in keep], reverse=True)
    print(f"[{tag}] door width {door} m: {len(keep)} rooms; areas (m2): {[round(a, 1) for a in areas]}")
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
rng = np.random.default_rng(3); cols = rng.uniform(0.3, 1.0, (rooms.max() + 2, 3)); img = np.ones(rooms.shape + (3,))
for k in keep: img[rooms == k] = cols[k]
img[HIT] = 0.1
plt.figure(figsize=(9, 9)); plt.imshow(img, origin="lower"); plt.axis("off"); plt.title(f"{tag}: rooms from free space (door 1.2 m)")
plt.savefig(f"q8_{tag}.png", dpi=70, bbox_inches="tight")
