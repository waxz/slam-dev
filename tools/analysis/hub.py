import sys, math, numpy as np
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "scripts"))
import eval_relations as ER
z = np.load("/mnt/disk-1/datasets/freiburg/aces/data.npz"); t, S, ang = z["t"], z["scans"], z["angles"]
te, E = ER.load_tum("/mnt/disk-1/datasets/slam_runs/20261218-022617-aces-fefix_gt03/out.tum")
assert len(E) == len(t)
# the hub: where the two most-travelled corridors cross (trajectory histograms)
hx, ex = np.histogram(E[:, 0], bins=np.arange(E[:, 0].min(), E[:, 0].max() + 1, 1.0))
hy, ey = np.histogram(E[:, 1], bins=np.arange(E[:, 1].min(), E[:, 1].max() + 1, 1.0))
cx, cy = ex[np.argmax(hx)] + 0.5, ey[np.argmax(hy)] + 0.5
print(f"hub near ({cx:.1f}, {cy:.1f})")
np.save("hub.npy", np.array([cx, cy]))
