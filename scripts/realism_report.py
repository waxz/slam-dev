"""How far is the simulator from real lidar data, and how diverse is the training set?

Compares the real horizontal lidar of the official Cartographer bag with simulator scans:
 (1) sensor statistics: range noise vs range, isolated spikes, invalid returns;
 (2) scene-geometry statistics: observability (Fisher-information) features per scan,
     and how much of the real data lies inside the support of the training worlds.
"""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import learned_matcher as lm
import sim_generate as sg

S = Path("/tmp/claude-0/s/840028564401/scratchpad")
BINS = [(0.3, 2), (2, 5), (5, 10), (10, 20), (20, 60)]


def second_diff(r):
    e = r[:, 1:-1] - 0.5 * (r[:, :-2] + r[:, 2:])
    smooth = np.abs(r[:, 2:] - r[:, :-2]) < 0.1
    ok = smooth & np.isfinite(e)
    return e, ok, r[:, 1:-1]


def sensor_stats(name, scans, rmax):
    r = scans.astype(float)
    inval = np.mean(~np.isfinite(r) | (r <= 0.05))
    r = np.where((r > 0.05) & (r < rmax), r, np.inf)
    e, ok, rc = second_diff(r)
    out = [f"{name:16s} invalid {inval * 100:5.1f}%"]
    for lo, hi in BINS:
        m = ok & (rc >= lo) & (rc < hi)
        if m.sum() < 500:
            out.append("   -  ")
            continue
        mad = np.median(np.abs(e[m] - np.median(e[m])))
        out.append(f"{1.4826 * mad / np.sqrt(1.5) * 100:5.1f}")
    spikes = (np.abs(e) > 0.3) & ok
    out.append(f"spikes/1000 {spikes.sum() / ok.sum() * 1000:5.2f}")
    print("  ".join(out))


def geom_features(r, ang, rcap=15.0):
    """(log condition of translation information, normal-direction entropy, n)."""
    ok = np.isfinite(r) & (r > 0.2) & (r < rcap)
    p = np.c_[r * np.cos(ang), r * np.sin(ang)]
    n_pts = 0
    H = np.zeros((3, 3))
    hist = np.zeros(8)
    w = 5
    for i in range(w, len(r) - w, 3):
        idx = slice(i - w, i + w + 1)
        if not ok[idx].all():
            continue
        q = p[idx]
        c = q.mean(0)
        _, s, vt = np.linalg.svd(q - c, full_matrices=False)
        if s[1] > 0.03 * np.sqrt(len(q)) or s[0] < 0.1:  # not locally straight
            continue
        nrm = vt[1]
        j = np.r_[nrm, c[0] * nrm[1] - c[1] * nrm[0]]
        H += np.outer(j, j)
        hist[int((np.arctan2(nrm[1], nrm[0]) % np.pi) / np.pi * 8) % 8] += 1
        n_pts += 1
    if n_pts < 5:
        return None
    ev = np.linalg.eigvalsh(H[:2, :2])
    pr = hist / hist.sum()
    ent = -(pr[pr > 0] * np.log(pr[pr > 0])).sum()
    return [np.log10(max(ev[1], 1e-9) / max(ev[0], 1e-9)), ent, np.log10(n_pts)]


def features(scans, ang, n=300, mask=None, seed=0):
    rng = np.random.default_rng(seed)
    idx = rng.choice(len(scans), min(n, len(scans)), replace=False)
    out = []
    for i in idx:
        r = scans[i].astype(float)
        a = ang
        if mask is not None:
            r, a = r[mask], ang[mask]
        f = geom_features(r, a)
        if f is not None:
            out.append(f)
    return np.array(out)


def main():
    real = np.load(S / "dn/real_scans.npz")
    rs, ra = real["scans"], real["angles"]
    print("== sensor statistics: range noise sigma (cm) by range bin [m]")
    print("                  " + "           ".join(f"{lo}-{hi}" for lo, hi in BINS))
    sensor_stats("real (museum)", rs, float(real["range_max"]))
    for lab, d in (
        ("sim L0 (2cm)", "nz_L0"),
        ("sim L2 (5cm,2%,5%)", "nz_L2"),
        ("sim L3 (10cm,5%,10%)", "nz_L3"),
    ):
        z = np.load(S / f"dx/{d}/data.npz")
        sensor_stats(lab, z["scans"][::6][:1200], 20.0)
    # geometry
    print("\n== scene geometry (270 deg FoV like the real lidar)")
    mask_sim = np.abs(sg.np.linspace(-np.pi, np.pi, 1440, endpoint=False)) < np.radians(
        135
    )
    ang_sim = np.linspace(-np.pi, np.pi, 1440, endpoint=False)
    Freal = features(rs, ra)
    sets = {"real museum": Freal}
    for lab, d in (("sim rooms", "nz_L0"), ("sim warehouse", "w_full")):
        z = np.load(S / f"dx/{d}/data.npz")
        sets[lab] = features(z["scans"][::5], ang_sim, mask=mask_sim)
    rng = np.random.default_rng(3)
    tr = []
    while len(tr) < 400:
        segs, w, h = lm.world(rng)
        pose = np.r_[
            rng.uniform(1, w - 1), rng.uniform(1, h - 1), rng.uniform(-np.pi, np.pi)
        ]
        r = sg.raycast(pose, segs, ang_sim, rng, sigma=0.02)
        f = geom_features(r[mask_sim], ang_sim[mask_sim])
        if f is not None:
            tr.append(f)
    sets["training worlds"] = np.array(tr)
    for k, v in sets.items():
        print(
            f"{k:16s} n={len(v):3d}  log10 cond(trans info) median {np.median(v[:, 0]):.2f} "
            f"p10-p90 [{np.percentile(v[:, 0], 10):.2f},{np.percentile(v[:, 0], 90):.2f}]  "
            f"normal entropy median {np.median(v[:, 1]):.2f}  log10 #line pts {np.median(v[:, 2]):.2f}"
        )
    T = sets["training worlds"]
    sd = T.std(0)
    from scipy.spatial import cKDTree

    kt = cKDTree(T / sd)
    d_tt = kt.query(T / sd, k=2)[0][:, 1]
    thr = np.percentile(d_tt, 95)
    print(
        f"\ncoverage = share of frames within the training set's own 95th-percentile NN distance ({thr:.2f}):"
    )
    for k, v in sets.items():
        if k == "training worlds":
            continue
        dd = kt.query(v / sd, k=1)[0]
        print(f"  {k:14s} {np.mean(dd <= thr) * 100:5.1f} %")


if __name__ == "__main__":
    main()
