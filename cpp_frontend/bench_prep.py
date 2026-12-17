"""Input for matcher_bench: scans deskewed with ground-truth poses (a matcher-only test, evaluation side).

    python3 bench_prep.py <seq_or_sim_dir> <out.bin> [--every 20] [--rmax 20]

For every scan inside a ground-truth segment: the ground-truth pose at the stamp (x, y, yaw) and the scan's points in
that pose's frame, each beam placed with the ground-truth pose at its own time (so motion during the sweep is
removed exactly and only the matcher is tested). Scans flagged ``test`` (every --every-th, with 3 s of ground truth
before them) are the ones matched. Binary: int32 n; per scan: float64 x, y, yaw; int32 test; int32 m; float32 xy[m*2].
"""

import argparse
from pathlib import Path

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("seq")
    ap.add_argument("out")
    ap.add_argument("--every", type=int, default=20)
    ap.add_argument("--rmax", type=float, default=20.0)
    ap.add_argument("--traj", default=None, help="TUM trajectory to place the scans with (default: gt.tum)")
    ap.add_argument("--all", action="store_true", help="every scan inside the trajectory, test = odd scans")
    a = ap.parse_args()
    seq = Path(a.seq)
    d = np.load(seq / "data.npz")
    g = np.loadtxt(a.traj if a.traj else seq / "gt.tum", ndmin=2)
    g = g[np.argsort(g[:, 0])]
    gyaw = np.unwrap(2 * np.arctan2(g[:, 6], g[:, 7]))
    t, ang, R = d["t"], d["angles"], d["scans"].astype(float)
    n_b = R.shape[1]
    bt = d["beam_time"] if "beam_time" in d.files else np.arange(n_b) / n_b * float(d["scan_period"])
    gap = np.r_[False, np.diff(g[:, 0]) > 1.0]
    seg_id = np.cumsum(gap)

    def seg_of(tq):
        j = np.clip(np.searchsorted(g[:, 0], tq), 1, len(g) - 1)
        inside = (tq >= g[0, 0]) & (tq <= g[-1, 0]) & (g[j, 0] - g[j - 1, 0] < 1.0)
        return np.where(inside, seg_id[j], -1)

    def pose(tq):
        return np.c_[np.interp(tq, g[:, 0], g[:, 1]), np.interp(tq, g[:, 0], g[:, 2]), np.interp(tq, g[:, 0], gyaw)]

    rows = []
    for i in range(len(t)):
        tb = t[i] + bt
        s = seg_of(np.r_[t[i], tb[-1]])
        if s[0] < 0 or s[0] != s[1]:
            continue
        r = R[i]
        ok = np.isfinite(r) & (r > 0.15) & (r < a.rmax)
        Pb = pose(tb[ok])
        th = Pb[:, 2] + ang[ok]
        W = np.c_[Pb[:, 0] + r[ok] * np.cos(th), Pb[:, 1] + r[ok] * np.sin(th)]
        P0 = pose(np.r_[t[i]])[0]
        c, sn = np.cos(P0[2]), np.sin(P0[2])
        L = (W - P0[:2]) @ np.array([[c, -sn], [sn, c]])  # into the frame of the pose at the stamp
        early = seg_of(np.r_[t[i] - 3.0])[0] == s[0]
        test = (i % 2 == 1) if a.all else (early and i % a.every == 0)
        rows.append((P0, int(test), L.astype(np.float32)))
    with open(a.out, "wb") as f:
        np.array([len(rows)], "<i4").tofile(f)
        for P0, test, L in rows:
            np.asarray(P0, "<f8").tofile(f)
            np.array([test, len(L)], "<i4").tofile(f)
            L.astype("<f4").tofile(f)
    print(f"{a.out}: {len(rows)} scans, {sum(r[1] for r in rows)} test scans")


if __name__ == "__main__":
    main()
