"""Beam-model local front end + submaps + pose graph (SE(2)), one pipeline.

Local pose update (per scan)
  * odometry predicts the scan pose; its motion over the sweep spreads the beams in time (no deskew when static)
  * Gauss-Newton scan-to-submap matching against the older of the two active submaps (distance-field of
    cells that are mostly hits), only the scan pose is estimated
  * once the next scan pose is known, the pose of every beam is interpolated between the two scan poses and the
    beams (endpoints and free-space rays) are written into both active submaps in the submap frame
Global refinement
  * graph: submap poses T_k, node (scan) poses p_i; intra constraints (node in submap, frozen at insertion),
    inter constraints (node vs a finished submap, correlative search + GN, gated by a score)
  * Huber-robust sparse least squares each time a submap finishes; map and trajectory are the optimised ones.
"""

import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter, map_coordinates

sys.path.insert(0, str(Path(__file__).parent / "beam_ekf"))
sys.path.insert(0, str(Path(__file__).parent / "cartographer"))
sys.path.insert(0, str(Path(__file__).parent))
import beam_slam
import pose_graph_replay as pgr
from beam_ekf_test import vel
from evaluate import load_tum
from map_metrics import evaluate_map

RES = 0.03
DGATE = 0.15
PROB = True  # match against a blurred hit-probability grid (smooth peak on every wall) instead of a distance field
BLUR = 1.5  # cells
SIGP = 0.25
R = 14.0  # submap half-extent [m]
RANGE = 14.0  # beams used for matching / mapping
PRI_T, PRI_R = (
    0.02,
    0.01,
)  # odometry-prediction sigma per scan: holds the pose in degenerate directions
W_INTRA = (1e5, 1e5)
W_INTER = (1e4, 1e5)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def comp(a, b):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array(
        [a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])]
    )


def inv(a):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([-(c * a[0] + s * a[1]), s * a[0] - c * a[1], -a[2]])


class Submap:
    def __init__(self, k, T, n):
        self.k, self.T, self.nodes = k, np.array(T, float), []
        self.hits = np.zeros((n, n), np.float32)
        self.miss = np.zeros((n, n), np.float32)
        self.dist = None
        self.count = 0

    def rebuild(self, minhits=2, ratio=0.3, keep32=False):
        if PROB:
            p = np.where(
                self.hits >= minhits, self.hits / (self.hits + self.miss + 1e-9), 0.0
            )
            if (p > ratio).sum() < 200:
                return False
            P = np.clip(gaussian_filter(p.astype(np.float32), BLUR) * 4.0, 0.0, 1.0)
            self.dist = P.astype(np.float32) if keep32 else P
            return True
        occ = (self.hits >= minhits) & (
            self.hits / (self.hits + self.miss + 1e-9) > ratio
        )
        if occ.sum() < 200:
            return False
        d = distance_transform_edt(~occ) * RES
        self.dist = d.astype(np.float32) if keep32 else d
        return True


def sample(dist, p):
    """distance and gradient at submap-frame points p (N,2); cell centres at (i+0.5)*RES - R."""
    u = (p[:, 0] + R) / RES - 0.5
    v = (p[:, 1] + R) / RES - 0.5
    c = np.vstack([v, u])
    d = map_coordinates(dist, c, order=1, mode="nearest")
    gx = (
        map_coordinates(dist, np.vstack([v, u + 1]), order=1, mode="nearest")
        - map_coordinates(dist, np.vstack([v, u - 1]), order=1, mode="nearest")
    ) / (2 * RES)
    gy = (
        map_coordinates(dist, np.vstack([v + 1, u]), order=1, mode="nearest")
        - map_coordinates(dist, np.vstack([v - 1, u]), order=1, mode="nearest")
    ) / (2 * RES)
    return d, gx, gy


def gn(dist, r, ang, frac, q, dl, sig, iters=6):
    """Refine scan pose q (submap frame); beam j cast from q + frac_j * dl."""
    ok = np.isfinite(r) & (r > 0.15) & (r < RANGE)
    r, a, f = r[ok], ang[ok], frac[ok][:, None]
    p0 = q.copy()
    q = q.copy()
    SIGM = SIGP if PROB else sig
    pri = np.diag([1 / PRI_T**2, 1 / PRI_T**2, 1 / PRI_R**2])
    for _ in range(iters):
        ps = q + f * dl
        th = ps[:, 2] + a
        px = ps[:, 0] + r * np.cos(th)
        py = ps[:, 1] + r * np.sin(th)
        d, g1, g2 = sample(dist, np.c_[px, py])
        if PROB:
            d, g1, g2 = 1.0 - d, -g1, -g2
            wt = np.ones_like(d)
        else:
            wt = 1.0 / np.maximum(1.0, np.abs(d) / (2 * sig))
            wt[d > DGATE] = 0.0
        J = np.c_[g1, g2, -(py - ps[:, 1]) * g1 + (px - ps[:, 0]) * g2]
        A = (J * wt[:, None]).T @ J / SIGM**2 + pri
        b = (J * wt[:, None]).T @ d / SIGM**2 + pri @ (q - p0)
        step = -np.linalg.solve(A, b)
        q = q + step
        if np.abs(step).max() < 1e-5:
            break
    return q


def score(dist, r, ang, q, sig=0.05):
    ok = np.isfinite(r) & (r > 0.15) & (r < RANGE)
    th = q[2] + ang[ok]
    p = np.c_[q[0] + r[ok] * np.cos(th), q[1] + r[ok] * np.sin(th)]
    d = sample(dist, p)[0]
    if PROB:
        return float(np.mean(d)) if ok.any() else 0.0
    return float(np.mean(np.exp(-0.5 * (d / sig) ** 2))) if ok.any() else 0.0


def csm(
    dist,
    r,
    ang,
    q,
    win=0.5,
    step=0.05,
    awin=np.radians(6),
    astep=np.radians(1.0),
    nb=240,
):
    """Correlative search around q; returns best pose and score (subsampled beams)."""
    ok = np.flatnonzero(np.isfinite(r) & (r > 0.15) & (r < RANGE))
    ok = ok[:: max(1, len(ok) // nb)]
    rr, aa = r[ok], ang[ok]
    off = np.arange(-win, win + 1e-9, step)
    best = (-1.0, q)
    for da in np.arange(-awin, awin + 1e-9, astep):
        th = q[2] + da + aa
        bx, by = rr * np.cos(th), rr * np.sin(th)
        X = (q[0] + off[:, None, None] + bx[None, None, :]) + 0 * off[None, :, None]
        Y = (q[1] + off[None, :, None] + by[None, None, :]) + 0 * off[:, None, None]
        d = sample(dist, np.c_[X.ravel(), Y.ravel()])[0].reshape(X.shape)
        s = d.mean(-1) if PROB else np.exp(-0.5 * (d / 0.05) ** 2).mean(-1)
        i = np.unravel_index(np.argmax(s), s.shape)
        if s[i] > best[0]:
            best = (
                float(s[i]),
                np.array([q[0] + off[i[0]], q[1] + off[i[1]], q[2] + da]),
            )
    return best[1], best[0]


def run(
    sim,
    out_tum,
    key="odom_imu",
    S=100,
    sig=0.05,
    chunk=5,
    search_every=8,
    loop=True,
    min_score=0.35,
    log=False,
    oracle=False,
    dmode="odom",
    imode="interp",
):
    d = dict(np.load(Path(sim) / "data.npz"))
    n = len(d["t"])
    dt = float(d["scan_period"])
    v, w = vel(d[key], dt)
    scans = d["scans"].astype(np.float32)
    ang = d["angles"]
    N = len(ang)
    frac = np.arange(N) / N
    G = int(2 * R / RES)
    pose = np.zeros((n, 3))
    pose[0] = d["gt"][0]
    subs = [Submap(0, pose[0], G)]
    cons = []  # (submap k, node i, tag, z, wt, wr)
    t0 = time.perf_counter()
    nloop = 0
    nopt = 0
    tmatch = tcsm = topt = 0.0

    def delta(i, th):
        thm = th + 0.5 * w[i] * dt
        return np.array([v[i] * dt * np.cos(thm), v[i] * dt * np.sin(thm), w[i] * dt])

    def insert_scan(i, a, b):
        """scan i fired between node poses a and b (global); write it into the active submaps."""
        for sm in active():
            qa, qb = comp(inv(sm.T), a), comp(inv(sm.T), b)
            if imode == "rigid":
                qb = qa
            bp = np.zeros((1, N, 3))
            bp[0] = qa + frac[:, None] * np.r_[qb[:2] - qa[:2], wrap(qb[2] - qa[2])]
            beam_slam.insert(
                scans, ang, bp, i, i + 1, sm.hits, sm.miss, -R, -R, RES, RANGE
            )
            sm.count += 1
            sm.nodes.append(i)
            cons.append((sm.k, i, 0, qa, *W_INTRA))

    def active():
        return [s for s in subs if s.count < S]

    def optimise():
        nonlocal nopt, topt
        a = time.perf_counter()
        ns = len(subs)
        nn = len(pose_hist)
        x0 = np.r_[np.array([s.T for s in subs]).ravel(), pose[:nn].ravel()]
        x, _ = pgr.solve(x0, ns, cons)
        for k, s in enumerate(subs):
            s.T = x[3 * k : 3 * k + 3].copy()
        pose[:nn] = x[3 * ns :].reshape(-1, 3)
        nopt += 1
        topt += time.perf_counter() - a

    pose_hist = [0]
    for i in range(1, n):
        pose_hist.append(i)
        act = active()
        m = act[0]  # oldest active submap
        pred = pose[i - 1] + delta(i - 1, pose[i - 1][2])
        static = abs(v[i]) < 0.02 and abs(w[i]) < 0.02
        p = pred
        if m.dist is not None and m.count >= 15:
            a = time.perf_counter()
            q = comp(inv(m.T), pred)
            dl = np.zeros(3) if (static or dmode == "none") else delta(i, q[2])
            q = gn(m.dist, scans[i].astype(float), ang, frac, q, dl, sig)
            p = comp(m.T, q)
            tmatch += time.perf_counter() - a
        pose[i] = p
        if oracle:
            insert_scan(i - 1, d["gt"][i - 1].astype(float), d["gt"][i].astype(float))
        else:
            insert_scan(i - 1, pose[i - 1], pose[i])
        # grow a new submap every S/2 scans
        if i % (S // 2) == 0:
            subs.append(Submap(len(subs), d["gt"][i] if oracle else pose[i], G))
            if loop:
                optimise()
        if i % chunk == 0:
            for sm in active():
                sm.rebuild()
        # inter constraints: node vs finished submaps nearby
        if loop and i % search_every == 0:
            fin = [s for s in subs if s.count >= S]
            for s in fin:
                if i in s.nodes or abs(i - s.nodes[-1]) < S // 2:
                    continue
                if np.hypot(*(pose[i, :2] - s.T[:2])) > 10.0:
                    continue
                if s.dist is None or s.dist.dtype != np.float32:
                    s.rebuild(keep32=True)
                a = time.perf_counter()
                q0 = comp(inv(s.T), pose[i])
                qc, sc = csm(s.dist, scans[i].astype(float), ang, q0)
                tcsm += time.perf_counter() - a
                if sc >= min_score:
                    dl = np.zeros(3) if static else delta(i, qc[2])
                    qg = gn(s.dist, scans[i].astype(float), ang, frac, qc, dl, sig)
                    sc2 = score(s.dist, scans[i].astype(float), ang, qg)
                    if sc2 >= min_score:
                        cons.append((s.k, i, 1, qg, *W_INTER))
                        nloop += 1
        if log and i % 400 == 0:
            print(i, f"subs {len(subs)} loop {nloop}", flush=True)
    for sm in subs:
        if sm.dist is None:
            sm.rebuild(keep32=True)
    if loop:
        optimise()
    el = time.perf_counter() - t0
    with open(out_tum, "w") as f:
        for t, p in zip(d["t"], pose, strict=True):
            f.write(
                f"{t:.6f} {p[0]} {p[1]} 0 0 0 {np.sin(p[2] / 2)} {np.cos(p[2] / 2)}\n"
            )
    return pose, dict(
        ms=el / n * 1e3,
        nloop=nloop,
        nopt=nopt,
        tmatch=tmatch / n * 1e3,
        tcsm=tcsm,
        topt=topt,
    )


if __name__ == "__main__":
    base = Path("/tmp/claude-0/s/840028564401/scratchpad/dx")
    for L in sys.argv[1:] or ["L1", "L2", "L3"]:
        sim = base / f"nz_{L}"
        out = base / f"bs_pg_{L}.tum"
        pose, info = run(sim, out, log=True)
        gt = load_tum(sim / "gt.tum")
        ate = np.sqrt(np.mean(np.sum((pose[:, :2] - gt[:, 1:3]) ** 2, 1)))
        m = evaluate_map(sim, out, deskew=True, stride=5)
        print(
            L,
            f"ATE {ate * 100:.2f} cm",
            {k: round(float(x), 2) for k, x in info.items()},
            json.dumps(
                {
                    k: round(float(x), 3)
                    for k, x in m.items()
                    if k in ("thickness_med", "ghost_frac")
                }
            ),
            flush=True,
        )
