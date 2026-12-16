"""Beam-model front end v2: point-to-line ICP (GICP-style local lines) against submap point clouds,
compiled correlative search for inter-submap constraints, submaps + pose graph.

Local pose update per scan: odometry prediction -> beams deskewed with the odometry motion over the sweep ->
point-to-line Gauss-Newton against the submap's own endpoints (local line fit on the k nearest map points,
no grid quantisation) -> interpolate beam poses between scan poses -> write endpoints/rays to the submaps.
"""

import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).parent / "beam_ekf"))
sys.path.insert(0, str(Path(__file__).parent / "cartographer"))
sys.path.insert(0, str(Path(__file__).parent))
import beam_slam
import pose_graph_replay as pgr
import scanmatch
from beam_ekf_test import vel
from evaluate import load_tum
from map_metrics import evaluate_map

RES = 0.03
R = 14.0
RANGE = 14.0
PRI_T, PRI_R = 0.02, 0.01
W_INTRA = (1e5, 1e5)
W_INTER = (1e4, 1e5)
MINCOUNT = 3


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


class Sub:
    def __init__(self, k, T, n):
        self.k, self.T, self.nodes, self.count = k, np.array(T, float), [], 0
        self.hits = np.zeros((n, n), np.float32)
        self.miss = np.zeros((n, n), np.float32)
        self.pts = []
        self.tree = None
        self.P = None
        self.score = None

    def build_tree(self, cap=80000):
        if not self.pts:
            return
        P = np.concatenate(self.pts)
        if len(P) > cap:
            P = P[:: int(np.ceil(len(P) / cap))]
        self.P = np.vstack([P, [[np.nan, np.nan]]])
        self.tree = cKDTree(P, leafsize=24, balanced_tree=False, compact_nodes=False)

    def build_score(self):
        occ = (self.hits >= 2) & (self.hits / (self.hits + self.miss + 1e-9) > 0.3)
        if occ.sum() < 200:
            return
        d = distance_transform_edt(~occ) * RES
        self.score = np.exp(-0.5 * (d / 0.05) ** 2).astype(np.float32)


def icp(sm, r, ang, frac, q, dl, sig=0.03, iters=8, kn=6, maxd=0.3, est_dl=False):
    """Point-to-line GN on the scan pose in the submap frame; returns pose, inlier fraction, rmse."""
    ok = np.isfinite(r) & (r > 0.15) & (r < RANGE)
    r, a, f = r[ok], ang[ok], frac[ok][:, None]
    q0, q = q.copy(), q.copy()
    dl0, dl = np.array(dl, float), np.array(dl, float)
    pri = np.diag([1 / PRI_T**2, 1 / PRI_T**2, 1 / PRI_R**2])
    sdl = np.r_[
        0.003 + 0.02 * np.abs(dl0[:2]), 0.002 + 0.02 * abs(dl0[2])
    ]  # sigma of the sweep motion around odometry
    pri_dl = np.diag(1 / sdl**2)
    inl, rmse = 0.0, 1.0
    for _ in range(iters):
        ps = q + f * dl
        th = ps[:, 2] + a
        pt = np.c_[ps[:, 0] + r * np.cos(th), ps[:, 1] + r * np.sin(th)]
        _dd, ii = sm.tree.query(pt, k=kn, distance_upper_bound=maxd)
        Pn = sm.P[ii]  # (n, k, 2), nan where missing
        msk = np.isfinite(Pn[..., 0])
        cnt = msk.sum(1)
        good = cnt >= 4
        Pz = np.where(msk[..., None], Pn, 0.0)
        mu = Pz.sum(1) / np.maximum(cnt, 1)[:, None]
        D = np.where(msk[..., None], Pn - mu[:, None], 0.0)
        C = np.einsum("nki,nkj->nij", D, D) / np.maximum(cnt, 1)[:, None, None]
        ev, evec = np.linalg.eigh(C)
        nrm = evec[:, :, 0]
        good &= ev[:, 0] < 0.25 * ev[:, 1]
        res = np.einsum("ni,ni->n", nrm, pt - mu)
        good &= np.abs(res) < 0.15
        if good.sum() < 30:
            break
        w = (
            np.where(
                np.abs(res) < 2 * sig, 1.0, 2 * sig / np.maximum(np.abs(res), 1e-9)
            )
            * good
        )
        pv = pt - ps[:, :2]
        J = np.c_[nrm[:, 0], nrm[:, 1], -nrm[:, 0] * pv[:, 1] + nrm[:, 1] * pv[:, 0]]
        if est_dl:
            J6 = np.c_[J, f * J]
            Jw = J6 * w[:, None]
            A = Jw.T @ J6 / sig**2
            A[:3, :3] += pri
            A[3:, 3:] += pri_dl
            b = Jw.T @ res / sig**2
            b[:3] += pri @ (q - q0)
            b[3:] += pri_dl @ (dl - dl0)
            st6 = -np.linalg.solve(A, b)
            step = st6[:3]
            q = q + step
            dl = dl + st6[3:]
        else:
            A = (J * w[:, None]).T @ J / sig**2 + pri
            b = (J * w[:, None]).T @ res / sig**2 + pri @ (q - q0)
            step = -np.linalg.solve(A, b)
            q = q + step
        inl = float(np.mean(np.abs(res[good]) < 0.05))
        rmse = float(np.sqrt(np.mean(res[good] ** 2)))
        if np.abs(step).max() < 1e-5:
            break
    if est_dl:
        return q, dl, inl, rmse, int(good.sum())
    return q, inl, rmse, int(good.sum())


def run(
    sim,
    out_tum,
    key="odom_imu",
    S=100,
    chunk=5,
    search_every=4,
    min_score=0.3,
    log=False,
    loop=True,
    sig=0.03,
    ndiv=2,
    mode="odom",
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
    subs = [Sub(0, pose[0], G)]
    cons = []
    stride = max(1, N // 240)
    t0 = time.perf_counter()
    nloop = nopt = 0
    tcsm = tmatch = topt = 0.0

    def delta(i, th):
        thm = th + 0.5 * w[i] * dt
        return np.array([v[i] * dt * np.cos(thm), v[i] * dt * np.sin(thm), w[i] * dt])

    def active():
        return [s for s in subs if s.count < S]

    def insert_scan(i, a, b):
        r = scans[i].astype(float)
        okb = np.isfinite(r) & (r > 0.15) & (r < RANGE)
        sel = np.flatnonzero(okb)[::ndiv]
        for sm in active():
            qa, qb = comp(inv(sm.T), a), comp(inv(sm.T), b)
            bp = np.zeros((1, N, 3))
            bp[0] = qa + frac[:, None] * np.r_[qb[:2] - qa[:2], wrap(qb[2] - qa[2])]
            beam_slam.insert(
                scans, ang, bp, i, i + 1, sm.hits, sm.miss, -R, -R, RES, RANGE
            )
            th = bp[0, sel, 2] + ang[sel]
            sm.pts.append(
                np.c_[
                    bp[0, sel, 0] + r[sel] * np.cos(th),
                    bp[0, sel, 1] + r[sel] * np.sin(th),
                ]
            )
            sm.count += 1
            sm.nodes.append(i)
            cons.append((sm.k, i, 0, qa, *W_INTRA))

    def optimise(nfev):
        nonlocal nopt, topt
        a0 = time.perf_counter()
        ns = len(subs)
        x0 = np.r_[np.array([s.T for s in subs]).ravel(), pose[: cur[0] + 1].ravel()]
        x, _ = pgr.solve(x0, ns, cons, nfev=nfev)
        for k, s in enumerate(subs):
            s.T = x[3 * k : 3 * k + 3].copy()
        pose[: cur[0] + 1] = x[3 * ns :].reshape(-1, 3)
        nopt += 1
        topt += time.perf_counter() - a0

    cur = [0]
    for i in range(1, n):
        cur[0] = i
        m = active()[0]
        pred = pose[i - 1] + delta(i - 1, pose[i - 1][2])
        static = abs(v[i]) < 0.02 and abs(w[i]) < 0.02
        p = pred
        if m.tree is not None and m.count >= MINCOUNT:
            a0 = time.perf_counter()
            q = comp(inv(m.T), pred)
            dl = np.zeros(3) if static else delta(i, q[2])
            r_i = scans[i].astype(float)
            if mode == "odom":
                q, _, _, _ = icp(m, r_i, ang, frac, q, dl, sig)
            else:
                # pass 1: rigid scan against the local map -> pose
                q, _, _, _ = icp(m, r_i, ang, frac, q, np.zeros(3), sig, iters=5)
                if not static:
                    # pass 2: per-beam model corrects the scan: sweep motion estimated from the beams (odometry prior)
                    q, dl, _, _, _ = icp(
                        m, r_i, ang, frac, q, dl, sig, iters=6, est_dl=True
                    )
                # pass 3: match the corrected (deskewed) scan again
                q, _, _, _ = icp(m, r_i, ang, frac, q, dl, sig, iters=6)
            p = comp(m.T, q)
            tmatch += time.perf_counter() - a0
        pose[i] = p
        insert_scan(i - 1, pose[i - 1], pose[i])
        if i % (S // 2) == 0:
            subs.append(Sub(len(subs), pose[i], G))
            if loop:
                optimise(8)
        if i % chunk == 0 or i < 30:
            for sm in active():
                sm.build_tree()
        if loop and i % search_every == 0:
            for s in subs:
                if s.count < S or i in s.nodes or abs(i - s.nodes[-1]) < S // 2:
                    continue
                if np.hypot(*(pose[i, :2] - s.T[:2])) > 10.0:
                    continue
                if s.score is None:
                    s.build_score()
                    s.build_tree()
                    if s.score is None:
                        continue
                a0 = time.perf_counter()
                q0 = comp(inv(s.T), pose[i])
                r = scans[i].astype(float)
                bx, by, bt, sc = scanmatch.csm(
                    s.score,
                    R,
                    RES,
                    r,
                    ang,
                    q0[0],
                    q0[1],
                    q0[2],
                    0.5,
                    0.03,
                    0.105,
                    0.0175,
                    stride,
                )
                tcsm += time.perf_counter() - a0
                if sc >= min_score:
                    dl = np.zeros(3) if static else delta(i, bt)
                    qg, inl, _rm, ng = icp(
                        s, r, ang, frac, np.array([bx, by, bt]), dl, sig
                    )
                    if inl >= 0.5 and ng >= 100:
                        cons.append((s.k, i, 1, qg, *W_INTER))
                        nloop += 1
        if log and i % 400 == 0:
            print(i, f"subs {len(subs)} loop {nloop}", flush=True)
    if loop:
        optimise(40)
    el = time.perf_counter() - t0
    with open(out_tum, "w") as f:
        for t, p in zip(d["t"], pose, strict=True):
            f.write(
                f"{t:.6f} {p[0]} {p[1]} 0 0 0 {np.sin(p[2] / 2)} {np.cos(p[2] / 2)}\n"
            )
    return pose, {
        "ms": el / n * 1e3,
        "nloop": nloop,
        "nopt": nopt,
        "match_ms": tmatch / n * 1e3,
        "csm_s": tcsm,
        "opt_s": topt,
    }


if __name__ == "__main__":
    base = Path("/tmp/claude-0/s/840028564401/scratchpad/dx")
    for L in sys.argv[1:] or ["L1"]:
        sim = base / f"nz_{L}"
        out = base / f"pg2_{L}.tum"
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
