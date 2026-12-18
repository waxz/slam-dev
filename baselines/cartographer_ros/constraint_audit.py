"""Audit Cartographer's global pose graph against ground truth.

Reads the constraints stored in a .pbstream (submap_id, node_id, tag, relative pose) and, for each,
computes how far the measured relative pose is from the ground-truth relative pose, and how far
the optimiser left the final graph from that measurement. Tells true from false loop closures.
"""

import gzip
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).parent.parent))
from evaluate import load_tum
from pbstream_nodes import fields, vec


def rigid(b):
    subs = {f: v for f, w, v in fields(b) if w == 2}
    return vec(subs.get(1, b""), 3, [0, 0, 0]), vec(subs.get(2, b""), 4, [0, 0, 0, 0])


def pose2(r):
    (t, q) = r
    return np.array([t[0], t[1], 2 * np.arctan2(q[2], q[3])])


def comp(a, b):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array(
        [a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]]
    )


def inv(a):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([-(c * a[0] + s * a[1]), s * a[0] - c * a[1], -a[2]])


def wrap(x):
    return (x + np.pi) % (2 * np.pi) - np.pi


def parse(pb):
    raw = Path(pb).read_bytes()
    i = 8
    while i + 8 <= len(raw):
        n = struct.unpack("<Q", raw[i : i + 8])[0]
        i += 8
        m = gzip.decompress(raw[i : i + n])
        i += n
        fs = fields(m)
        if fs and fs[0][0] == 1 and fs[0][1] == 2:
            pg = fields(fs[0][2])
            break
    cons = []
    for f, _, v in pg:
        if f != 2:
            continue
        d = {a: x for a, b, x in fields(v) if b != 1}
        dd = {a: x for a, b, x in fields(v) if b == 1}
        sub = {a: x for a, _, x in fields(d[1])}.get(2, 0) if d[1] else 0
        node = {a: x for a, _, x in fields(d[2])}.get(2, 0) if d[2] else 0
        z = pose2(rigid(d[3]))
        cons.append(
            (
                sub,
                node,
                d.get(5, 0),
                z,
                struct.unpack("<d", dd[6])[0],
                struct.unpack("<d", dd[7])[0],
            )
        )
    tr = next(fields(v) for f, _, v in pg if f == 4)
    nodes = [
        pose2(rigid(next(x for a, b, x in fields(c) if a == 5)))
        for a, _, c in tr
        if a == 1
    ]
    subs = {}
    k = 0
    for a, _, c in tr:
        if a == 2:
            fl = fields(c)
            idx = next((x for aa, bb, x in fl if aa == 2), 0)
            subs[idx] = pose2(rigid(next(x for aa, bb, x in fl if aa == 1)))
            k += 1
    return cons, np.array(nodes), subs


def audit(
    pb,
    est_tum,
    gt_tum,
):
    cons, nodes, subs = parse(pb)
    est = load_tum(est_tum)
    gt = load_tum(gt_tum)
    gx = np.stack([np.interp(est[:, 0], gt[:, 0], gt[:, k]) for k in (1, 2)], 1)
    gyaw = np.interp(est[:, 0], gt[:, 0], np.unwrap(2 * np.arctan2(gt[:, 6], gt[:, 7])))
    gtn = np.c_[gx, gyaw]
    # Express GT in Cartographer's frame (aligned on the first node); a submap's origin
    # is the first node's translation with the frame's (identity) orientation.
    gtn = np.array([comp(comp(nodes[0], inv(gtn[0])), g) for g in gtn])
    first = {}
    for s, n, tag, *_ in cons:
        if tag == 0:
            first[s] = min(first.get(s, 10**9), n)
    rows = []
    for s, n, tag, z, wt, _wr in cons:
        if s not in first:
            continue
        zt = comp(inv(np.r_[gtn[first[s]][:2], 0.0]), gtn[n])
        e = comp(inv(zt), z)  # measured vs true relative pose
        fin = comp(inv(subs[s]), nodes[n])  # what the optimiser left
        r = comp(inv(z), fin)
        rows.append(
            (
                s,
                n,
                tag,
                np.hypot(e[0], e[1]),
                abs(wrap(e[2])),
                np.hypot(r[0], r[1]),
                abs(wrap(r[2])),
                wt,
                first[s],
            )
        )
    return np.array(rows), nodes, subs, gtn, first


if __name__ == "__main__":
    A, nodes, subs, gtn, first = audit(*sys.argv[1:4])
    for name, tag in (("intra-submap", 0), ("inter-submap (loop closure)", 1)):
        a = A[A[:, 2] == tag]
        bad = (a[:, 3] > 0.3) | (a[:, 4] > np.radians(5))
        print(
            f"{name}: n={len(a)}  measured-vs-truth translation error median {np.median(a[:, 3]) * 100:.1f} cm "
            f"p90 {np.percentile(a[:, 3], 90) * 100:.1f} cm; false (>0.3 m or >5 deg): {bad.sum()} ({bad.mean() * 100:.1f} %)"
        )
        print(
            f"   residual left by optimiser: true constraints median {np.median(a[~bad, 5]) * 100:.1f} cm, "
            f"false constraints median {np.median(a[bad, 5]) * 100 if bad.any() else float('nan'):.1f} cm"
        )
