"""Extract optimised trajectory-node poses from a Cartographer .pbstream as TUM.

Records are 8-byte size + gzip'd proto. Dependency-free wire-format walk (no cartographer protos installed): finds every
message that holds a cartographer timestamp (100 ns ticks since 0001-01-01) next
to a Rigid3d (translation x,y,z + rotation x,y,z,w doubles).  These are the
scan-matched, loop-closure-optimised node poses, one per kept scan, stamped at
scan time, unlike the extrapolated map->base_link TF.
"""

import gzip
import struct
import sys

EPOCH_TICKS = 62135596800 * 10_000_000


def varint(b, i):
    r = s = 0
    while True:
        c = b[i]
        i += 1
        r |= (c & 0x7F) << s
        if c < 0x80:
            return r, i
        s += 7


def fields(b):
    i, out = 0, []
    while i < len(b):
        k, i = varint(b, i)
        f, w = k >> 3, k & 7
        if w == 0:
            v, i = varint(b, i)
        elif w == 1:
            v, i = b[i : i + 8], i + 8
        elif w == 2:
            n, i = varint(b, i)
            v, i = b[i : i + n], i + n
        elif w == 5:
            v, i = b[i : i + 4], i + 4
        else:
            raise ValueError
        out.append((f, w, v))
    return out


def vec(b, n, default):
    """Doubles by field number; proto3 omits zero-valued fields."""
    out = list(default)
    for f, w, v in fields(b):
        if w == 1 and 1 <= f <= n:
            out[f - 1] = struct.unpack("<d", v)[0]
    return out


def rigid(b):
    try:
        subs = {f: v for f, w, v in fields(b) if w == 2}
        if set(subs) != {1, 2}:
            return None
        return vec(subs[1], 3, [0, 0, 0]), vec(subs[2], 4, [0, 0, 0, 0])
    except Exception:
        return None


def walk(b, out, depth=0):
    if depth > 8:
        return
    try:
        fs = fields(b)
    except Exception:
        return
    ts = [v for _, w, v in fs if w == 0 and 6e17 < v < 7e17]
    if ts:
        for _, w, v in fs:
            if w == 2:
                r = rigid(v)
                if r:
                    out.append((ts[0], r))
    for _, w, v in fs:
        if w == 2 and len(v) > 8:
            walk(v, out, depth + 1)


def main(pb, out_tum, offset=1.0):
    with open(pb, "rb") as fh:
        raw = fh.read()
    i, out = 8, []  # skip the 8-byte magic number
    while i + 8 <= len(raw):
        n = struct.unpack("<Q", raw[i : i + 8])[0]
        i += 8
        msg = gzip.decompress(raw[i : i + n])
        if fields(msg)[:1] and fields(msg)[0][0] == 1 and fields(msg)[0][1] == 2:
            walk(
                msg, out
            )  # SerializedData.pose_graph only (odometry/imu records excluded)
        i += n
    seen = {}
    for ts, (t, q) in out:
        seen[ts] = (t, q)  # node poses (a node also appears once in the graph)
    with open(out_tum, "w") as f:
        for ts in sorted(seen):
            t, q = seen[ts]
            sec = (ts - EPOCH_TICKS) / 1e7 - offset
            f.write(f"{sec:.6f} {t[0]} {t[1]} 0 {q[0]} {q[1]} {q[2]} {q[3]}\n")
    print(len(seen), "nodes")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
