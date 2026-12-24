"""faults.py: the damaged stream is a valid recording, and only the chosen sweeps change."""
import io
import json
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import faults  # noqa: E402
import lid  # noqa: E402


def recording(path, n=10):
    out, off = io.BytesIO(), []
    meta = json.dumps({"extrinsics": {}}).encode()
    out.write(b"LID1" + struct.pack("<II", lid.VERSION, len(meta)) + meta)
    out.write(b"\0" * (lid.pad8(out.tell()) - out.tell()))
    rng = np.random.default_rng(0)

    def rec(kind, t, p):
        out.write(lid.REC_HEAD.pack(kind, 0, 0, len(p), t) + p + b"\0" * (lid.pad8(len(p)) - len(p)))

    for k in range(n):
        p = np.zeros(1000, lid.POINT)
        for a in "xyz":
            p[a] = rng.uniform(2, 9, 1000)
        off.append(out.tell())
        rec(lid.LIDAR, 5 + 0.1 * k, lid.LIDAR_HEAD.pack(1, k, 1000, 0, 5 + 0.1 * k, 5.1 + 0.1 * k) + p.tobytes())
        for j in range(10):
            rec(lid.IMU, 5 + 0.1 * k + 0.01 * j, lid.IMU_MSG.pack(5 + 0.1 * k + 0.01 * j, *[0.0] * 6, 10 * k + j, 0))
    io_ = out.tell()
    out.write(b"IDX1" + struct.pack("<Q", n) + np.asarray(off, "<u8").tobytes() + struct.pack("<Q", io_) + b"LIDE")
    path.write_bytes(out.getvalue())
    return path


def read(b):
    """[(kind, stamp, payload)] of a stream; it must end with the index mark."""
    off, r = lid.pad8(12 + struct.unpack_from("<I", b, 8)[0]), []
    while b[off:off + 4] != b"IDX1":
        kind, _s, _r, size, stamp = lid.REC_HEAD.unpack_from(b, off)
        r.append((kind, stamp, b[off + 16:off + 16 + size]))
        off += 16 + lid.pad8(size)
    return r


def damaged(path, *f):
    out = io.BytesIO()
    n = faults.stream(path, [faults.parse(x) for x in f], out)
    return n, read(out.getvalue())


def test_only_the_chosen_sweeps_change(tmp_path):
    p = recording(tmp_path / "r.lid")
    n0, clean = damaged(p)
    assert n0 == 0 and sum(k == lid.LIDAR for k, *_ in clean) == 10 and sum(k == lid.IMU for k, *_ in clean) == 100
    for kind, sweeps in (("drop", 7), ("double", 13), ("empty", 10), ("blocked", 10), ("noise", 10), ("turned", 10)):
        n, r = damaged(p, f"{kind}:0.25:0.3")
        L = [q for q in r if q[0] == lid.LIDAR]
        assert (n, len(L)) == (3, sweeps), kind
        good = {q[1]: q[2] for q in clean if q[0] == lid.LIDAR}
        for _k, t, b in L:
            assert (b == good[t]) == (not 5.25 <= t < 5.55 or kind == "double"), (kind, t)
    r = [np.linalg.norm([lid.parse_lidar(b)[2][a] for a in "xyz"], axis=0) for k, t, b in damaged(p, "blocked:0.25:0.1")[1] if k == lid.LIDAR and 5.25 < t < 5.35]
    assert len(r) == 1 and 0.99 < r[0].min() and r[0].max() < 1.51
    assert sum(k == lid.IMU for k, *_ in damaged(p, "imu:0.2:0.5")[1]) == 50


def test_bad_fault_is_refused():
    for t in ("fire:1:1", "drop:1", "drop:x:1"):
        with pytest.raises(ValueError):
            faults.parse(t)
