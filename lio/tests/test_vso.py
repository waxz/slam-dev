"""vslam/vso.py: what the writer sends the reader gets; other prints stay out of the stream; the clock obeys its commands."""
import io
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

V = Path(__file__).resolve().parents[2] / "vslam"
sys.path.insert(0, str(V))
import vso  # noqa: E402

CODE = """
import sys; sys.path.insert(0, sys.argv[1]); import vso, os
o = vso.Writer("x", cam=1, gravity=True); print("noise"); os.system("echo more noise")
o.frame(1.5, (1, 2, 3), (0, 0, 0, 1), False, 7.5, [[10, 20, 3], [30, 40, 0]]); o.frame(1.6, (0, 0, 0), (0, 0, 0, 1), True, 1, [])
o.points(1.6, [[1, 2, 3]], [70000]); o.final([[1, 2, 3, 4, 0, 0, 0, 1]]); o.end(frames=2)
"""


def test_round_trip():
    r = subprocess.run([sys.executable, "-c", CODE, str(V)], capture_output=True, timeout=30)
    m = list(vso.read(io.BytesIO(r.stdout)))
    assert [k for k, *_ in m] == [vso.START, vso.FRAME, vso.FRAME, vso.POINTS, vso.FINAL, vso.END] and b"noise" in r.stderr
    assert m[0][2] == {"label": "x", "cam": 1, "gravity": True} and m[5][2] == {"frames": 2}
    p, q, ok, ms, tr = m[1][2]
    assert m[1][1] == 1.5 and p == (1, 2, 3) and not ok and ms == 7.5 and tr.tolist() == [[10, 20, 3], [30, 40, 0]] and len(m[2][2][4]) == 0
    assert m[3][2][0].tolist() == [[1, 2, 3]] and m[3][2][1].tolist() == [70000] and np.allclose(m[4][2], [[1, 2, 3, 4, 0, 0, 0, 1]])
    assert len(list(vso.read(io.BytesIO(r.stdout[:-3])))) == 5  # cut: what was whole is kept
    with pytest.raises(ValueError):
        list(vso.read(io.BytesIO(b"Hello, this is a print, not a stream")))


def test_clock():
    c = vso.Clock(2.0, control=io.StringIO(""))
    t = time.monotonic()
    assert c.wait(10.0) and c.wait(10.4)
    assert 0.18 < time.monotonic() - t < 0.35
    c._listen(io.StringIO("speed 0\n"))
    t = time.monotonic()
    assert c.wait(500.0) and time.monotonic() - t < 0.05
    c._listen(io.StringIO("stop\n"))
    assert not c.wait(501.0)
