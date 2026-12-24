"""VSO1, the stream from a visual front end to the web UI (README.md): writer, reader, and the clock that plays a recording."""
import json
import os
import struct
import sys
import threading
import time

import numpy as np

HEAD = struct.Struct("<BBHId")
START, FRAME, POINTS, FINAL, END = 10, 11, 12, 13, 14
FRAME_HEAD = struct.Struct("<7difI")
POINT = np.dtype([("p", "<f4", 3), ("id", "<u4")])


class Writer:
    """Takes over the standard output; prints of other code go to standard error from then on."""

    def __init__(self, label, cam=0, gravity=False):
        self.f = os.fdopen(os.dup(1), "wb", buffering=0)
        os.dup2(2, 1)
        self.record(START, 0.0, json.dumps({"label": label, "cam": cam, "gravity": gravity}).encode())

    def record(self, kind, stamp, payload):
        self.f.write(HEAD.pack(kind, 0, 0, len(payload), stamp) + payload)

    def frame(self, stamp, p, q, ok, ms, tracks):
        tr = np.asarray(tracks, "<f4").reshape(-1, 3)
        self.record(FRAME, stamp, FRAME_HEAD.pack(*p, *q, int(ok), ms, len(tr)) + tr.tobytes())

    def points(self, stamp, X, ids):
        a = np.zeros(len(X), POINT)
        a["p"], a["id"] = X, ids
        self.record(POINTS, stamp, a.tobytes())

    def final(self, rows):
        self.record(FINAL, 0.0, np.asarray(rows, "<f8").reshape(-1, 8).tobytes())

    def end(self, **summary):
        self.record(END, 0.0, json.dumps(summary).encode())


def read(f):
    """(kind, stamp, payload) until the stream ends; payload parsed: START, END a dict; FRAME (p, q, ok, ms, tracks); POINTS (positions, numbers); FINAL an array."""
    def take(n):
        b = b""
        while len(b) < n:
            c = f.read(n - len(b))
            if not c:
                return None
            b += c
        return b

    while (h := take(HEAD.size)) is not None:
        kind, _cam, _zero, size, stamp = HEAD.unpack(h)
        if not START <= kind <= END or size > 1 << 28:
            raise ValueError(f"not a VSO1 stream (kind {kind}, {size} bytes)")
        d = take(size)
        if d is None:
            return
        if kind in (START, END):
            d = json.loads(d)
        elif kind == FRAME:
            v = FRAME_HEAD.unpack_from(d)
            d = v[:3], v[3:7], bool(v[7]), v[8], np.frombuffer(d, "<f4", 3 * v[9], FRAME_HEAD.size).reshape(-1, 3)
        elif kind == POINTS:
            a = np.frombuffer(d, POINT)
            d = a["p"], a["id"]
        else:
            d = np.frombuffer(d, "<f8").reshape(-1, 8)
        yield kind, stamp, d


class Clock:
    """Plays stamps at a speed; obeys the lines on standard input."""

    def __init__(self, speed=1.0, control=None):
        self.speed, self.paused, self.stopped = speed, False, False
        self.t0 = self.w0 = None
        self.cv = threading.Condition()
        threading.Thread(target=self._listen, args=(control or sys.stdin,), daemon=True).start()

    def _listen(self, f):
        for line in f:
            w = line.split()
            with self.cv:
                if w[:1] == ["pause"]:
                    self.paused = True
                elif w[:1] == ["resume"]:
                    self.paused = False
                elif w[:1] == ["stop"]:
                    self.stopped = True
                elif w[:1] == ["speed"] and len(w) == 2:
                    self.speed = float(w[1])
                self.t0 = None  # time starts anew at the next frame
                self.cv.notify_all()

    def wait(self, stamp):
        """Until the stamp is due; False: stop."""
        with self.cv:
            while not self.stopped:
                if self.paused:
                    self.cv.wait()
                    continue
                now = time.monotonic()
                if self.speed <= 0:
                    return True
                if self.t0 is None:
                    self.t0, self.w0 = stamp, now
                left = self.w0 + (stamp - self.t0) / self.speed - now
                if left <= 0:
                    return True
                self.cv.wait(left)
        return False
