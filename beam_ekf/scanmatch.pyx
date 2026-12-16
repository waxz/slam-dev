# cython: boundscheck=False, wraparound=False, cdivision=True, language_level=3
"""Compiled correlative scan matcher (brute-force search over x, y, theta on a score grid)."""
import numpy as np
from libc.math cimport cos, sin, floor


def csm(const float[:, :] score, double R, double res, const double[:] r, const double[:] ang,
        double qx, double qy, double qth, double win, double step, double awin, double astep, int stride=1):
    """Best (x, y, theta, mean score) around q. ``score`` is indexed [row=y, col=x], origin (-R, -R)."""
    cdef Py_ssize_t ny = score.shape[0], nx = score.shape[1], m = r.shape[0]
    cdef Py_ssize_t nw = <Py_ssize_t> (2 * win / step + 1.5), na = <Py_ssize_t> (2 * awin / astep + 1.5)
    cdef Py_ssize_t ia, ix, iy, j, ci, cj, cnt
    cdef double th, dx, dy, s, best = -1.0, bx = qx, by = qy, bt = qth, sx, sy, a
    cdef double[:] bxs = np.empty(m), bys = np.empty(m)
    cdef Py_ssize_t[:] idx = np.empty(m, dtype=np.intp)
    cnt = 0
    for j in range(0, m, stride):
        if r[j] > 0.15 and r[j] < 1e3:
            idx[cnt] = j; cnt += 1
    if cnt == 0:
        return qx, qy, qth, 0.0
    for ia in range(na):
        a = -awin + ia * astep
        th = qth + a
        for j in range(cnt):
            bxs[j] = r[idx[j]] * cos(th + ang[idx[j]])
            bys[j] = r[idx[j]] * sin(th + ang[idx[j]])
        for ix in range(nw):
            dx = -win + ix * step
            for iy in range(nw):
                dy = -win + iy * step
                s = 0.0
                for j in range(cnt):
                    ci = <Py_ssize_t> floor((qx + dx + bxs[j] + R) / res)
                    cj = <Py_ssize_t> floor((qy + dy + bys[j] + R) / res)
                    if ci >= 0 and ci < nx and cj >= 0 and cj < ny:
                        s += score[cj, ci]
                s /= cnt
                if s > best:
                    best = s; bx = qx + dx; by = qy + dy; bt = th
    return bx, by, bt, best
