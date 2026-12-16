# cython: boundscheck=False, wraparound=False, cdivision=True, language_level=3
"""Online per-beam SLAM front end: odometry-driven per-beam EKF + endpoint/free-space map.

``process`` advances the filter over scans [i0, i1). The map (hit and miss counts) is written by
every beam at its own post-update pose; the matching field (distance to occupied cells) is rebuilt
by the caller between chunks.
"""
import numpy as np
from libc.math cimport cos, sin, floor, fabs


def process(const float[:, :] scans, const double[:] ang, const double[:] v, const double[:] w,
        Py_ssize_t i0, Py_ssize_t i1, double[:] st, float[:, :] hits, float[:, :] miss,
        const double[:, :] dist, const double[:, :] gx, const double[:, :] gy,
        double x0, double y0, double res, double dt, double[:, :] est,
        int use_field, double[:, :, :] bp,
        double sig=0.1, double gate=6.0, double qv=0.1, double qw=0.1,
        double static_v=0.02, double static_w=0.02, double rmax=20.0):
    """st = [x, y, th, P00, P01, P02, P11, P12, P22]; est[i] = pose at the start of scan i."""
    cdef Py_ssize_t m = scans.shape[1]
    cdef Py_ssize_t ny = dist.shape[0], nx = dist.shape[1]
    cdef Py_ssize_t hy = hits.shape[0], hx = hits.shape[1]
    cdef double db = dt / m
    cdef double x = st[0], y = st[1], th = st[2]
    cdef double P00 = st[3], P01 = st[4], P02 = st[5], P11 = st[6], P12 = st[7], P22 = st[8]
    cdef double R = sig * sig
    cdef Py_ssize_t i, j, iu, iv, ci, cj, lc, lr
    cdef int static
    cdef double vi, wi, c, s, hdt
    cdef double a00, a01, a02, a11, a12, a22
    cdef double r, t, px, py, u, vv, fu, fv, d_, gxx, gyy, H0, H1, H2, S, K0, K1, K2, h0, h1, h2
    cdef double ct, stt
    for i in range(i0, i1):
        vi = v[i]; wi = w[i]
        static = fabs(vi) < static_v and fabs(wi) < static_w
        if static:
            P00 += 1e-6; P11 += 1e-6; P22 += 1e-7
        est[i, 0] = x; est[i, 1] = y; est[i, 2] = th
        for j in range(m):
            if not static:
                c = cos(th); s = sin(th); hdt = db
                x += vi * c * hdt; y += vi * s * hdt; th += wi * hdt
                h0 = -vi * s * hdt; h1 = vi * c * hdt
                a00 = P00 + 2 * h0 * P02 + h0 * h0 * P22
                a01 = P01 + h0 * P12 + h1 * P02 + h0 * h1 * P22
                a02 = P02 + h0 * P22
                a11 = P11 + 2 * h1 * P12 + h1 * h1 * P22
                a12 = P12 + h1 * P22
                a22 = P22
                P00 = a00 + qv * qv * hdt; P01 = a01; P02 = a02
                P11 = a11 + qv * qv * hdt; P12 = a12; P22 = a22 + qw * qw * hdt
            r = scans[i, j]
            bp[i - i0, j, 0] = x; bp[i - i0, j, 1] = y; bp[i - i0, j, 2] = th
            if not (r > 0.15 and r < rmax):
                continue
            t = th + ang[j]
            ct = cos(t); stt = sin(t)
            px = x + r * ct; py = y + r * stt
            if use_field:
                u = (px - x0) / res - 0.5; vv = (py - y0) / res - 0.5
                if u >= 1 and vv >= 1 and u < nx - 2 and vv < ny - 2:
                    iu = <Py_ssize_t> floor(u); iv = <Py_ssize_t> floor(vv)
                    fu = u - iu; fv = vv - iv
                    d_ = (dist[iv, iu] * (1 - fu) * (1 - fv) + dist[iv, iu + 1] * fu * (1 - fv)
                          + dist[iv + 1, iu] * (1 - fu) * fv + dist[iv + 1, iu + 1] * fu * fv)
                    gxx = (gx[iv, iu] * (1 - fu) * (1 - fv) + gx[iv, iu + 1] * fu * (1 - fv)
                           + gx[iv + 1, iu] * (1 - fu) * fv + gx[iv + 1, iu + 1] * fu * fv)
                    gyy = (gy[iv, iu] * (1 - fu) * (1 - fv) + gy[iv, iu + 1] * fu * (1 - fv)
                           + gy[iv + 1, iu] * (1 - fu) * fv + gy[iv + 1, iu + 1] * fu * fv)
                    H0 = gxx; H1 = gyy; H2 = -(py - y) * gxx + (px - x) * gyy
                    h0 = P00 * H0 + P01 * H1 + P02 * H2
                    h1 = P01 * H0 + P11 * H1 + P12 * H2
                    h2 = P02 * H0 + P12 * H1 + P22 * H2
                    S = H0 * h0 + H1 * h1 + H2 * h2 + R
                    if d_ * d_ / S <= gate:
                        K0 = h0 / S; K1 = h1 / S; K2 = h2 / S
                        x -= K0 * d_; y -= K1 * d_; th -= K2 * d_
                        P00 -= K0 * h0; P01 -= K0 * h1; P02 -= K0 * h2
                        P11 -= K1 * h1; P12 -= K1 * h2; P22 -= K2 * h2
                        t = th + ang[j]; ct = cos(t); stt = sin(t)
                        px = x + r * ct; py = y + r * stt
            bp[i - i0, j, 0] = x; bp[i - i0, j, 1] = y; bp[i - i0, j, 2] = th
    st[0] = x; st[1] = y; st[2] = th
    st[3] = P00; st[4] = P01; st[5] = P02; st[6] = P11; st[7] = P12; st[8] = P22


def insert(const float[:, :] scans, const double[:] ang, const double[:, :, :] bp, Py_ssize_t i0, Py_ssize_t i1,
           float[:, :] hits, float[:, :] miss, double x0, double y0, double res, double rmax=20.0):
    """Write the beams of scans [i0, i1) to the map from their stored per-beam poses."""
    cdef Py_ssize_t m = scans.shape[1], hy = hits.shape[0], hx = hits.shape[1]
    cdef Py_ssize_t i, j, ci, cj, lc, lr, ns, k
    cdef double x, y, th, r, t, ct, stt, px, py, q, rr, ppx = 0, ppy = 0, pr, sl, qx, qy
    for i in range(i0, i1):
        pr = -1.0
        for j in range(m):
            r = scans[i, j]
            if not (r > 0.15 and r < rmax):
                pr = -1.0
                continue
            x = bp[i - i0, j, 0]; y = bp[i - i0, j, 1]; th = bp[i - i0, j, 2]
            t = th + ang[j]; ct = cos(t); stt = sin(t)
            px = x + r * ct; py = y + r * stt
            ci = <Py_ssize_t> floor((px - x0) / res); cj = <Py_ssize_t> floor((py - y0) / res)
            if ci >= 0 and ci < hx and cj >= 0 and cj < hy:
                hits[cj, ci] += 1
            if pr > 0 and fabs(r - pr) < 0.1 + 0.03 * r:
                sl = ((px - ppx) ** 2 + (py - ppy) ** 2) ** 0.5
                ns = <Py_ssize_t> (sl / (0.5 * res))
                lc = ci; lr = cj
                for k in range(1, ns):
                    qx = ppx + (px - ppx) * k / ns
                    qy = ppy + (py - ppy) * k / ns
                    ci = <Py_ssize_t> floor((qx - x0) / res); cj = <Py_ssize_t> floor((qy - y0) / res)
                    if (ci != lc or cj != lr) and ci >= 0 and ci < hx and cj >= 0 and cj < hy:
                        hits[cj, ci] += 1
                    lc = ci; lr = cj
            ppx = px; ppy = py; pr = r
            lc = -1; lr = -1
            q = 0.0
            rr = r - 1.5 * res
            while q < rr:
                ci = <Py_ssize_t> floor((x + q * ct - x0) / res)
                cj = <Py_ssize_t> floor((y + q * stt - y0) / res)
                if (ci != lc or cj != lr) and ci >= 0 and ci < hx and cj >= 0 and cj < hy:
                    miss[cj, ci] += 1
                lc = ci; lr = cj
                q += 0.5 * res
