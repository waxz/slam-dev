# cython: boundscheck=False, wraparound=False, cdivision=True, language_level=3
"""Per-beam asynchronous EKF against a distance field; odometry supplies the motion input.

State (x, y, theta). Between beams the pose is propagated with the odometry velocity (v, w) of
the current scan; each beam is one scalar update (distance-field residual) with a chi2 gate.
Scans taken while the odometry says the robot is static skip the per-beam propagation (no deskew).
"""
import numpy as np
cimport numpy as cnp
from libc.math cimport cos, sin, sqrt, floor, fabs


def run(const float[:, :] scans, const double[:] ang, const double[:] v, const double[:] w,
        const double[:, :] dist, const double[:, :] gx, const double[:, :] gy,
        double x0, double y0, double res, double[:] pose0, double dt,
        double sig=0.05, double gate=9.0, double qv=0.3, double qw=0.3,
        double static_v=0.02, double static_w=0.02, double rmax=20.0, int beam_step=1):
    cdef Py_ssize_t n = scans.shape[0], m = scans.shape[1]
    cdef Py_ssize_t ny = dist.shape[0], nx = dist.shape[1]
    cdef double db = dt / m
    cdef double[:, :] est = np.zeros((n, 3))
    cdef double x = pose0[0], y = pose0[1], th = pose0[2]
    cdef double P00 = 1e-4, P01 = 0, P02 = 0, P11 = 1e-4, P12 = 0, P22 = 1e-5
    cdef double R = sig * sig
    cdef Py_ssize_t i, j
    cdef int static
    cdef double vi, wi, c, s, hdt
    cdef double a00, a01, a02, a11, a12, a22
    cdef double r, t, px, py, u, vv, fu, fv, d_, gxx, gyy, H0, H1, H2, S, K0, K1, K2, h0, h1, h2
    cdef Py_ssize_t iu, iv
    cdef long nstatic = 0
    est[0, 0] = x; est[0, 1] = y; est[0, 2] = th
    for i in range(1, n):
        vi = v[i]; wi = w[i]
        static = fabs(vi) < static_v and fabs(wi) < static_w
        nstatic += static
        if static:
            # one propagation for the whole scan: add process noise only
            P00 += 1e-6; P11 += 1e-6; P22 += 1e-7
        est[i, 0] = x; est[i, 1] = y; est[i, 2] = th
        for j in range(0, m, beam_step):
            hdt = db * beam_step
            if not static:
                c = cos(th); s = sin(th)
                x += vi * c * hdt; y += vi * s * hdt; th += wi * hdt
                # P = F P F^T + Q with F = [[1,0,-v s dt],[0,1,v c dt],[0,0,1]]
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
            if not (r > 0.15 and r < rmax):
                continue
            t = th + ang[j]
            px = x + r * cos(t); py = y + r * sin(t)
            u = (px - x0) / res; vv = (py - y0) / res
            if u < 1 or vv < 1 or u >= nx - 2 or vv >= ny - 2:
                continue
            iu = <Py_ssize_t> floor(u); iv = <Py_ssize_t> floor(vv)
            fu = u - iu; fv = vv - iv
            d_ = (dist[iv, iu] * (1 - fu) * (1 - fv) + dist[iv, iu + 1] * fu * (1 - fv)
                  + dist[iv + 1, iu] * (1 - fu) * fv + dist[iv + 1, iu + 1] * fu * fv)
            gxx = (gx[iv, iu] * (1 - fu) * (1 - fv) + gx[iv, iu + 1] * fu * (1 - fv)
                   + gx[iv + 1, iu] * (1 - fu) * fv + gx[iv + 1, iu + 1] * fu * fv)
            gyy = (gy[iv, iu] * (1 - fu) * (1 - fv) + gy[iv, iu + 1] * fu * (1 - fv)
                   + gy[iv + 1, iu] * (1 - fu) * fv + gy[iv + 1, iu + 1] * fu * fv)
            H0 = gxx; H1 = gyy; H2 = -(py - y) * gxx + (px - x) * gyy
            # PH
            h0 = P00 * H0 + P01 * H1 + P02 * H2
            h1 = P01 * H0 + P11 * H1 + P12 * H2
            h2 = P02 * H0 + P12 * H1 + P22 * H2
            S = H0 * h0 + H1 * h1 + H2 * h2 + R
            if d_ * d_ / S > gate:
                continue
            K0 = h0 / S; K1 = h1 / S; K2 = h2 / S
            x -= K0 * d_; y -= K1 * d_; th -= K2 * d_
            P00 -= K0 * h0; P01 -= K0 * h1; P02 -= K0 * h2
            P11 -= K1 * h1; P12 -= K1 * h2; P22 -= K2 * h2
    return np.asarray(est), nstatic
