// The shared odometry module (header only, no dependencies): the robot's own motion sensors turned into the motion
// SLAM and localization use, with a full 3x3 covariance per increment and with checks. ct_frontend (SLAM and
// --loc-map) and odom_tool use it; scripts/odometry.py is the Python prototype (docs/odometry_module.md).
//
// Inputs, both queried causally (only what has arrived by t_avail is used):
//   wheel  the odometry stream: every message with its own stamp (laser pose in the odometry frame), optionally the
//          message's covariance of the motion since the previous one (body frame, xx xy xt yy yt tt)
//   gyro   optional: yaw rate samples (rad/s, as the mounting rotation gives them; the sign is checked)
//
// Checks, per wheel message (the interval ending at it), as messages arrive (flags(), report()):
//   GAP           interval > max(0.5 s, 3 x the running median interval)
//   CATCHUP       speed > v_max or turn rate > w_max (a frozen reading released, a log gap)
//   FROZEN        exactly no motion while the gyro turns (> frozen_gyro), or in the run of such steps right before a catch-up
//   SLIP          wheel and gyro turn rates differ by > slip rad/s (wheel slip, a bump, a lifted wheel)
//   OUT_OF_ORDER  a message not newer than the last one (dropped)
// Gyro, estimated online: the gain against the wheels (regression of the wheels' heading change on the gyro's over
// 1 s windows that turn >= 0.1 rad and hold no flagged interval; used once >= 10 windows; a gain near -1 is a sign
// error in the mounting rotation and is corrected), and the bias (mean rate while the wheels report no motion for
// >= still_s, its first and last 0.2 s left out; a robot that never stops: the intercept of the regression of the
// wheels' turn on the gyro's over every clean 1 s window, i.e. the gyro rate at which the wheels see no turn). Until
// the gain is known the gyro is not used.
//
// The increment between two queries (increment()): the wheel motion, and with the gyro its heading change instead of
// the wheels' (the translation turned by half the difference, so it is expressed in the fused frame). Covariance
// (body frame at the start: along, sideways, heading), the sum of
//   motion         the wheel noise model (sig_lon / sig_lat / sig_rot), or the messages' own covariance; with the
//                  gyro the heading part is gyro_rw x dt + gyro_frac x |turn| instead, and its correlation with the
//                  translation (the half-difference turn) is propagated: C += J s^2 J^T, J = d(du)/d(dth);
//   timing         sig_time^2 (v_a v_a^T + v_b v_b^T): the stamp uncertainty times the velocity at both ends;
//   bracketing     (a G^2 / 24)^2 per end (G: the interval between the bracketing messages);
//   extrapolation  (a h^2 / 6)^2 per end (h: time past the newest message);
// times flag_inflate when the increment spans a flagged interval (1: the flags are only reported).
// Without a gyro and with flag_inflate = 1 the result is the stream model ct_frontend had before this module.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace odom {

struct Pose {
  double x = 0, y = 0, t = 0;
};
inline double wrap(double a) { return std::remainder(a, 2.0 * M_PI); }
inline Pose comp(const Pose& a, const Pose& b) {
  const double c = std::cos(a.t), s = std::sin(a.t);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.t + b.t)};
}
inline Pose inv(const Pose& a) {
  const double c = std::cos(a.t), s = std::sin(a.t);
  return {-(c * a.x + s * a.y), s * a.x - c * a.y, -a.t};
}

enum Flag : uint32_t { GAP = 1, FROZEN = 2, CATCHUP = 4, SLIP = 8, OUT_OF_ORDER = 16, EXTRAP = 32 };
inline std::string flag_names(uint32_t f) {
  std::string s;
  const char* n[] = {"gap", "frozen", "catchup", "slip", "out_of_order", "extrapolated"};
  for (int k = 0; k < 6; ++k)
    if (f & (1u << k)) s += (s.empty() ? "" : ",") + std::string(n[k]);
  return s;
}

struct Model {
  // wheel motion model (sigmas: a + b x the motion)
  double sig_lon_a = 0.005, sig_lon_b = 0.05, sig_lat = 0.002, sig_rot_a = 0.002, sig_rot_b = 0.05;
  double sig_time = 0.02;               // s: stamp uncertainty after synchronisation
  double acc_lin = 1.0, acc_rot = 2.0;  // m/s^2, rad/s^2: acceleration bounds (bracketing, extrapolation)
  // gyro heading: sigma = gyro_rw x dt + gyro_frac x |turn|
  double gyro_rw = 0.002, gyro_frac = 0.01;
  bool use_gyro = true;
  // checks
  double v_max = 2.0, w_max = 3.0, slip = 0.3, frozen_gyro = 0.05, still_s = 1.0;
  int gain_windows_min = 10;
  double flag_inflate = 1.0;  // variance factor for an increment spanning a flagged interval (1: report only)
};

class Stream {
 public:
  // wheel messages (th unwrapped), their own covariances (6 per message, may be empty), flags per message
  std::vector<double> t, x, y, th, cov;
  std::vector<uint32_t> flags;
  Model m;

  bool empty() const { return t.size() < 2; }

  // ---- input ---------------------------------------------------------------------------------------------------
  // a wheel message as it arrives; returns false if it was dropped (not newer than the last)
  bool append(double ts, double px, double py, double pth, const double* c6 = nullptr) {
    if (!t.empty() && !(ts > t.back())) {
      ++n_out_of_order_;
      if (!flags.empty()) flags.back() |= OUT_OF_ORDER;
      return false;
    }
    const double u = th.empty() ? pth : th.back() + wrap(pth - th.back());
    t.push_back(ts), x.push_back(px), y.push_back(py), th.push_back(u), flags.push_back(0);
    if (c6) cov.insert(cov.end(), c6, c6 + 6);
    if (t.size() >= 2) check_last();
    return true;
  }
  // a gyro sample (yaw rate, rad/s, raw: as the mounting rotation gives it)
  void append_gyro(double ts, double wz) {
    if (!gt_.empty() && !(ts > gt_.back())) return;
    gcum_.push_back(gt_.empty() ? 0.0 : gcum_.back() + 0.5 * (wz + gz_.back()) * (ts - gt_.back()));
    gt_.push_back(ts), gz_.push_back(wz);
    update_gyro_estimates();
  }
  // batch: every message at once (the same result as appending them in order)
  void set(const std::vector<double>& ts, const std::vector<double>& p3, const std::vector<double>& c6 = {}) {
    for (size_t k = 0; k < ts.size(); ++k) append(ts[k], p3[3 * k], p3[3 * k + 1], p3[3 * k + 2], c6.empty() ? nullptr : &c6[6 * k]);
  }
  void set_gyro(const std::vector<double>& ts, const std::vector<double>& wz) {
    for (size_t k = 0; k < ts.size(); ++k) append_gyro(ts[k], wz[k]);
    recheck();
  }
  // the gyro-dependent checks (FROZEN by the gyro, SLIP) of every interval again with the current estimates: after a
  // batch load (set() then set_gyro()), where the wheel messages were checked before any gyro sample had arrived
  void recheck() {
    if (!(gain_known_ && m.use_gyro)) return;
    for (size_t k = 1; k < t.size(); ++k) {
      if (gt_.empty() || gt_.back() < t[k] || gt_.front() > t[k - 1]) continue;
      const double dt = std::max(t[k] - t[k - 1], 1e-6), dg = gyro_dth(t[k - 1], t[k]);
      const double dx = x[k] - x[k - 1], dy = y[k] - y[k - 1], dth = th[k] - th[k - 1];
      if (zero_step(dx, dy, dth) && std::fabs(dg) / dt > m.frozen_gyro) flags[k] |= FROZEN;
      if (!(flags[k] & GAP) && std::fabs(dth - dg) / dt > m.slip) flags[k] |= SLIP;
    }
  }

  // ---- queries -------------------------------------------------------------------------------------------------
  struct Q {
    Pose p;                 // pose at tq (wheel odometry frame)
    double vx = 0, vy = 0, w = 0;  // velocity there (world frame, rad/s)
    double G = 0, h = 0;    // the bracketing interval; time past the newest message (extrapolated)
    size_t k0 = 0, k1 = 0;  // messages used (bracket)
    double tq = 0, t_avail = 0;
  };
  // the pose at tq from the messages stamped <= t_avail
  Q at(double tq, double t_avail, double extrap_max = 1e9) const {
    Q q;
    q.tq = tq, q.t_avail = t_avail;
    size_t hi = std::upper_bound(t.begin(), t.end(), t_avail) - t.begin();  // messages [0, hi) have arrived
    hi = std::max<size_t>(hi, 2);
    size_t k = std::upper_bound(t.begin(), t.begin() + hi, tq) - t.begin();
    size_t a, b;
    if (k == 0) a = 0, b = 1;
    else if (k >= hi) a = hi - 2, b = hi - 1;
    else a = k - 1, b = k;
    const double G = std::max(t[b] - t[a], 1e-6);
    q.vx = (x[b] - x[a]) / G, q.vy = (y[b] - y[a]) / G, q.w = (th[b] - th[a]) / G;
    q.G = G, q.k0 = a, q.k1 = b;
    const size_t r = (k >= hi) ? b : a;
    double s = tq - t[r];
    if (k >= hi) s = std::min(s, extrap_max);
    if (k >= hi) q.h = std::max(0.0, tq - t[b]);
    else if (k == 0) q.h = std::max(0.0, t[0] - tq);
    q.p = {x[r] + q.vx * s, y[r] + q.vy * s, wrap(th[r] + q.w * s)};
    return q;
  }

  // is the gyro in use for an increment from ta to tb known at t_avail?
  bool gyro_covers(double ta, double tb, double t_avail) const {
    return m.use_gyro && gain_known_ && !gt_.empty() && gt_.front() <= ta && tb <= std::min(gt_.back(), t_avail + 0.05);
  }
  // the gyro's heading change from ta to tb (sign- and bias-corrected with the current estimates)
  double gyro_dth(double ta, double tb) const { return sign_ * (gcum(tb) - gcum(ta)) - bias_ * (tb - ta); }

  // the increment from A to B and its covariance (body frame at A), flags spanned; returns whether the gyro was used
  bool increment(const Q& A, const Q& B, Pose& du, double C[9], uint32_t* fl = nullptr) const {
    du = comp(inv(A.p), B.p);
    for (int k = 0; k < 9; ++k) C[k] = 0;
    uint32_t f = 0;
    for (size_t k = A.k0 + 1; k <= B.k1 && k < flags.size(); ++k) f |= flags[k];
    if (B.h > 0) f |= EXTRAP;
    const bool gy = gyro_covers(A.tq, B.tq, B.t_avail);
    double J[3] = {0, 0, 1}, srot_g = 0;
    if (gy) {  // heading from the gyro; the wheel translation turned by half the difference
      const double dg = gyro_dth(A.tq, B.tq), half = 0.5 * (dg - du.t), c = std::cos(half), s = std::sin(half);
      const double ux = du.x, uy = du.y;
      du = {c * ux - s * uy, s * ux + c * uy, wrap(dg)};
      J[0] = 0.5 * (-s * ux - c * uy), J[1] = 0.5 * (c * ux - s * uy);  // d(du.xy) / d(dth)
      srot_g = m.gyro_rw * std::max(B.tq - A.tq, 0.0) + m.gyro_frac * std::fabs(dg);
    }
    // motion
    const bool own = !cov.empty() && B.k1 > A.k0;
    if (own) {  // the messages' own covariances, summed over the messages spanned (rotated to the frame at A)
      for (size_t k = A.k0 + 1; k <= B.k1; ++k) {
        const double* mm = &cov[6 * k];
        const double rel = wrap(th[k - 1] - A.p.t), c = std::cos(rel), sn = std::sin(rel);
        const double R[9] = {c, -sn, 0, sn, c, 0, 0, 0, 1};
        const double M[9] = {mm[0], mm[1], mm[2], mm[1], mm[3], mm[4], mm[2], mm[4], mm[5]};
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j) {
            double v = 0;
            for (int a = 0; a < 3; ++a)
              for (int b = 0; b < 3; ++b) v += R[3 * i + a] * M[3 * a + b] * R[3 * j + b];
            C[3 * i + j] += v;
          }
      }
      if (gy) {  // the wheels' heading part replaced by the gyro's
        for (int k = 0; k < 3; ++k) C[3 * k + 2] = C[6 + k] = 0;
        add_rot(C, J, srot_g);
      }
    } else {
      const double slon = m.sig_lon_a + m.sig_lon_b * std::fabs(du.x), slat = m.sig_lat;
      C[0] += slon * slon, C[4] += slat * slat;
      if (gy) add_rot(C, J, srot_g);
      else {
        const double srot = m.sig_rot_a + m.sig_rot_b * std::fabs(du.t);
        C[8] += srot * srot;
      }
    }
    // timing, bracketing and extrapolation at each end (velocities into the frame at A); with the gyro the heading
    // is sampled at the gyro's rate: no bracketing or extrapolation term for it
    const double ca = std::cos(A.p.t), sa = std::sin(A.p.t);
    for (const Q* q : {&A, &B}) {
      const double v[3] = {ca * q->vx + sa * q->vy, -sa * q->vx + ca * q->vy, q->w};
      const double st2 = m.sig_time * m.sig_time;
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) C[3 * i + j] += st2 * v[i] * v[j];
      const double bl = m.acc_lin * q->G * q->G / 24, br = m.acc_rot * q->G * q->G / 24;
      const double el = m.acc_lin * q->h * q->h / 6, er = m.acc_rot * q->h * q->h / 6;
      C[0] += bl * bl + el * el, C[4] += bl * bl + el * el;
      if (!gy) C[8] += br * br + er * er;
    }
    if (m.flag_inflate != 1.0 && (f & (GAP | FROZEN | CATCHUP | SLIP)))
      for (int k = 0; k < 9; ++k) C[k] *= m.flag_inflate;
    if (fl) *fl = f;
    return gy;
  }

  // ---- report --------------------------------------------------------------------------------------------------
  struct Report {
    size_t messages = 0, out_of_order = 0, gyro_samples = 0, gain_windows = 0, still_samples = 0;
    size_t n_gap = 0, n_frozen = 0, n_catchup = 0, n_slip = 0;
    double rate_hz = 0, gyro_rate_hz = 0, gain = NAN, bias = 0;
    bool gyro_used = false, sign_corrected = false, bias_from_still = false;
  };
  Report report() const {
    Report r;
    r.messages = t.size(), r.out_of_order = n_out_of_order_, r.gyro_samples = gt_.size();
    if (t.size() > 1) r.rate_hz = (t.size() - 1) / std::max(t.back() - t.front(), 1e-9);
    if (gt_.size() > 1) r.gyro_rate_hz = (gt_.size() - 1) / std::max(gt_.back() - gt_.front(), 1e-9);
    r.gain_windows = nwin_, r.gain = nwin_ ? sxy_ / std::max(syy_, 1e-12) : NAN, r.bias = bias_;
    r.still_samples = still_n_, r.gyro_used = gain_known_ && m.use_gyro, r.sign_corrected = sign_ < 0;
    r.bias_from_still = bias_from_still_;
    for (uint32_t f : flags) r.n_gap += !!(f & GAP), r.n_frozen += !!(f & FROZEN), r.n_catchup += !!(f & CATCHUP), r.n_slip += !!(f & SLIP);
    return r;
  }
  std::string report_json() const {
    const Report r = report();
    char b[768];
    std::snprintf(b, sizeof b,
                  "{\"messages\": %zu, \"rate_hz\": %.2f, \"out_of_order\": %zu, \"gaps\": %zu, \"frozen\": %zu, "
                  "\"catchups\": %zu, \"slip\": %zu, \"gyro_samples\": %zu, \"gyro_rate_hz\": %.1f, \"gyro_used\": %s, "
                  "\"gyro_gain_vs_wheels\": %s, \"gyro_gain_windows\": %zu, \"gyro_sign_corrected\": %s, "
                  "\"gyro_bias_rad_s\": %.5f, \"gyro_bias_from\": \"%s\", \"gyro_still_samples\": %zu}",
                  r.messages, r.rate_hz, r.out_of_order, r.n_gap, r.n_frozen, r.n_catchup, r.n_slip, r.gyro_samples,
                  r.gyro_rate_hz, r.gyro_used ? "true" : "false",
                  std::isnan(r.gain) ? "null" : std::to_string(r.gain).c_str(), r.gain_windows,
                  r.sign_corrected ? "true" : "false", r.bias,
                  r.bias_from_still ? "still periods" : (r.gain_windows ? "regression on the wheels" : "none"), r.still_samples);
    return b;
  }

 private:
  // gyro samples, their cumulative integral (raw), estimates
  std::vector<double> gt_, gz_, gcum_;
  double sign_ = 1.0, bias_ = 0.0;
  bool gain_known_ = false;
  size_t n_out_of_order_ = 0;
  // gain windows (1 s of wheel time): the window start's wheel index; sums
  size_t win_k_ = 0, nwin_ = 0;
  double sxy_ = 0, syy_ = 0;
  // the wheels' turn against the gyro's over every clean window (turning or not): dw = G dg + b dt, for the bias
  // while driving (a robot that never stops)
  double r_aa_ = 0, r_ab_ = 0, r_bb_ = 0, r_ya_ = 0, r_yb_ = 0;
  size_t r_n_ = 0;
  bool bias_from_still_ = false;
  // still periods: the wheel index where the current no-motion run began (or SIZE_MAX); bias sums
  size_t still_from_ = SIZE_MAX, still_scan_ = 0;
  double still_sum_ = 0;
  size_t still_n_ = 0;
  std::vector<double> dts_;  // recent wheel intervals (running median)

  double gcum(double tq) const {  // the raw gyro integral at tq (held at the ends)
    if (gt_.empty()) return 0.0;
    if (tq <= gt_.front()) return 0.0;
    if (tq >= gt_.back()) return gcum_.back();
    const size_t k = std::upper_bound(gt_.begin(), gt_.end(), tq) - gt_.begin();
    const double a = (tq - gt_[k - 1]) / std::max(gt_[k] - gt_[k - 1], 1e-12);
    return gcum_[k - 1] + a * (gcum_[k] - gcum_[k - 1]);
  }
  void add_rot(double C[9], const double J[3], double s) const {
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) C[3 * i + j] += J[i] * J[j] * s * s;
  }
  static bool zero_step(double dx, double dy, double dth) { return dx == 0 && dy == 0 && dth == 0; }

  // checks of the interval ending at the newest wheel message
  void check_last() {
    const size_t k = t.size() - 1;
    const double dt = t[k] - t[k - 1], dx = x[k] - x[k - 1], dy = y[k] - y[k - 1], dth = th[k] - th[k - 1];
    dts_.push_back(dt);
    if (dts_.size() > 51) dts_.erase(dts_.begin());
    std::vector<double> s = dts_;
    std::nth_element(s.begin(), s.begin() + s.size() / 2, s.end());
    const double med = s[s.size() / 2];
    if (dts_.size() >= 5 && dt > std::max(0.5, 3 * med)) flags[k] |= GAP;
    const double ds = std::hypot(dx, dy);
    if (ds > m.v_max * dt + 0.01 || std::fabs(dth) > m.w_max * dt + 0.01) {
      flags[k] |= CATCHUP;
      // every step without motion right before it (a robot that stood still first is marked too: it cannot be told)
      for (size_t j = k - 1; j >= 1 && zero_step(x[j] - x[j - 1], y[j] - y[j - 1], th[j] - th[j - 1]); --j) flags[j] |= FROZEN;
    }
    if (gain_known_ && m.use_gyro && !gt_.empty() && gt_.back() >= t[k]) {
      const double dg = gyro_dth(t[k - 1], t[k]);
      if (zero_step(dx, dy, dth) && std::fabs(dg) / std::max(dt, 1e-6) > m.frozen_gyro) flags[k] |= FROZEN;
      if (!(flags[k] & GAP) && std::fabs(dth - dg) / std::max(dt, 1e-6) > m.slip) flags[k] |= SLIP;
    }
    // still runs (bias) and gain windows need the gyro; they are updated when gyro samples arrive
    update_gyro_estimates();
  }

  // the gain over 1 s windows of wheel time, and the bias over still runs, with everything that has arrived
  void update_gyro_estimates() {
    if (gt_.size() < 2 || t.size() < 2) return;
    const double g_end = gt_.back();
    // gain windows
    while (true) {
      const double ta = t[win_k_];
      size_t kb = std::lower_bound(t.begin() + win_k_, t.end(), ta + 1.0) - t.begin();
      if (kb >= t.size() || t[kb] > g_end) break;  // the window is not complete yet (wheels or gyro)
      bool clean = true;
      for (size_t k = win_k_ + 1; k <= kb; ++k) clean &= !(flags[k] & (GAP | CATCHUP | FROZEN));
      const double dw = th[kb] - th[win_k_], dg = gcum(t[kb]) - gcum(ta);
      if (clean && std::fabs(dw) > 0.1 && std::fabs(dg) > 0.1) sxy_ += dw * dg, syy_ += dg * dg, ++nwin_;
      if (clean) {
        const double dtw = t[kb] - ta;
        r_aa_ += dg * dg, r_ab_ += dg * dtw, r_bb_ += dtw * dtw, r_ya_ += dw * dg, r_yb_ += dw * dtw, ++r_n_;
      }
      win_k_ = kb;
    }
    if (!gain_known_ && (int)nwin_ >= m.gain_windows_min) {
      gain_known_ = true;
      sign_ = sxy_ < 0 ? -1.0 : 1.0;
    }
    // still runs: the wheels report no motion for >= still_s; the raw gyro mean over the run
    while (still_scan_ + 1 < t.size() && t[still_scan_ + 1] <= g_end) {
      const size_t k = ++still_scan_;
      const bool z = zero_step(x[k] - x[k - 1], y[k] - y[k - 1], th[k] - th[k - 1]);
      if (z && still_from_ == SIZE_MAX) still_from_ = k - 1;
      const bool end = !z || k + 1 == t.size();
      if (end && still_from_ != SIZE_MAX) {
        const size_t last = z ? k : k - 1;
        const double a = t[still_from_], b = t[last];
        if (b - a >= m.still_s) {  // the run without its first and last 0.2 s (the robot may still be slowing)
          const size_t ga = std::lower_bound(gt_.begin(), gt_.end(), a + 0.2) - gt_.begin();
          const size_t gb = std::upper_bound(gt_.begin(), gt_.end(), b - 0.2) - gt_.begin();
          for (size_t q = ga; q < gb; ++q) still_sum_ += gz_[q], ++still_n_;
        }
        still_from_ = SIZE_MAX;
      }
    }
    if (still_n_ >= 50) {  // still: the gyro's mean rate is its bias (direct)
      bias_ = sign_ * still_sum_ / (double)still_n_, bias_from_still_ = true;
    } else if (gain_known_ && r_n_ >= 30) {  // never still: the rate at which the wheels see no turn
      const double det = r_aa_ * r_bb_ - r_ab_ * r_ab_;
      if (std::fabs(det) > 1e-12) {
        const double G = (r_ya_ * r_bb_ - r_yb_ * r_ab_) / det, b = (r_aa_ * r_yb_ - r_ab_ * r_ya_) / det;
        if (std::fabs(G) > 0.5) bias_ = sign_ * (-b / G);
      }
    }
  }
};

}  // namespace odom
