// The inertial state (place, turn, velocity, both biases) and what the IMU says between two moments. Theory: cookbook chapters 12 and 19.
// Error states: turn on the right (R Exp(x)), everything else added. Order of a full state: turn, place, velocity, gyro bias, accelerometer bias.
#pragma once
#include <deque>
#include "recording.hpp"
namespace vs {
typedef Eigen::Matrix<double, 9, 1> Vec9;
typedef Eigen::Matrix<double, 15, 1> Vec15;
typedef Eigen::Matrix<double, 9, 9> Mat9;
typedef Eigen::Matrix<double, 15, 15> Mat15;
typedef Eigen::Matrix<double, 9, 15> Mat9x15;

inline Vec3 Log(const Mat3 &R) {
  const Eigen::AngleAxisd a(R);
  return a.angle() * a.axis();
}
inline Mat3 right_jacobian(const Vec3 &x) {  // Exp(x + d) = Exp(x) Exp(J d)
  const double a = x.norm();
  const Mat3 K = hat(x);
  if (a < 1e-5) return Mat3::Identity() - 0.5 * K;
  return Mat3::Identity() - (1 - std::cos(a)) / (a * a) * K + (a - std::sin(a)) / (a * a * a) * K * K;
}
struct ImuNoise {
  double gyro = 3e-4, acc = 2e-2;            // rad/s, m/s2 per sqrt(Hz). Gyro: as measured; accelerometer: ten times that, for vibration and scale errors
  double gap = 0.03, gap_gyro = 1, gap_acc = 4;  // s without samples; how a body moves then, compared with a straight line between the ends
  double gyro_walk = 1e-5, acc_walk = 1e-3;  // of the biases, per sqrt(s)
};
struct Nav {  // of the IMU, in a world where gravity is g
  Pose T;
  Vec3 v = Vec3::Zero(), bg = Vec3::Zero(), ba = Vec3::Zero();
  Nav plus(const Vec15 &x) const {
    Nav n = *this;
    n.T.R = orthonormal(T.R * Exp(x.head<3>())), n.T.p += x.segment<3>(3), n.v += x.segment<3>(6), n.bg += x.segment<3>(9), n.ba += x.segment<3>(12);
    return n;
  }
  Vec15 minus(const Nav &o) const {
    Vec15 x;
    x << Log(o.T.R.transpose() * T.R), T.p - o.T.p, v - o.v, bg - o.bg, ba - o.ba;
    return x;
  }
};

// Samples of [a, b] (IMU clock), the ends interpolated; held if the recording has none there.
inline std::vector<Imu> cut(const std::deque<Imu> &s, double a, double b) {
  std::vector<Imu> o;
  if (s.empty() || b <= a) return o;
  auto at = [&](double t) {
    auto j = std::lower_bound(s.begin(), s.end(), t, [](const Imu &q, double x) { return q.t < x; });
    Imu r = j == s.end() ? s.back() : *j;
    if (j != s.end() && j != s.begin() && j->t > t) {
      const Imu &p = *(j - 1);
      const double w = (t - p.t) / (j->t - p.t);
      r.gyro = (1 - w) * p.gyro + w * j->gyro, r.acc = (1 - w) * p.acc + w * j->acc, r.guess = p.guess || j->guess;
    }
    r.t = t;
    return r;
  };
  o.push_back(at(a));
  for (auto j = std::upper_bound(s.begin(), s.end(), a, [](double x, const Imu &q) { return x < q.t; }); j != s.end() && j->t < b; ++j) o.push_back(*j);
  o.push_back(at(b));
  return o;
}

struct Preint {  // turn, velocity and way between two moments, seen from the first, without gravity
  double dt = 0;
  Mat3 R = Mat3::Identity();
  Vec3 v = Vec3::Zero(), p = Vec3::Zero(), bg = Vec3::Zero(), ba = Vec3::Zero();
  Eigen::Matrix<double, 9, 6> B = Eigen::Matrix<double, 9, 6>::Zero();  // derivative of (turn, velocity, way) by the biases
  Mat9 C = Mat9::Zero();                                                // covariance of (turn, velocity, way)

  Preint() = default;
  Preint(const std::vector<Imu> &s, const Vec3 &bg_, const Vec3 &ba_, const ImuNoise &n) : bg(bg_), ba(ba_) {
    for (size_t i = 0; i + 1 < s.size(); ++i) {
      const double h = s[i + 1].t - s[i].t;
      if (h <= 0) continue;
      const Vec3 w = 0.5 * (s[i].gyro + s[i + 1].gyro) - bg;
      const Mat3 E = Exp(w * h), J = right_jacobian(w * h) * h, R1 = R * E;
      const Vec3 a0 = s[i].acc - ba, a1 = s[i + 1].acc - ba, a = 0.5 * (R * a0 + R1 * a1);
      // how errors of the turn go into the acceleration: at the start of the step, and at its end
      const Mat3 D0 = -0.5 * (R * hat(a0) + R1 * hat(a1) * E.transpose()), Dg = 0.5 * R1 * hat(a1) * J, Da = -0.5 * (R + R1);
      Mat9 F = Mat9::Identity();
      F.block<3, 3>(0, 0) = E.transpose();
      F.block<3, 3>(3, 0) = D0 * h;
      F.block<3, 3>(6, 0) = 0.5 * h * h * D0;
      F.block<3, 3>(6, 3) = h * Mat3::Identity();
      Eigen::Matrix<double, 9, 6> G;  // by the biases during this step
      G << -J, Mat3::Zero(), Dg * h, Da * h, 0.5 * h * h * Dg, 0.5 * h * h * Da;
      B = F * B + G;
      Eigen::Matrix<double, 6, 1> q;
      q << Vec3::Constant(n.gyro * n.gyro / h), Vec3::Constant(n.acc * n.acc / h);
      if (h > n.gap || s[i].guess || s[i + 1].guess) q << Vec3::Constant(n.gap_gyro * n.gap_gyro), Vec3::Constant(n.gap_acc * n.gap_acc);  // no samples: anything may have happened
      C = F * C * F.transpose() + G * q.asDiagonal() * G.transpose();
      p += v * h + 0.5 * h * h * a, v += h * a, R = orthonormal(R1), dt += h;
    }
  }
  // Where a state gets to.
  Nav forward(const Nav &x, const Vec3 &g) const {
    const Vec6 d = shift(x);
    Nav y = x;
    y.T.R = orthonormal(x.T.R * R * Exp(B.block<3, 6>(0, 0) * d));
    y.v = x.v + g * dt + x.T.R * (v + B.block<3, 6>(3, 0) * d);
    y.T.p = x.T.p + x.v * dt + 0.5 * dt * dt * g + x.T.R * (p + B.block<3, 6>(6, 0) * d);
    return y;
  }
  // The derivative of forward by the state, and the noise it adds.
  void jacobian(const Nav &x, const ImuNoise &n, Mat15 &F, Mat15 &Q) const {
    const Vec6 d = shift(x);
    F.setIdentity(), Q.setZero();
    const Mat3 E = R * Exp(B.block<3, 6>(0, 0) * d);
    const Vec3 dv = v + B.block<3, 6>(3, 0) * d, dp = p + B.block<3, 6>(6, 0) * d;
    F.block<3, 3>(0, 0) = E.transpose(), F.block<3, 6>(0, 9) = right_jacobian(B.block<3, 6>(0, 0) * d) * B.block<3, 6>(0, 0);
    F.block<3, 3>(3, 0) = -x.T.R * hat(dp), F.block<3, 3>(3, 6) = dt * Mat3::Identity(), F.block<3, 6>(3, 9) = x.T.R * B.block<3, 6>(6, 0);
    F.block<3, 3>(6, 0) = -x.T.R * hat(dv), F.block<3, 6>(6, 9) = x.T.R * B.block<3, 6>(3, 0);
    Mat9 M = Mat9::Zero();  // (turn, velocity, way) of the first body -> (turn, place, velocity) of the world
    M.block<3, 3>(0, 0).setIdentity(), M.block<3, 3>(3, 6) = x.T.R, M.block<3, 3>(6, 3) = x.T.R;
    Q.block<9, 9>(0, 0) = M * C * M.transpose();
    Q.block<3, 3>(9, 9) = Mat3::Identity() * n.gyro_walk * n.gyro_walk * dt, Q.block<3, 3>(12, 12) = Mat3::Identity() * n.acc_walk * n.acc_walk * dt;
  }
  // (turn, velocity, way) of two states against the measured ones, with the derivatives by both states and by gravity.
  Vec9 residual(const Nav &a, const Nav &b, const Vec3 &g, Mat9x15 *Ja = nullptr, Mat9x15 *Jb = nullptr, Eigen::Matrix<double, 9, 3> *Jg = nullptr) const {
    const Vec6 d = shift(a);
    const Mat3 Rt = a.T.R.transpose(), M = R * Exp(B.block<3, 6>(0, 0) * d);
    const Vec3 dv = Rt * (b.v - a.v - g * dt), dp = Rt * (b.T.p - a.T.p - a.v * dt - 0.5 * dt * dt * g);
    Vec9 r;
    r << Log(M.transpose() * Rt * b.T.R), dv - v - B.block<3, 6>(3, 0) * d, dp - p - B.block<3, 6>(6, 0) * d;
    if (Ja) {
      const Vec3 e = r.head<3>();
      const Mat3 Ji = right_jacobian(e).inverse(), Jl = right_jacobian(-e).inverse();
      Ja->setZero(), Jb->setZero(), Jg->setZero();
      Ja->block<3, 3>(0, 0) = -Ji * b.T.R.transpose() * a.T.R;
      Ja->block<3, 6>(0, 9) = -Jl * right_jacobian(B.block<3, 6>(0, 0) * d) * B.block<3, 6>(0, 0);
      Ja->block<3, 3>(3, 0) = hat(dv), Ja->block<3, 3>(3, 6) = -Rt, Ja->block<3, 6>(3, 9) = -B.block<3, 6>(3, 0);
      Ja->block<3, 3>(6, 0) = hat(dp), Ja->block<3, 3>(6, 3) = -Rt, Ja->block<3, 3>(6, 6) = -Rt * dt, Ja->block<3, 6>(6, 9) = -B.block<3, 6>(6, 0);
      Jb->block<3, 3>(0, 0) = Ji, Jb->block<3, 3>(3, 6) = Rt, Jb->block<3, 3>(6, 3) = Rt;
      Jg->block<3, 3>(3, 0) = -Rt * dt, Jg->block<3, 3>(6, 0) = -0.5 * dt * dt * Rt;
    }
    return r;
  }

private:
  typedef Eigen::Matrix<double, 6, 1> Vec6;
  Vec6 shift(const Nav &x) const {
    Vec6 d;
    d << x.bg - bg, x.ba - ba;
    return d;
  }
};
}  // namespace vs
