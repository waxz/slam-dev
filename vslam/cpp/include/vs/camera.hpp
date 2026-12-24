// Poses and the fisheye camera (Kannala-Brandt, Kalibr's "equidistant"). Theory: cookbook chapters 5 and 15.
#pragma once
#include <Eigen/Dense>
#include <cmath>
namespace vs {
using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat2 = Eigen::Matrix2d;
using Mat3 = Eigen::Matrix3d;
using Mat23 = Eigen::Matrix<double, 2, 3>;

inline Mat3 hat(const Vec3 &w) {
  Mat3 K;
  K << 0, -w.z(), w.y(), w.z(), 0, -w.x(), -w.y(), w.x(), 0;
  return K;
}
inline Mat3 Exp(const Vec3 &w) {
  const double a = w.norm();
  const Mat3 K = hat(w);
  if (a < 1e-8) return Mat3::Identity() + K + 0.5 * K * K;
  return Mat3::Identity() + std::sin(a) / a * K + (1 - std::cos(a)) / (a * a) * K * K;
}
inline Mat3 orthonormal(const Mat3 &R) { return Eigen::Quaterniond(R).normalized().toRotationMatrix(); }

struct Pose {  // of a body in the world: x_world = R x_body + p
  Mat3 R = Mat3::Identity();
  Vec3 p = Vec3::Zero();
  Pose() = default;
  Pose(const Mat3 &R_, const Vec3 &p_) : R(R_), p(p_) {}
  Pose inverse() const { return {R.transpose(), -(R.transpose() * p)}; }
  Pose operator*(const Pose &o) const { return {R * o.R, R * o.p + p}; }
  Vec3 operator*(const Vec3 &x) const { return R * x + p; }
};

struct Camera {
  double fx = 0, fy = 0, cx = 0, cy = 0, k[4] = {0, 0, 0, 0};
  int w = 0, h = 0;

  // Pixel of a direction (any length; it only has to be in front of cos_min), and the derivative by the direction.
  Vec2 project(const Vec3 &q, Mat23 *J = nullptr) const {
    const double r2 = q.x() * q.x() + q.y() * q.y(), r = std::sqrt(r2), n2 = r2 + q.z() * q.z();
    if (r < 1e-9 * std::abs(q.z()) + 1e-300) {
      if (J) *J << fx / q.z(), 0, 0, 0, fy / q.z(), 0;
      return {cx, cy};
    }
    const double th = std::atan2(r, q.z()), t2 = th * th;
    const double d = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))));
    const double x = q.x() / r, y = q.y() / r;
    if (J) {
      const double dd = 1 + t2 * (3 * k[0] + t2 * (5 * k[1] + t2 * (7 * k[2] + t2 * 9 * k[3])));
      const Vec3 dth(q.z() * x / n2, q.z() * y / n2, -r / n2);
      const Vec3 dx(y * y / r, -x * y / r, 0), dy(-x * y / r, x * x / r, 0);
      J->row(0) = fx * (dd * x * dth + d * dx).transpose();
      J->row(1) = fy * (dd * y * dth + d * dy).transpose();
    }
    return {fx * d * x + cx, fy * d * y + cy};
  }
  // Unit direction of a pixel.
  Vec3 ray(const Vec2 &u) const {
    const double a = (u.x() - cx) / fx, b = (u.y() - cy) / fy, d = std::sqrt(a * a + b * b);
    if (d < 1e-12) return Vec3::UnitZ();
    double th = d;
    for (int i = 0; i < 10; ++i) {
      const double t2 = th * th, f = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3])))) - d;
      const double s = f / (1 + t2 * (3 * k[0] + t2 * (5 * k[1] + t2 * (7 * k[2] + t2 * 9 * k[3]))));
      th -= s;
      if (std::abs(s) < 1e-13) break;
    }
    return {std::sin(th) * a / d, std::sin(th) * b / d, std::cos(th)};
  }
  bool inside(const Vec2 &u, double border) const { return u.x() >= border && u.y() >= border && u.x() < w - border && u.y() < h - border; }
};
}  // namespace vs
