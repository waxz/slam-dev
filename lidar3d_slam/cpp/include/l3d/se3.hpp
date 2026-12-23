// Minimal SE(3) helpers on 4x4 matrices. Perturbations use the decoupled form
// Exp(w, v) = (Exp_so3(w), v), applied on the left of a pose: T' = (Exp(w) R,
// Exp(w) t + v). Same convention as the Python reference (lidar3d_slam/se3.py).
#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>

namespace l3d {
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Mat4 = Eigen::Matrix4d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat6 = Eigen::Matrix<double, 6, 6>;

inline Mat3 hat(const Vec3 &w) {
  Mat3 K;
  K << 0, -w.z(), w.y(), w.z(), 0, -w.x(), -w.y(), w.x(), 0;
  return K;
}
inline Mat3 expSO3(const Vec3 &w) {
  const double th = w.norm();
  const Mat3 K = hat(w);
  if (th < 1e-9)
    return Mat3::Identity() + K;
  return Mat3::Identity() + std::sin(th) / th * K +
         (1 - std::cos(th)) / (th * th) * K * K;
}
inline Vec3 logSO3(const Mat3 &R) {
  const Eigen::AngleAxisd aa(R);
  return aa.angle() * aa.axis();
}
inline Mat4 makeT(const Mat3 &R, const Vec3 &t) {
  Mat4 T = Mat4::Identity();
  T.topLeftCorner<3, 3>() = R;
  T.topRightCorner<3, 1>() = t;
  return T;
}
inline Mat3 rot(const Mat4 &T) { return T.topLeftCorner<3, 3>(); }
inline Vec3 trans(const Mat4 &T) { return T.topRightCorner<3, 1>(); }
inline Mat4 inv(const Mat4 &T) {
  const Mat3 Rt = rot(T).transpose();
  return makeT(Rt, -Rt * trans(T));
}
// Nearest rotation (the rotation of the quaternion made from R): composing
// poses and their inverses, with inv() taking the transpose, amplifies any
// departure from orthonormality, by about 2.4x per sweep for T_ * (T_prev^-1
// T_), so a long run has to re-project its poses.
inline Mat4 orthonormalized(const Mat4 &T) {
  Eigen::Quaterniond q(Mat3(T.topLeftCorner<3, 3>()));
  q.normalize();
  Mat4 O = T;
  O.topLeftCorner<3, 3>() = q.toRotationMatrix();
  return O;
}
inline Mat4 perturb(const Mat4 &T, const Vec6 &d) {
  const Mat3 R = expSO3(d.head<3>());
  return makeT(R * rot(T), R * trans(T) + d.tail<3>());
}
inline Vec3 apply(const Mat4 &T, const Vec3 &p) {
  return rot(T) * p + trans(T);
}
inline Mat3 rpyMat(double r, double p, double y) {
  return (Eigen::AngleAxisd(y, Vec3::UnitZ()) *
          Eigen::AngleAxisd(p, Vec3::UnitY()) *
          Eigen::AngleAxisd(r, Vec3::UnitX()))
      .toRotationMatrix();
}
inline Vec3 toRpy(const Mat3 &R) {
  return {std::atan2(R(2, 1), R(2, 2)),
          -std::asin(std::max(-1.0, std::min(1.0, R(2, 0)))),
          std::atan2(R(1, 0), R(0, 0))};
}
// A fraction s of a relative motion: rotation by s*log(R), translation s*t.
inline Mat4 interpDelta(const Mat4 &D, double s) {
  return makeT(expSO3(s * logSO3(rot(D))), s * trans(D));
}
inline double rotAngle(const Mat4 &T) { return logSO3(rot(T)).norm(); }
} // namespace l3d
