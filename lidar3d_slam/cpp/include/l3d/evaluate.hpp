// Trajectory metrics: ATE with the first pose aligned, ATE after the best rigid
// alignment, end-pose error.
#pragma once
#include <Eigen/Geometry>

#include "se3.hpp"
#include <vector>

namespace l3d {
struct Ate {
  double first = 0, rigid = 0, end = 0;
};
inline Ate evaluate(const std::vector<Mat4> &est, const std::vector<Mat4> &gt) {
  const size_t n = std::min(est.size(), gt.size());
  Ate r;
  if (n == 0)
    return r;
  const Mat4 A = gt[0] * inv(est[0]);
  double s = 0;
  Eigen::Matrix3Xd E(3, n), G(3, n);
  for (size_t i = 0; i < n; ++i) {
    s += (apply(A, trans(est[i])) - trans(gt[i])).squaredNorm();
    E.col(i) = trans(est[i]);
    G.col(i) = trans(gt[i]);
  }
  r.first = std::sqrt(s / n);
  const Eigen::Matrix4d M = Eigen::umeyama(E, G, false);
  double s2 = 0;
  for (size_t i = 0; i < n; ++i)
    s2 += (M.topLeftCorner<3, 3>() * E.col(i) + M.topRightCorner<3, 1>() -
           G.col(i))
              .squaredNorm();
  r.rigid = std::sqrt(s2 / n);
  r.end = (apply(A, trans(est[n - 1])) - trans(gt[n - 1])).norm();
  return r;
}
} // namespace l3d
