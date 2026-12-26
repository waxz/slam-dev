// A pose graph in four directions: place and heading. Roll and pitch are seen by the accelerometer and do not drift (cookbook chapter 19).
#pragma once
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include "camera.hpp"
namespace vs {
struct Edge {
  int a, b;
  Pose Z;               // b seen from a
  double sp, sy;        // standard deviations: place (m), heading (rad)
  bool loop = false;    // may be wrong: counts less when it disagrees (Cauchy)
};
struct GraphReport { double before = 0, after = 0; int iterations = 0; };
// Moves T; node 0 stays. up: the axis of heading in the world. wide > 1: the kernel of the loops starts so many times wider and is tightened from step to
// step: a right loop that begins many sigmas off would be taken for a wrong one otherwise.
inline GraphReport relax(std::vector<Pose> &T, const std::vector<Edge> &edges, const Vec3 &up, int iterations = 10, double wide = 1) {
  GraphReport rep;
  const int n = 4 * ((int)T.size() - 1);
  if (n <= 0) return rep;
  typedef Eigen::Matrix<double, 4, 4> M4;
  typedef Eigen::Matrix<double, 4, 1> V4;
  auto error = [&](const Edge &e) {  // place, heading; in sigmas
    const Pose &A = T[e.a], &B = T[e.b];
    const Eigen::AngleAxisd w(B.R * (A.R * e.Z.R).transpose());
    V4 r;
    r << (A.R.transpose() * (B.p - A.p) - e.Z.p) / e.sp, w.angle() * w.axis().dot(up) / e.sy;
    return r;
  };
  double c2 = 9 * wide * wide;
  auto cost = [&] {
    double s = 0;
    for (const Edge &e : edges) {
      const double q = error(e).squaredNorm();
      s += e.loop ? c2 * std::log1p(q / c2) : q;
    }
    return s;
  };
  double now = cost(), lam = 1e-8;
  rep.before = now;
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> f;
  for (int it = 0; it < iterations; ++it) {
    if (it && c2 > 9) c2 = std::max(9.0, c2 / 9), now = cost();
    std::vector<Eigen::Triplet<double>> t;
    Eigen::VectorXd g = Eigen::VectorXd::Zero(n);
    for (const Edge &e : edges) {
      const Pose &A = T[e.a], &B = T[e.b];
      const V4 r = error(e);
      const double w = e.loop ? 1 / (1 + r.squaredNorm() / c2) : 1;
      const Mat3 Rt = A.R.transpose();
      M4 Ja = M4::Zero(), Jb = M4::Zero();  // by (place, heading)
      Ja.block<3, 3>(0, 0) = -Rt / e.sp, Ja.block<3, 1>(0, 3) = -Rt * up.cross(B.p - A.p) / e.sp, Ja(3, 3) = -1 / e.sy;
      Jb.block<3, 3>(0, 0) = Rt / e.sp, Jb(3, 3) = 1 / e.sy;
      const int i[2] = {4 * (e.a - 1), 4 * (e.b - 1)};
      const M4 *J[2] = {&Ja, &Jb};
      for (int x = 0; x < 2; ++x) {
        if (i[x] < 0) continue;
        g.segment<4>(i[x]) += w * J[x]->transpose() * r;
        for (int y = 0; y < 2; ++y) {
          if (i[y] < 0) continue;
          const M4 H = w * J[x]->transpose() * *J[y];
          for (int k = 0; k < 16; ++k) t.emplace_back(i[x] + k % 4, i[y] + k / 4, H(k % 4, k / 4));
        }
      }
    }
    for (int k = 0; k < n; ++k) t.emplace_back(k, k, 1e-9 + lam);
    Eigen::SparseMatrix<double> H(n, n);
    H.setFromTriplets(t.begin(), t.end());
    f.compute(H);
    if (f.info() != Eigen::Success) break;
    const Eigen::VectorXd x = -f.solve(g);
    if (!x.allFinite()) break;
    const std::vector<Pose> old = T;
    for (size_t k = 1; k < T.size(); ++k) {
      const auto d = x.segment<4>(4 * (k - 1));
      T[k].p += d.head<3>(), T[k].R = orthonormal(Exp(d[3] * up) * T[k].R);
    }
    ++rep.iterations;
    const double c = cost();
    if (c <= now) {
      const bool done = c2 <= 9 && now - c < 1e-6 * now + 1e-12;
      now = c, lam = std::max(1e-8, lam * 0.1);
      if (done) break;
    } else {
      T = old, lam = std::max(1e-3, lam * 100);
    }
  }
  rep.after = now;
  return rep;
}
}  // namespace vs
