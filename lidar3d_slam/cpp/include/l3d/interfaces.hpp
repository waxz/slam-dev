// Plugin interfaces (see the Python reference, lidar3d_slam/interfaces.py).
// Swap one stage at a time.
#pragma once
#include "kdtree.hpp"
#include "registry.hpp"
#include "types.hpp"

namespace l3d {
struct IPreprocessor {
  virtual ~IPreprocessor() = default;
  virtual void run(const Frame &f, Cloud &pts,
                   std::vector<double> &frac) const = 0;
};
struct IOdometry {
  virtual ~IOdometry() = default;
  virtual Mat4 delta(const Frame &f) = 0; // predicted motion over this sweep,
                                          // body frame at its start
  virtual void feedback(const Frame &, const Mat4 & /*estimated step*/) {}
};
struct IDeskewer {
  virtual ~IDeskewer() = default;
  virtual Cloud run(const Cloud &pts, const std::vector<double> &frac,
                    const Mat4 &delta) const = 0;
};
struct ILocalMap {
  virtual ~ILocalMap() = default;
  virtual bool empty() const = 0;
  // Up to k map points nearest to q with squared distance < maxd2, ascending
  // (out_pts, out_d2); returns how many.
  virtual int knn(const Vec3 &q, int k, double maxd2, Vec3 *out_pts,
                  double *out_d2) const = 0;
  virtual bool insert(const Cloud &world, const Mat4 &T) = 0;
};
struct IScanMatcher {
  virtual ~IScanMatcher() = default;
  virtual MatchOut match(const Cloud &pts, const Mat4 &T0,
                         const ILocalMap &map) const = 0;
  // Called once per sweep with the accepted result of match() and the
  // prediction it started from (a matcher that adapts to the quality of the
  // motion model, like the adaptive gate of p2point, learns here and not inside
  // match()).
  virtual void accepted(const Mat4 & /*prediction*/, const Mat4 & /*result*/) {}
};
struct IKeyframePolicy {
  virtual ~IKeyframePolicy() = default;
  virtual bool want(const Mat4 &T, const Mat4 *last) const = 0;
};
struct IDetector {
  virtual ~IDetector() = default;
  virtual void add(const Keyframe &kf) = 0;
  // (keyframe id, initial guess of the pose of `kf` in that keyframe), best
  // first
  virtual std::vector<std::pair<int, Mat4>>
  candidates(const Keyframe &kf, const std::vector<Keyframe> &kfs) = 0;
};
struct IVerifier {
  virtual ~IVerifier() = default;
  virtual EdgePtr verify(const Keyframe &kf, const Keyframe &other,
                         const Mat4 &T_init,
                         const std::vector<Keyframe> &kfs) = 0;
};
struct IOptimizer {
  virtual ~IOptimizer() = default;
  virtual std::vector<Mat4>
  solve(std::vector<Mat4> poses, const std::vector<EdgePtr> &edges,
        const std::vector<std::pair<int, Eigen::Vector2d>> &gravity) const = 0;
};
} // namespace l3d
