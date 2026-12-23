// Plugin interfaces (see the Python reference, lidar3d_slam/interfaces.py).
// Swap one stage at a time.
#pragma once
#include "kdtree.hpp"
#include "registry.hpp"
#include "types.hpp"

namespace l3d {
struct IPreprocessor {
  virtual ~IPreprocessor() = default;
  // Point spacing of the last sweep relative to the configured one (< 1 where
  // the scene is narrow and the sweep was sampled more finely).
  virtual double scale() const { return 1; }
  virtual void run(const Frame &f, Cloud &pts,
                   std::vector<double> &frac) const = 0;
};
struct IOdometry {
  virtual ~IOdometry() = default;
  virtual Mat4 delta(const Frame &f) = 0; // predicted motion over this sweep,
                                          // body frame at its start
  virtual void feedback(const Frame &, const Mat4 & /*estimated step*/) {}
  // Predicted motion between the poses of two consecutive sweeps when a pose
  // belongs to the fraction `ref` of its sweep (0.5: the middle). A sensor that
  // measures the motion must integrate from ref to ref; the default is the
  // whole of the earlier sweep, which is right only for ref = 0.
  virtual Mat4 predict(const Frame &prev, const Frame &, double /*ref*/) {
    return delta(prev);
  }
  // Measured rotation since the sweep's start at the sample times t (s); false
  // if it is not measured.
  virtual bool rotation_curve(const Frame &, std::vector<double> & /*t*/,
                              std::vector<Mat3> & /*R*/) const {
    return false;
  }
};
struct IDeskewer {
  virtual ~IDeskewer() = default;
  virtual Cloud run(const Cloud &pts, const std::vector<double> &frac,
                    const Mat4 &delta) const = 0;
  // The same with a measured rotation curve instead of a constant rate.
  virtual Cloud run_curve(const Cloud &pts, const std::vector<double> &frac,
                          const Mat4 &delta, const std::vector<double> & /*t*/,
                          const std::vector<Mat3> & /*R*/) const {
    return run(pts, frac, delta);
  }
};
struct ILocalMap {
  virtual ~ILocalMap() = default;
  virtual bool empty() const = 0;
  // Up to k map points nearest to q with squared distance < maxd2, ascending
  // (out_pts, out_d2); returns how many.
  virtual int knn(const Vec3 &q, int k, double maxd2, Vec3 *out_pts,
                  double *out_d2) const = 0;
  virtual bool insert(const Cloud &world, const Mat4 &T) = 0;
  // Spacing of the points inserted from now on, relative to the configured one.
  virtual void set_scale(double) {}
  // Share of the points that were new to the map but refused because their cell
  // was full (diagnostic; 0 where there is no such limit).
  virtual double refused() const { return 0; }
};
struct IScanMatcher {
  virtual ~IScanMatcher() = default;
  virtual MatchOut match(const Cloud &pts, const Mat4 &T0,
                         const ILocalMap &map) const = 0;
  // Called once per sweep with the accepted result of match() and the
  // prediction it started from (a matcher that adapts to the quality of the
  // motion model, like the adaptive gate of p2point, learns here and not inside
  // match()).
  // Widen the correspondence gate for this sweep (>= 1): the prediction is
  // less certain, e.g. in a fast turn. A matcher without a fixed gate ignores
  // it.
  virtual void gate_scale(double) {}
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
