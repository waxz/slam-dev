// Plugin interfaces for swapping SLAM stages between frameworks (ours, Cartographer, and later others).
//
// The goal is attribution: run the same pipeline with one stage replaced at a time, so a difference in the result
// points at that stage. Every stage sees the same data and the same keyframe map; only the module changes.
//
//   IOdometry     relative motion prior for a scan interval (wheel+IMU, wheel only, none = constant velocity)
//   IScanMatcher  pose of a scan against the local map, from a prediction; reports the translation information
//                 ratio of its result (computed the same way for every matcher) so keyframe / submap decisions do
//                 not depend on which matcher ran
//   map           KeyframeMap (ct_kfmap.hpp): keyframes, adaptive submaps, submap pose graph; renders whatever
//                 representation a matcher needs from the keyframes at their current poses
//
// Adding a framework = implementing one of these classes (e.g. a KISS-ICP point-to-point matcher, a slam_toolbox /
// Karto correlative matcher, an NDT matcher) and registering it in slam_modular.cc.

struct ScanIn {
  int i;
  double t;
  const float* r;  // ranges (already through the scan filter)
  int N;
  const std::vector<double>* ang;
  const std::vector<double>* frac;  // beam time as a fraction of the interval to the next stamp
};

struct Prediction {
  Pose b, e;    // predicted begin / end pose of the sweep
  Pose anchor;  // previous end pose (continuity)
  Pose du;      // odometry delta over the interval (body frame at b)
};

struct MatchOut {
  Pose b, e;
  bool ok = false;
  double tratio = 0;  // translation information ratio of the result (common definition, see info_ratio)
  double kappa = 0;   // robust residual scale
  int ncorr = 0;
};

class IOdometry {
 public:
  virtual ~IOdometry() = default;
  virtual const char* name() const = 0;
  virtual Pose delta(int i) = 0;  // motion from stamp i to i+1 in the body frame at i
  virtual void feedback(int /*i*/, const Pose& /*estimated_delta*/) {}
};

class IScanMatcher {
 public:
  virtual ~IScanMatcher() = default;
  virtual const char* name() const = 0;
  virtual MatchOut match(const ScanIn& s, const Prediction& p, KeyframeMap& map, int mode) = 0;
};

// Translation information ratio of a pose against the rendered voxel map (GICP form, unweighted): the common
// degeneracy measure every matcher reports.
inline double info_ratio(VoxelMap& vm, const ScanIn& s, const Pose& b, const Pose& e) {
  vm.new_scan();
  double T11 = 0, T12 = 0, T22 = 0;
  const double det = wrap(e.t - b.t);
  for (int j = 0; j < s.N; ++j) {
    const double rj = s.r[j];
    if (!std::isfinite(rj) || rj < 0.15 || rj > 14.0) continue;
    const double sj = (*s.frac)[j];
    const double th = b.t + sj * det + (*s.ang)[j];
    const double X = b.x + sj * (e.x - b.x) + rj * std::cos(th), Y = b.y + sj * (e.y - b.y) + rj * std::sin(th);
    const Line& L = vm.line(X, Y);
    if (!L.cov) continue;
    const double k2 = 0.02 * 0.02;
    const double a11 = L.cxx + k2, a12 = L.cxy, a22 = L.cyy + k2, dd = a11 * a22 - a12 * a12;
    if (dd <= 0) continue;
    T11 += a22 / dd, T12 += -a12 / dd, T22 += a11 / dd;
  }
  const double dsc = std::sqrt(std::max(0.25 * (T11 - T22) * (T11 - T22) + T12 * T12, 0.0));
  return (0.5 * (T11 + T22) - dsc) / std::max(0.5 * (T11 + T22) + dsc, 1e-12);
}
