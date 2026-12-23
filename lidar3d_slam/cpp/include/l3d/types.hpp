#pragma once
#include <memory>
#include <optional>
#include <vector>

#include "se3.hpp"

namespace l3d {
using Cloud = std::vector<Vec3>;

// One inertial sample inside a sweep: time after the sweep's start, gyro (rad/s)
// and accelerometer (m/s^2) in the lidar frame (the rotation between the IMU
// and the lidar is taken as identity or applied by the exporter).
struct ImuSample {
  double t = 0;
  Vec3 gyro = Vec3::Zero(), acc = Vec3::Zero();
};

// One lidar sweep with the synchronous side data a front end may use.
struct Frame {
  int index = 0;
  double stamp = 0;
  double span = 0;          // s from the first to the last point (0: not known)
  Cloud points;             // lidar frame at each point's own time
  std::vector<double> frac; // fire time as a fraction of the sweep
  std::optional<Mat4> odom; // motion from this sweep's start to the next one's
  std::optional<Eigen::Vector2d> gravity; // roll, pitch at the sweep start
  std::vector<ImuSample> imu; // samples from this sweep's start to the next
                              // one's (L3S2 files)
};

struct MatchOut {
  Mat4 T = Mat4::Identity();
  bool ok = false;
  double rms = 0, med = 0, gate = 0; // gate: correspondence gate used (p2point)
  int n_eff = 0, iters = 0,
      queries = 0;       // queries: neighbour searches done (cache misses)
  Mat6 H = Mat6::Zero(); // (rot, trans) information, unscaled
  bool degenerate = false;
  // diagnostics of the plane fits: mean radius of the patches (m), mean plane
  // thickness (m), share of the points with a usable plane
  double patch_r = 0, thick = 0, planar = 0;
};

struct Keyframe {
  int id = 0, frame_index = 0;
  double stamp = 0;
  Mat4 T_odom = Mat4::Identity(); // front-end pose (never changes)
  Mat4 T_opt = Mat4::Identity();  // back-end estimate
  Cloud cloud; // deskewed, downsampled, in the keyframe's frame
  std::optional<Eigen::Vector2d> gravity;
  double path_len = 0;
};

struct Edge {
  int i = 0, j = 0;
  Mat4 T = Mat4::Identity(); // measured pose of j in i
  Vec6 sigma = Vec6::Ones(); // 1-sigma (rot x3, trans x3)
  bool loop = false;
};
using EdgePtr = std::shared_ptr<Edge>;
} // namespace l3d
