// A made-up room with painted walls, a fisheye stereo pair with an IMU, and a walk through it: data with a known answer.
#pragma once
#include <random>
#include "vs/odometry.hpp"
using namespace vs;
static int failures = 0;
#define CHECK(c) do { if (!(c)) { ++failures; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

static Rig rig() {
  Rig r;
  for (Camera &c : r.cam) {
    c.fx = 176, c.fy = 175.5, c.cx = 178, c.cy = 131, c.w = 360, c.h = 270;
    c.k[0] = -0.036, c.k[1] = -0.006, c.k[2] = 0.003, c.k[3] = -0.001;
  }
  r.cam[1].cx = 181, r.cam[1].cy = 143, r.cam[1].fx = 175;  // as unequal as a real pair: equal ones hide which camera was meant
  r.T10 = Pose(Exp(Vec3(0.006, -0.007, 0.009)), Vec3(0.11, 0.001, -0.002));
  r.T0i = Pose(Exp(Vec3(-1.2, 1.2, -1.2)), Vec3(-0.05, 0.01, -0.05));
  r.t_imu_minus_cam = 0.002;
  return r;
}
// A room 10 x 6 x 10 m with smooth random paint; what a camera at T (camera 0 or 1) sees of it.
static double paint(int wall, double a, double b) {
  double s = 0;
  static std::vector<std::array<double, 4>> w;
  if (w.empty()) {
    std::mt19937 g(5);
    std::uniform_real_distribution<double> U(0, 1);
    for (int i = 0; i < 6 * 24; ++i) {
      const double f = 1.5 * std::pow(10, U(g)), t = 6.283 * U(g);
      w.push_back({f * std::cos(t), f * std::sin(t), 6.283 * U(g), 1 / std::sqrt(f)});
    }
  }
  for (int i = 0; i < 24; ++i) {
    const auto &q = w[24 * wall + i];
    s += q[3] * std::sin(q[0] * a + q[1] * b + q[2]);
  }
  return 128 + 30 * s;
}
static cv::Mat see(const Camera &c, const Pose &T) {
  const Vec3 half(5, 3, 5);
  cv::Mat m(c.h, c.w, CV_8U);
  cv::parallel_for_(cv::Range(0, c.h), [&](const cv::Range &rows) {
    for (int y = rows.start; y < rows.end; ++y)
      for (int x = 0; x < c.w; ++x) {
        const Vec3 d = T.R * c.ray(Vec2(x, y));
        double best = 1e9;
        int axis = 0;
        for (int a = 0; a < 3; ++a) {
          const double k = ((d[a] > 0 ? half[a] : -half[a]) - T.p[a]) / d[a];
          if (k > 0 && k < best) best = k, axis = a;
        }
        const Vec3 p = T.p + best * d;
        m.at<uchar>(y, x) = cv::saturate_cast<uchar>(paint(2 * axis + (d[axis] > 0), p[(axis + 1) % 3], p[(axis + 2) % 3]));
      }
  });
  return m;
}
static Pose path(double t) { return Pose(Exp(Vec3(0.1 * std::sin(1.3 * t), 0.5 * t, 0.05 * std::sin(2 * t))), Vec3(1.5 * std::sin(0.5 * t), 0.2 * std::sin(1.1 * t), 1.5 - 1.5 * std::cos(0.5 * t))); }

static const Vec3 G(0, 9.81, 0);  // the path's y axis points down
static Record shot(const Rig &r, int k, double dt) {
  Record q;
  q.t = k * dt;
  const Pose T = path(q.t);
  q.im[0] = see(r.cam[0], T), q.im[1] = see(r.cam[1], T * r.T10.inverse());
  for (double t = k ? q.t - dt : q.t - 0.02; t < q.t + 0.0099; t += 0.005) {
    if (k && t < q.t - dt + 0.0099) continue;
    Imu s;
    s.t = t + r.t_imu_minus_cam;
    const Eigen::AngleAxisd a((path(t - 5e-4).R * r.T0i.R).transpose() * path(t + 5e-4).R * r.T0i.R);
    s.gyro = a.angle() / 1e-3 * a.axis() + Vec3(0.004, -0.003, 0.002);
    const Pose B0 = path(t - 1e-3) * r.T0i, B = path(t) * r.T0i, B1 = path(t + 1e-3) * r.T0i;
    s.acc = B.R.transpose() * ((B1.p - 2 * B.p + B0.p) / 1e-6 - G) + Vec3(0.05, 0.1, -0.2);
    q.imu.push_back(s);
  }
  return q;
}
