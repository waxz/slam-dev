// Patches, bundle adjustment and the odometry, on made-up data with a known answer.
#include <cstdio>
#include <random>
#include "room.hpp"

static void test_patch() {
  paint(0, 0, 0);
  cv::Mat a(120, 160, CV_8U), b = a.clone();
  const Mat2 A = (Mat2() << 1.1, 0.2, -0.1, 0.9).finished();  // pixels of a per pixel of b
  const Vec2 ua(80, 60), ub(70.3, 55.8);
  for (int y = 0; y < 120; ++y)
    for (int x = 0; x < 160; ++x) {
      a.at<uchar>(y, x) = cv::saturate_cast<uchar>(paint(0, 0.05 * x, 0.05 * y));
      const Vec2 q = ua + A * (Vec2(x, y) - ub);
      b.at<uchar>(y, x) = cv::saturate_cast<uchar>(0.7 * paint(0, 0.05 * q.x(), 0.05 * q.y()) + 25);  // darker, less contrast
    }
  const Pyramid pa = pyramid(a), pb = pyramid(b);
  for (int L = 0; L < 2; ++L) {
    Patch p;
    p.cut(pa, ua, A, L);
    CHECK(p.ok);
    Vec2 u = ub + Vec2(1.3, -0.9);
    const float z = p.align(pb[L], L, u);
    CHECK(z > 0.98 && (u - ub).norm() < 0.06 * (1 << L));
  }
  Patch flat;
  flat.cut(pyramid(cv::Mat(120, 160, CV_8U, cv::Scalar(90))), ua, A, 0);
  CHECK(!flat.ok);
}

// Keyframes along a line with exact or noisy observations of random points.
static Map world(double noise, unsigned seed, int K = 12) {
  Map m;
  m.rig = rig();
  std::mt19937 g(seed);
  std::normal_distribution<double> N;
  std::uniform_real_distribution<double> U(0, 1);
  for (int k = 0; k < K; ++k) {
    m.kfs.emplace_back();
    m.kfs[k].id = k, m.kfs[k].T = Pose(Exp(Vec3(0, 0.03 * k, 0)), Vec3(0.4 * k, 0.02 * k, 0.1 * k));
  }
  for (int i = 0; i < 1200; ++i) {
    const Vec3 X(-3 + 11 * U(g), -3 + 6 * U(g), 3 + 12 * U(g));
    Point p;
    p.id = (int)m.pts.size(), p.kf = -1;
    for (int k = i % K; k < K; ++k) {  // found in any keyframe, then seen by the next four
      const Vec3 q = m.kfs[k].T.inverse() * X, r = m.rig.T10 * q;
      Obs o;
      o.pt = p.id, o.u = m.rig.cam[0].project(q), o.ur = m.rig.cam[1].project(r), o.s = 0.5;
      if (q.z() <= 0 || !m.rig.cam[0].inside(o.u, 5) || (p.kf >= 0 && k > p.kf + 4)) continue;
      o.stereo = r.z() > 0 && m.rig.cam[1].inside(o.ur, 5);
      if (p.kf < 0) {
        if (!o.stereo) continue;
        p.kf = k, p.u = o.u, p.ray = m.rig.cam[0].ray(o.u), p.rho = 1 / q.norm();
      } else {
        o.u += noise * Vec2(N(g), N(g));
      }
      o.ur += noise * Vec2(N(g), N(g));
      p.seen.emplace_back(k, (int)m.kfs[k].obs.size()), m.kfs[k].obs.push_back(o);
    }
    if (p.kf >= 0) m.pts.push_back(p);
  }
  return m;
}
static void test_adjust() {
  for (const double noise : {0.0, 0.3}) {
    Map m = world(noise, 3);
    const Map truth = m;
    std::mt19937 g(4);
    std::normal_distribution<double> N;
    for (int k = 4; k < 12; ++k) m.kfs[k].T.R *= Exp(0.01 * Vec3(N(g), N(g), N(g))), m.kfs[k].T.p += 0.04 * Vec3(N(g), N(g), N(g));
    for (Point &p : m.pts) p.rho *= 1 + 0.05 * N(g);
    m.soft_p = 0;
    const Map::BaReport r = m.adjust(8, 15);
    double e = 0;
    for (int k = 4; k < 12; ++k) e = std::max(e, (m.kfs[k].T.p - truth.kfs[k].T.p).norm());
    CHECK(r.poses == 8 && r.cost < 0.2 * r.cost0);
    CHECK(noise == 0 ? e < 1e-4 : e < 0.02);
    CHECK((m.kfs[3].T.p - truth.kfs[3].T.p).norm() == 0);
  }
  // a map that is 5 % too large: the stereo pair corrects the newest keyframes, unless older ones are held as if they were exact
  double spacing[2];
  for (const int soft : {0, 1}) {
    Map m = world(0.1, 7);
    for (Keyframe &k : m.kfs) k.T.p *= 1.05;
    for (Point &p : m.pts) p.rho /= 1.05;
    m.soft_p = soft ? 0.05 : 0;
    m.adjust(6, 15);
    const double now = (m.kfs[11].T.p - m.kfs[6].T.p).norm(), was = 5 * Vec3(0.4, 0.02, 0.1).norm();
    spacing[soft] = now / was - 1;
  }
  CHECK(std::abs(spacing[1]) < 0.5 * std::abs(spacing[0]) + 1e-3);
  std::printf("map 5 %% too large, after one adjustment: older keyframes held firmly %+.1f %%, softly %+.1f %%\n", 100 * spacing[0], 100 * spacing[1]);
}

static void test_odometry() {
  const Rig r = rig();
  std::vector<Record> film;
  const double dt = 1 / 15.0;
  for (int k = 0; k < 75; ++k) film.push_back(shot(r, k, dt));
  std::vector<Vec3> first;
  for (int run = 0; run < 2; ++run) {  // twice the same
    StereoOdometry vo(r);
    double worst = 0, turn = 0;
    for (int k = 0; k < (int)film.size(); ++k) {
      const FrameResult f = vo.process(film[k]);
      CHECK(f.ok);
      const Pose E = (path(0).inverse() * path(film[k].t)).inverse() * vo.T;
      worst = std::max(worst, E.p.norm()), turn = std::max(turn, Eigen::AngleAxisd(E.R).angle());
      if (run == 0) first.push_back(vo.T.p);
      else CHECK(vo.T.p == first[k]);
    }
    if (run == 0) std::printf("a walk of %.1f m in a room: at most %.1f mm and %.2f degrees off, %zu keyframes\n", 1.5 * 0.5 * 74 * dt, 1e3 * worst, 57.3 * turn, vo.map.kfs.size());
    CHECK(worst < 0.03 && turn < 0.01);
  }
  StereoOdometry vo(r);  // without the inertial state: five dark frames: says so, and goes on
  vo.opt.imu = false;
  int lost = 0;
  for (int k = 0; k < 60; ++k) {
    const bool dark = k >= 30 && k < 35;
    Record q = film[k];
    if (dark)
      for (cv::Mat &m : q.im) m = cv::Mat(m.size(), m.type(), cv::Scalar(5));
    const FrameResult f = vo.process(q);
    CHECK(f.ok == !dark);
    lost += !f.ok;
  }
  const double e = ((path(0).inverse() * path(film[59].t)).inverse() * vo.T).p.norm();
  std::printf("dark for %d frames: %.1f mm off at the end\n", lost, 1e3 * e);
  CHECK(e < 0.06);
}
static void test_inertial() {
  const Rig r = rig();
  const double dt = 1 / 15.0;
  StereoOdometry vo(r);
  double worst = 0, dark = 0;
  int blind = 0;
  for (int k = 0; k < 150; ++k) {
    Record q = shot(r, k, dt);
    if (k >= 100 && k < 120)
      for (cv::Mat &m : q.im) m = cv::Mat(m.size(), m.type(), cv::Scalar(5));
    const FrameResult f = vo.process(q);
    CHECK(f.ok);
    const double e = ((path(0).inverse() * path(q.t)).inverse() * vo.T).p.norm();
    (f.blind ? dark : worst) = std::max(f.blind ? dark : worst, e), blind += f.blind;
  }
  CHECK(vo.map.inertial && blind >= 20 && blind < 24);
  const double tilt = std::acos(std::min(1.0, vo.map.gravity().normalized().dot((path(0).R.transpose() * G).normalized())));
  const Vec3 eg = vo.nav.bg - Vec3(0.004, -0.003, 0.002), ea = vo.nav.ba - Vec3(0.05, 0.1, -0.2);
  std::printf("with the IMU: at most %.0f mm off with light, %.0f mm in %d dark images; gravity %.2f degrees, biases %.4f rad/s and %.3f m/s2 off\n", 1e3 * worst, 1e3 * dark, blind, 57.3 * tilt, eg.norm(), ea.norm());
  CHECK(worst < 0.08 && dark < 0.15 && tilt < 0.01 && eg.norm() < 0.004 && ea.norm() < 0.1);
}
int main() {
  test_patch();
  test_adjust();
  test_odometry();
  test_inertial();
  std::printf(failures ? "FAILED\n" : "all tests passed\n");
  return failures != 0;
}
