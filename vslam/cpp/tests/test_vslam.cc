// The camera model, poses, and the recording reader.
#include <cstdio>
#include <random>
#include "vs/recording.hpp"
using namespace vs;
static int failures = 0;
#define CHECK(c) do { if (!(c)) { ++failures; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

static Camera fisheye() {
  Camera c;
  c.fx = 351, c.fy = 350.5, c.cx = 357, c.cy = 262, c.w = 720, c.h = 540;
  c.k[0] = -0.036, c.k[1] = -0.006, c.k[2] = 0.003, c.k[3] = -0.001;
  return c;
}
static void test_camera() {
  const Camera c = fisheye();
  std::mt19937 g(1);
  std::uniform_real_distribution<double> U(0, 1);
  for (int i = 0; i < 2000; ++i) {
    const Vec2 u(720 * U(g), 540 * U(g));
    const Vec3 q = c.ray(u) * (0.2 + 30 * U(g));
    Mat23 J;
    CHECK((c.project(q, &J) - u).norm() < 1e-8);
    for (int k = 0; k < 3; ++k) {
      const Vec3 d = 1e-6 * q.norm() * Vec3::Unit(k);
      CHECK(((c.project(q + d) - c.project(q - d)) / (2 * d.norm()) - J.col(k)).norm() < 1e-4 * (1 + J.norm()));
    }
  }
  Mat23 J;
  CHECK((c.project(Vec3(0, 0, 2), &J) - Vec2(357, 262)).norm() < 1e-12 && std::abs(J(0, 0) - 175.5) < 1e-9);  // straight ahead
  CHECK(std::isfinite(c.project(Vec3(1, 0, 0)).x()));  // 90 degrees to the side
}
static void test_pose() {
  std::mt19937 g(2);
  std::normal_distribution<double> N;
  for (int i = 0; i < 100; ++i) {
    const Pose A(Exp(Vec3(N(g), N(g), N(g))), Vec3(N(g), N(g), N(g))), B(Exp(Vec3(N(g), N(g), N(g))), Vec3(N(g), N(g), N(g)));
    const Vec3 x(N(g), N(g), N(g));
    CHECK(((A * B) * x - A * (B * x)).norm() < 1e-12 && (A.inverse() * (A * x) - x).norm() < 1e-12);
  }
  CHECK((Exp(Vec3(1e-9, 0, 0)) - Mat3::Identity() - hat(Vec3(1e-9, 0, 0))).norm() < 1e-15);
}
static void test_recording(const std::string &dir) {
  const std::string p = dir + "/vs_test.cam";
  std::ofstream f(p, std::ios::binary);
  f.write("CAM1\0\0\0\0", 8);
  auto rec = [&](uint8_t kind, uint8_t cam, double t, const void *d, uint32_t n) {
    struct { uint8_t k, c; uint16_t z; uint32_t n; double t; } h{kind, cam, 0, n, t};
    f.write((char *)&h, 16), f.write((const char *)d, n);
  };
  std::vector<uchar> png;
  cv::imencode(".png", cv::Mat(20, 30, CV_8U, cv::Scalar(77)), png);
  const double imu[6] = {1, 2, 3, 4, 5, 6};
  rec(1, 1, -1, png.data(), png.size());  // recordings begin and end anywhere: here with one image of camera 1
  for (int k = 0; k < 5; ++k) {
    for (int j = 0; j < 3; ++j) rec(2, 0, k + 0.1 * j - 0.5, imu, 48);
    rec(1, 0, k, png.data(), png.size());
    if (k == 3) rec(1, 1, k, "broken", 6);
    else if (k != 1) rec(1, 1, k, png.data(), png.size());  // k = 1: the right image is missing
  }
  rec(1, 0, 9, png.data(), png.size() - 5);  // not cut, but the file ends without its partner
  f.close();
  CamReader r(p);
  Record q;
  std::vector<double> t;
  std::vector<size_t> n;
  while (r.next(q)) {
    t.push_back(q.t), n.push_back(q.imu.size());
    if (q.t == -1) {
      CHECK(q.im[0].empty() && !q.im[1].empty());
      continue;
    }
    CHECK(q.im[0].at<uchar>(3, 3) == 77 && q.imu[0].acc.z() == 6 && q.im[1].empty() == (q.t == 1 || q.t == 3));
  }
  CHECK(t == std::vector<double>({-1, 0, 1, 2, 3, 4}));  // without a partner, or with a damaged one: the other image alone
  size_t all = 0;
  for (size_t x : n) all += x;
  CHECK(all == 15);  // no IMU sample is lost
  std::remove(p.c_str());
  bool threw = false;
  try { load_rig("/nonexistent.json"); } catch (const std::exception &) { threw = true; }
  CHECK(threw);
}
int main(int c, char **v) {
  test_camera();
  test_pose();
  test_recording(c > 1 ? v[1] : "/dev/shm");
  if (c > 2) {
    const Rig r = load_rig(v[2]);
    std::printf("rig: baseline %.4f m, f %.2f, imu clock %.2f ms\n", r.T10.p.norm(), r.cam[0].fx, 1e3 * r.t_imu_minus_cam);
  }
  std::printf(failures ? "FAILED\n" : "all tests passed\n");
  return failures != 0;
}
