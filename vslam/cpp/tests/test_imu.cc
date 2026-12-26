// The inertial state alone: against a path with a known answer, derivatives, and whether its uncertainty is honest (NEES).
#include <cstdio>
#include <random>
#include "vs/follow.hpp"
#include "vs/imu.hpp"
using namespace vs;
static int failures = 0;
#define CHECK(c) do { if (!(c)) { ++failures; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)
static const Vec3 G(0.3, -0.2, -9.8);

static Pose path(double t) {
  return Pose(Exp(Vec3(0.2 * std::sin(1.3 * t), 0.5 * t, 0.15 * std::sin(2 * t))), Vec3(1.5 * std::sin(0.5 * t), 0.2 * std::sin(3 * t), 1.5 - 1.5 * std::cos(0.8 * t)));
}
static Vec3 speed(double t) { return (path(t + 1e-5).p - path(t - 1e-5).p) / 2e-5; }
static std::deque<Imu> samples(double a, double b, const Vec3 &bg, const Vec3 &ba, double ng, double na, std::mt19937 &g, double rate = 200) {
  std::normal_distribution<double> N;
  std::deque<Imu> o;
  for (int i = 0; a + i / rate <= b + 1e-9; ++i) {
    const double t = a + i / rate, h = 1e-4;
    Imu s;
    s.t = t;
    s.gyro = Log(path(t - h).R.transpose() * path(t + h).R) / (2 * h) + bg + ng * std::sqrt(rate) * Vec3(N(g), N(g), N(g));
    s.acc = path(t).R.transpose() * ((path(t + h).p - 2 * path(t).p + path(t - h).p) / (h * h) - G) + ba + na * std::sqrt(rate) * Vec3(N(g), N(g), N(g));
    o.push_back(s);
  }
  return o;
}
static Nav truth(double t, const Vec3 &bg, const Vec3 &ba) { return {path(t), speed(t), bg, ba}; }

// The pose at IMU rate from states that come late: right, without steps, through a silent IMU, with corrections of 5 cm in between.
static void test_follower() {
  std::mt19937 g(4);
  std::normal_distribution<double> N;
  const Vec3 bg(0.01, -0.02, 0.005), ba(0.1, -0.05, 0.2);
  const auto s = samples(0, 12, bg, ba, 1e-3, 1e-2, g);
  Follower f;
  std::deque<std::pair<double, double>> due;  // ready at, of the time
  double next = 0.1, worst = 0, silent = 0, step = 0, brk = 0, late = 0, shift = 0;
  int n = 0, given = 0;
  Follower::Out last;
  bool have = false;
  auto run = [&](double t, const Imu *q) {
    for (; next <= t; next += 1 / 30.0) due.emplace_back(next + 0.05, next);
    for (; !due.empty() && due.front().first <= t; due.pop_front()) {
      if (!q) f.at(due.front().first);
      Nav x = truth(due.front().second, bg, ba);
      shift = due.front().second > 6 && due.front().second < 8 ? 0.05 : 0;  // the estimator errs for 2 s
      x.T.p += Vec3(shift, 0, 0) + 1e-3 * Vec3(N(g), N(g), N(g));
      CHECK(f.result(due.front().second, x, G));
      if (n++) step = std::max(step, f.step);
    }
    const Follower::Out o = q ? f.imu(*q) : f.at(t);
    if (!o.ok) return;
    ++given;
    const double e = (o.T.p - path(o.t).p).norm();
    if (t > 3.0 && t < 4.4) silent = std::max(silent, e);
    else if (t < 5.9 || t > 9) worst = std::max(worst, e);
    if (have && o.t - last.t < 0.02) brk = std::max(brk, (o.T.p - last.T.p - 0.5 * (o.t - last.t) * (o.v + last.v)).norm());
    late = std::max(late, o.age), last = o, have = true;
  };
  for (const Imu &q : s) {
    if (q.t >= 3 && q.t < 4) {  // silent for a second
      if (int(q.t * 200 + 0.5) % 7 == 0) run(q.t, nullptr);
    } else {
      run(q.t, &q);
    }
  }
  std::printf("pose at IMU rate, states 50 ms late: at most %.1f mm off, %.0f mm around a silent second; largest step taken in %.0f mm, seen as a break %.2f mm\n", 1e3 * worst, 1e3 * silent, 1e3 * step, 1e3 * brk);
  CHECK(given > 2100 && worst < 0.01 && silent < 0.06 && step > 0.045 && step < 0.12 && brk < 1e-3 && late < 0.1);
  CHECK(!f.result(5, truth(5, bg, ba), G) && f.late == 1);  // older than what is known
  CHECK(!f.at(14).ok);                                      // two seconds without a result: lost
}

int main() {
  test_follower();
  std::mt19937 g(1);
  std::normal_distribution<double> N;
  const Vec3 bg(0.01, -0.02, 0.005), ba(0.1, -0.05, 0.2);
  const ImuNoise n;
  {  // the path itself, from clean samples; the ends lie between samples
    const auto s = samples(0, 3, bg, ba, 0, 0, g);
    const Preint q(cut(s, 0.5023, 2.0011), bg, ba, n);
    const Nav a = truth(0.5023, bg, ba), b = truth(2.0011, bg, ba), c = q.forward(a, G);
    CHECK(std::abs(q.dt - 1.4988) < 1e-9 && (c.T.p - b.T.p).norm() < 5e-4 && (c.v - b.v).norm() < 1e-3 && Log(c.T.R.transpose() * b.T.R).norm() < 1e-4);
    CHECK(q.residual(a, c, G).norm() < 1e-12);
    // a wrong bias in the integration is repaired by the first-order terms
    const Preint w(cut(s, 0.5023, 2.0011), bg + Vec3(1e-3, -1e-3, 1e-3), ba + Vec3(0.02, 0.02, -0.02), n);
    CHECK((w.forward(a, G).T.p - c.T.p).norm() < 1e-3 && (w.forward(a, G).v - c.v).norm() < 1e-3);
  }
  {  // derivatives
    const auto s = samples(0, 2, bg, ba, 0, 0, g);
    const Preint q(cut(s, 0.3, 1.1), Vec3::Zero(), Vec3::Zero(), n);
    Vec15 x;
    for (int i = 0; i < 15; ++i) x(i) = 0.02 * N(g);
    const Nav a = truth(0.3, bg, ba).plus(x), b = truth(1.1, bg, ba).plus(-2 * x);
    Mat9x15 Ja, Jb;
    Eigen::Matrix<double, 9, 3> Jg;
    q.residual(a, b, G, &Ja, &Jb, &Jg);
    Mat15 F, Q;
    q.jacobian(a, n, F, Q);
    const double h = 1e-6;
    double e = 0, f = 0;
    for (int i = 0; i < 15; ++i) {
      const Vec15 d = h * Vec15::Unit(i);
      e = std::max(e, ((q.residual(a.plus(d), b, G) - q.residual(a.plus(-d), b, G)) / (2 * h) - Ja.col(i)).norm());
      e = std::max(e, ((q.residual(a, b.plus(d), G) - q.residual(a, b.plus(-d), G)) / (2 * h) - Jb.col(i)).norm());
      const Nav c = q.forward(a, G);
      f = std::max(f, ((q.forward(a.plus(d), G).minus(c) - q.forward(a.plus(-d), G).minus(c)) / (2 * h) - F.col(i)).norm());
    }
    for (int i = 0; i < 3; ++i) e = std::max(e, ((q.residual(a, b, G + h * Vec3::Unit(i)) - q.residual(a, b, G - h * Vec3::Unit(i))) / (2 * h) - Jg.col(i)).norm());
    std::printf("derivatives: residual %.1e, forward %.1e\n", e, f);
    CHECK(e < 1e-5 && f < 1e-5);
  }
  {  // honest? 300 times one second with noise and an uncertain start: the error in units of the predicted covariance
    double sum = 0;
    Mat15 P0 = Mat15::Zero();
    P0.diagonal() << Vec3::Constant(1e-4), Vec3::Constant(1e-4), Vec3::Constant(4e-4), Vec3::Constant(1e-5), Vec3::Constant(1e-3);
    for (int k = 0; k < 300; ++k) {
      Vec15 x;
      for (int i = 0; i < 15; ++i) x(i) = std::sqrt(P0(i, i)) * N(g);
      const Nav a = truth(0.2, bg, ba).plus(x);  // believed
      const auto s = samples(0.2, 1.2, bg, ba, n.gyro, n.acc, g);
      const Preint q(cut(s, 0.2, 1.2), a.bg, a.ba, n);
      Mat15 F, Q;
      q.jacobian(a, n, F, Q);
      const Mat15 P = F * P0 * F.transpose() + Q;
      const Vec15 e = truth(1.2, bg, ba).minus(q.forward(a, G));
      sum += e.dot(P.ldlt().solve(e)) / 15;
    }
    std::printf("NEES per dimension after 1 s blind: %.2f (honest: 1)\n", sum / 300);
    CHECK(sum / 300 > 0.9 && sum / 300 < 1.1);
  }
  std::printf(failures ? "FAILED\n" : "all tests passed\n");
  return failures != 0;
}
