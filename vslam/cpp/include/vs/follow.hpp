// The pose for a controller: at every IMU sample, never waiting for an image. The estimator's results come late; each is put at its own time and the
// samples after it are applied again. What that moves is not shown as a step, it fades out. Theory: cookbook chapter 33.
// One thread gives samples, another results; all calls take microseconds.
#pragma once
#include <mutex>
#include "imu.hpp"
namespace vs {
class Follower {
public:
  struct Out {
    double t = 0;             // IMU clock
    Pose T;                   // IMU in the odometry's frame
    Vec3 v = Vec3::Zero(), w = Vec3::Zero();  // velocity in that frame; turn rate of the body
    double age = 1e9;         // s since the time of the last result: without images since then
    bool ok = false;          // a state has come, and is not too old
  };
  double fade = 0.1;          // s, time constant of the fading (critically damped: place and speed go on without a break); 0: steps are shown at once
  double keep = 3;            // s of samples: a result older than that is not taken
  double max_age = 1;         // s without a result until the pose is called lost
  double gap = 0.03;          // s without samples: go on straight, at the last speed
  double step = 0, turn = 0;  // of the last result: how far it moved the state, m and rad
  long late = 0;              // results that were too old

  Out imu(const Imu &s) {
    std::lock_guard<std::mutex> l(m);
    if (!q.empty() && s.t <= q.back().t) return out();
    const bool first = q.empty();
    q.push_back(s);
    while (q.size() > 2 && q[1].t < s.t - keep) q.pop_front();
    if (first) now = s.t;
    if (s.t > now) go(s.t);
    return out();
  }
  // The pose at time t when no sample comes (a silent IMU).
  Out at(double t) {
    std::lock_guard<std::mutex> l(m);
    if (!q.empty() && t > now) go(t);
    return out();
  }
  // The estimator's state at time t (IMU clock), in the odometry's frame, with gravity there.
  bool result(double t, const Nav &r, const Vec3 &gravity) {
    std::lock_guard<std::mutex> l(m);
    if (q.empty() || t < q.front().t || t < t_result || t > now) return ++late, false;
    Nav y = r;
    advance(y, t, now, gravity);
    step = turn = 0;
    if (ready) {
      const Out o = out();  // what has been given out must go on from there
      step = (y.T.p - x.T.p).norm(), turn = Log(x.T.R.transpose() * y.T.R).norm();
      if (fade > 0) dp = o.T.p - y.T.p, vp = o.v - y.v, dr = Log(y.T.R.transpose() * o.T.R);  // vr goes on
    }
    x = y, g = gravity, t_result = t, ready = true;
    return true;
  }

private:
  std::mutex m;
  std::deque<Imu> q;
  double now = 0;             // time of x
  Nav x;
  Vec3 g = Vec3::Zero(), dp = Vec3::Zero(), dr = Vec3::Zero(), vp = Vec3::Zero(), vr = Vec3::Zero();  // what is given out minus the state, and its speed
  double t_result = -1e300;
  bool ready = false;

  void go(double t) {
    if (ready) advance(x, now, t, g), calm(t - now);
    now = t;
  }
  // From a to b with the samples there; over a gap, and past the last sample, straight on.
  void advance(Nav &y, double a, double b, const Vec3 &grav) const {
    auto j = std::upper_bound(q.begin(), q.end(), a, [](double t, const Imu &s) { return t < s.t; });
    while (a < b) {
      const Imu *l = j == q.begin() ? nullptr : &*(j - 1), *r = j == q.end() ? nullptr : &*j;
      const double e = r ? std::min(b, r->t) : b, h = e - a;
      if (l && r && r->t - l->t <= gap) {  // as Preint, one step
        const double k = 1 / (r->t - l->t), u = (a - l->t) * k, v = (e - l->t) * k;
        const Vec3 w0 = (1 - u) * l->gyro + u * r->gyro, w1 = (1 - v) * l->gyro + v * r->gyro, a0 = (1 - u) * l->acc + u * r->acc, a1 = (1 - v) * l->acc + v * r->acc;
        const Mat3 R1 = y.T.R * Exp((0.5 * (w0 + w1) - y.bg) * h);
        const Vec3 f = 0.5 * (y.T.R * (a0 - y.ba) + R1 * (a1 - y.ba)) + grav;
        y.T.p += h * y.v + 0.5 * h * h * f, y.v += h * f, y.T.R = orthonormal(R1);
      } else {
        y.T.p += h * y.v;
        if (l && a - l->t < gap) y.T.R = orthonormal(y.T.R * Exp((l->gyro - y.bg) * std::min(h, gap)));  // the turn stops soon
      }
      a = e;
      if (r && r->t <= e) ++j;
    }
  }
  void calm(double h) {  // d'' = -2 d' / fade - d / fade^2, exactly
    if (!(fade > 0)) return;
    const double e = std::exp(-h / fade);
    for (auto [d, v] : {std::pair<Vec3 *, Vec3 *>(&dp, &vp), std::pair<Vec3 *, Vec3 *>(&dr, &vr)}) {
      const Vec3 c = *v + *d / fade;
      *d = e * (*d + h * c), *v = e * (*v - h / fade * c);
    }
  }
  Out out() const {
    Out o;
    o.t = now;
    if (q.empty() || !ready) return o;
    if (now - q.back().t < gap) o.w = q.back().gyro - x.bg;
    o.T = Pose(orthonormal(x.T.R * Exp(dr)), x.T.p + dp), o.v = x.v + vp;
    o.age = now - t_result, o.ok = o.age < max_age;
    return o;
  }
};
}  // namespace vs
