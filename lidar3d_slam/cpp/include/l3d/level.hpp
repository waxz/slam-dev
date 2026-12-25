#pragma once
// A level path. Scan matching holds the attitude against the map it has built itself; where the map grows into new places, its "down" drifts
// by a few tenths of a degree. The accelerometer sees that, too noisily to correct a pose at once: so the past is levelled, some seconds late.
// State, linear: place and velocity of the IMU, gravity as a vector in the map, accelerometer bias; the lidar poses are the measurements
// (their turn is taken as it is). Kalman filter, then a smoother over `lag` seconds: gravity at a pose is estimated from everything up to
// `lag` later. Every step of the path is then turned upright by it. docs/cases/gap_math_hard.md, cookbook chapter 27.
#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include "types.hpp"

namespace l3d {
struct LevelOptions {
  double place = 0.005;   // m: a lidar pose against its neighbours
  double acc = 0.02;      // m/s2 per sqrt(Hz): the accelerometer, vibration included
  double down = 0.0015;   // m/s2 per sqrt(s): how fast the map's gravity may turn (0.009 degrees per sqrt(s))
  double bias = 1e-3;     // m/s2 per sqrt(s)
  double lag = 20;        // s of later data used for a pose; 0: all
};

class Leveler {
  typedef Eigen::Matrix<double, 12, 12> M12;
  typedef Eigen::Matrix<double, 12, 1> V12;
  static constexpr double G = 9.807;

public:
  LevelOptions opt;
  Mat4 T_imu_lidar = Mat4::Identity();
  std::vector<ImuSample> imu; // in order of time, on the lidar's clock
  std::vector<Vec3> gravity;  // result: per pose, in the map
  Vec3 bias = Vec3::Zero();   // result: at the end
  double nis = 0;             // mean squared innovation per dimension: about 1 when the noise is as assumed

  explicit Leveler(const LevelOptions &o = {}) : opt(o) {}

  // t: the moment each pose T (lidar in the map) belongs to. Returns the levelled poses; the first stays where it is. Unchanged when the IMU
  // does not cover the path.
  std::vector<Mat4> run(const std::vector<double> &t, const std::vector<Mat4> &T) {
    gravity.clear();
    // recordings start anywhere: the IMU may begin a little after the lidar. Those first poses share the gravity of the first one it covers.
    size_t late = 0;
    while (late < t.size() && (imu.empty() || imu.front().t > t[late] + 0.005))
      ++late;
    if (late > 0 && late < t.size() && t[late] - t[0] < 2) {
      Leveler rest(*this);
      const auto L = rest.run({t.begin() + late, t.end()}, {T.begin() + late, T.end()});
      if (rest.gravity.empty())
        return T;
      std::vector<Mat4> all(T);
      const Mat4 C = L[0] * inv(T[late]);
      for (size_t k = 0; k < T.size(); ++k)
        all[k] = k < late ? Mat4(C * T[k]) : L[k - late];
      gravity.assign(late, rest.gravity[0]);
      gravity.insert(gravity.end(), rest.gravity.begin(), rest.gravity.end());
      bias = rest.bias, nis = rest.nis;
      return all;
    }
    const int n = (int)T.size();
    if (n < 30 || imu.size() < 100 || late > 0 || imu.back().t < t[n - 1] - 0.5)
      return T;
    const Mat4 Tli = inv(T_imu_lidar);
    std::vector<Mat4> B(n);
    for (int i = 0; i < n; ++i)
      B[i] = T[i] * Tli;
    std::vector<Step> s(n - 1);
    size_t at = 0;
    for (int k = 0; k + 1 < n; ++k)
      s[k] = between(t[k], t[k + 1], B[k], B[k + 1], at);
    // start: a parabola through the first second; what the accelerometer shows beyond its curvature is gravity
    Eigen::Matrix<double, 11, 3> A, Y;
    Vec3 f = Vec3::Zero();
    double span = 0;
    for (int i = 0; i <= 10; ++i) {
      const double x = t[i] - t[0];
      A.row(i) << 1, x, 0.5 * x * x;
      Y.row(i) = trans(B[i]).transpose();
      if (i < 10)
        f += s[i].dv, span += s[i].dt;
    }
    const Mat3 q = A.colPivHouseholderQr().solve(Y);
    V12 x = V12::Zero();
    x.head<3>() = trans(B[0]), x.segment<3>(3) = q.row(1).transpose();
    x.segment<3>(6) = (q.row(2).transpose() - f / span).normalized() * G;
    M12 P = M12::Zero();
    auto var = [&](int i, double v) { P.block<3, 3>(i, i).diagonal().setConstant(v * v); };
    var(0, opt.place), var(3, 0.3), var(6, 0.05 * G), var(9, 0.3);
    std::vector<V12> X(n), Xm(n);
    std::vector<M12> J(n);
    X[0] = x;
    nis = 0;
    const Mat3 I = Mat3::Identity();
    for (int k = 0; k + 1 < n; ++k) {
      const Step &e = s[k];
      const double d = e.dt;
      M12 F = M12::Identity(), Q = M12::Zero();
      F.block<3, 3>(0, 3) = d * I, F.block<3, 3>(0, 6) = 0.5 * d * d * I, F.block<3, 3>(0, 9) = -e.Bp;
      F.block<3, 3>(3, 6) = d * I, F.block<3, 3>(3, 9) = -e.Bv;
      const double a2 = opt.acc * opt.acc;
      Q.block<3, 3>(0, 0) = a2 * d * d * d / 3 * I, Q.block<3, 3>(3, 3) = a2 * d * I;
      Q.block<3, 3>(0, 3) = Q.block<3, 3>(3, 0) = a2 * d * d / 2 * I;
      Q.block<3, 3>(6, 6) = opt.down * opt.down * d * I, Q.block<3, 3>(9, 9) = opt.bias * opt.bias * d * I;
      x = F * x, x.head<3>() += e.dp, x.segment<3>(3) += e.dv;
      const M12 Pm = F * P * F.transpose() + Q;
      J[k] = P * F.transpose() * Pm.ldlt().solve(M12::Identity());
      Xm[k + 1] = x;
      // the lidar's place, and the known strength of gravity
      const Vec3 u = x.segment<3>(6).normalized();
      Eigen::Matrix<double, 4, 12> H = Eigen::Matrix<double, 4, 12>::Zero();
      H.block<3, 3>(0, 0) = I, H.block<1, 3>(3, 6) = u.transpose();
      Eigen::Vector4d r;
      r << trans(B[k + 1]) - x.head<3>(), G - x.segment<3>(6).norm();
      Eigen::Matrix4d R = Eigen::Matrix4d::Zero();
      R.diagonal() << Vec3::Constant(opt.place * opt.place), 0.003 * 0.003;
      const Mat3 S = Pm.block<3, 3>(0, 0) + R.block<3, 3>(0, 0);
      const double m = r.head<3>().dot(S.ldlt().solve(r.head<3>()));
      nis += m / 3 / (n - 1);
      if (m > 16) // a pose that does not fit counts less
        R.block<3, 3>(0, 0) *= m / 16;
      const Eigen::Matrix<double, 12, 4> K = Pm * H.transpose() * (H * Pm * H.transpose() + R).inverse();
      x += K * r;
      P = (M12::Identity() - K * H) * Pm;
      P = 0.5 * (P + P.transpose()).eval();
      X[k + 1] = x;
    }
    bias = x.tail<3>();
    gravity.resize(n);
    smooth(t, X, Xm, J);
    std::vector<Mat4> L = T;
    for (int k = 0; k < n; ++k) {
      const Mat3 C = Eigen::Quaterniond::FromTwoVectors(-gravity[k], Vec3::UnitZ()).toRotationMatrix();
      L[k].topLeftCorner<3, 3>() = C * rot(T[k]);
      if (k + 1 < n)
        L[k + 1].topRightCorner<3, 1>() = trans(L[k]) + C * (trans(T[k + 1]) - trans(T[k]));
    }
    return L;
  }

private:
  struct Step { // the accelerometer between two poses, in the map: velocity, way, and their derivatives by the bias
    double dt = 0;
    Vec3 dv = Vec3::Zero(), dp = Vec3::Zero();
    Mat3 Bv = Mat3::Zero(), Bp = Mat3::Zero();
  };
  Step between(double a, double b, const Mat4 &Ba, const Mat4 &Bb, size_t &at) const {
    while (at + 1 < imu.size() && imu[at].t <= a)
      ++at;
    std::vector<ImuSample> s{imu[at]}; // held at the ends
    s[0].t = a;
    size_t i = at;
    for (; i < imu.size() && imu[i].t < b; ++i)
      s.push_back(imu[i]);
    s.push_back(imu[std::min(i, imu.size() - 1)]);
    s.back().t = b;
    // turns by the gyro, bent so that they end where the lidar's do
    std::vector<Mat3> R{Mat3::Identity()};
    for (size_t k = 0; k + 1 < s.size(); ++k)
      R.push_back(R.back() * expSO3(0.5 * (s[k].gyro + s[k + 1].gyro) * (s[k + 1].t - s[k].t)));
    const Vec3 e = logSO3(R.back().transpose() * rot(Ba).transpose() * rot(Bb));
    for (size_t k = 0; k < s.size(); ++k)
      R[k] = rot(Ba) * R[k] * expSO3((s[k].t - a) / (b - a) * e);
    Step o;
    o.dt = b - a;
    for (size_t k = 0; k + 1 < s.size(); ++k) {
      const double h = s[k + 1].t - s[k].t;
      const Vec3 f = 0.5 * (R[k] * s[k].acc + R[k + 1] * s[k + 1].acc);
      const Mat3 Q = 0.5 * (R[k] + R[k + 1]);
      o.dp += o.dv * h + 0.5 * h * h * f, o.Bp += o.Bv * h + 0.5 * h * h * Q;
      o.dv += h * f, o.Bv += h * Q;
    }
    return o;
  }
  // Rauch-Tung-Striebel, backwards from `lag` after a pose (in blocks of a quarter of it) or from the end.
  void smooth(const std::vector<double> &t, const std::vector<V12> &X, const std::vector<V12> &Xm, const std::vector<M12> &J) {
    const int n = (int)X.size();
    int done = 0; // poses before it are final
    for (int e = 0; done < n;) {
      const double until = opt.lag > 0 ? t[done] + 1.25 * opt.lag : 1e300;
      while (e + 1 < n && t[e + 1] <= until)
        ++e;
      const int last = e + 1 >= n ? n - 1 : (int)(std::upper_bound(t.begin(), t.end(), t[e] - opt.lag) - t.begin());
      V12 y = X[e];
      if (e <= last)
        gravity[e] = y.segment<3>(6);
      for (int i = e - 1; i >= done; --i) {
        y = X[i] + J[i] * (y - Xm[i + 1]);
        if (i <= last)
          gravity[i] = y.segment<3>(6);
      }
      done = std::max(done, last) + 1;
    }
  }
};

// The IMU samples of a camera recording (slam-dev vslam/README.md, CAM1); its images are skipped.
inline std::vector<ImuSample> load_cam_imu(const std::string &path) {
  std::ifstream f(path, std::ios::binary);
  char m[8] = {0};
  f.read(m, 8);
  if (std::string(m, 4) != "CAM1")
    throw std::runtime_error(path + ": not a CAM1 recording");
  struct {
    uint8_t kind, cam;
    uint16_t zero;
    uint32_t size;
    double t;
  } h;
  std::vector<ImuSample> o;
  while (f.read((char *)&h, 16)) {
    double q[6];
    if (h.kind == 2 && h.size == 48 && f.read((char *)q, 48))
      o.push_back({h.t, Vec3(q[0], q[1], q[2]), Vec3(q[3], q[4], q[5])});
    else
      f.seekg(h.size, std::ios::cur);
  }
  return o;
}
// Numbers after "key": in a JSON file (a number or a flat list): enough for vslam's NAME.json.
inline std::vector<double> json_numbers(const std::string &path, const std::string &key, size_t n) {
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  std::string s = ss.str();
  size_t i = s.find('"' + key + '"');
  if (i == std::string::npos)
    throw std::runtime_error(path + ": no " + key);
  i = s.find(':', i) + 1;
  std::vector<double> v;
  while (v.size() < n && i < s.size()) {
    if (std::string(" \t\r\n[,").find(s[i]) != std::string::npos) {
      ++i;
      continue;
    }
    size_t used = 0;
    try {
      v.push_back(std::stod(s.substr(i, 40), &used));
    } catch (const std::exception &) {
      break;
    }
    i += used;
  }
  if (v.size() != n)
    throw std::runtime_error(path + ": " + key + " needs " + std::to_string(n) + " numbers");
  return v;
}
} // namespace l3d
