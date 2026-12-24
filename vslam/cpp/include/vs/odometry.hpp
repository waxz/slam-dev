// Stereo odometry with a local map: predict (gyro), align the map's patches in the image, solve the pose, now and then a keyframe.
#pragma once
#include <future>
#include "map.hpp"
namespace vs {
struct Options {
  int max_points = 300;        // aligned per frame
  int cell = 60, per_cell = 3; // new corners: so many per square of this size
  int window = 8;              // keyframes whose poses the bundle adjustment moves
  int old_keyframes = 10;      // older ones near the camera whose points are tried again
  double sigma = 0.6;          // pixels, of an alignment at full size
  float zncc = 0.8f;
  int min_inliers = 12;
  double max_warp = 20;        // a patch is not used where it looks so many times larger or smaller (area)
};
struct FrameResult {
  bool ok = false, keyframe = false;
  int candidates = 0, matched = 0, inliers = 0, old = 0;  // old: inliers from keyframes outside the window
  double rms = 0;
  std::vector<std::array<float, 3>> tracks;
};

class StereoOdometry {
public:
  Map map;
  Options opt;
  Pose T;               // of camera 0 in the world, at the last frame
  Vec3 vel = Vec3::Zero();
  int frame = 0;

  explicit StereoOdometry(const Rig &rig) { map.rig = rig; }

  FrameResult process(const Record &r) {
    FrameResult out;
    const Pyramid im = pyramid(r.im[0]);
    for (const Imu &s : r.imu) imu.push_back(s);
    if (map.kfs.empty()) {
      add_keyframe(r, im, {}, out);
      out.ok = out.keyframe = true;
      return finish(r, out);
    }
    const double dt = r.t - t_last;
    const Pose T0 = T;
    T.R = T.R * turn(t_last, r.t);
    T.p += vel * dt;
    std::vector<Match> m = candidates();
    out.candidates = (int)m.size();
    // coarse: the points of the last frame, from small images to larger ones
    std::vector<Match> c;
    for (const Match &q : m)
      if (map.pts[q.pt].last == frame - 1) c.push_back(q);
    if (c.size() < 40) c = m;
    thin(c, 100);
    for (const int L : {3, 2}) {
      align(im, c, L, L - 1);
      if (count(c) >= opt.min_inliers) solve(c, T, 4.0);
    }
    // fine: all
    thin(m, opt.max_points);
    align(im, m, 1, 0);
    out.matched = count(m);
    out.inliers = solve(m, T, 1.0);
    if (out.inliers < 60) {  // blurred: what the full size does not show, the half size may
      std::vector<Match> w = m;
      align(im, w, 2, 1);
      Pose T2 = T;
      const int n = solve(w, T2, 1.0);
      if (n > 1.3 * out.inliers) m = w, T = T2, out.inliers = n, out.matched = count(m);
    }
    const double step = (T.p - T0.p).norm();
    out.ok = out.inliers >= opt.min_inliers && step < std::max(0.3, 10 * dt);
    if (!out.ok) T.p = T0.p + vel * dt, T.R = T0.R * turn(t_last, r.t);
    double e2 = 0;
    for (Match &q : m) {
      Point &p = map.pts[q.pt];
      if (out.ok && q.in) {
        ++p.hits, p.age = p.last == frame - 1 ? p.age + 1 : 1, p.last = frame, e2 += q.e2;
        out.tracks.push_back({(float)q.u.x(), (float)q.u.y(), (float)p.age});
        out.old += p.kf < (int)map.kfs.size() - opt.window;
      } else if (out.ok) {
        ++p.misses;
        if (p.misses > 20 && p.misses > 3 * p.hits) p.bad = true;
      }
    }
    if (out.inliers) out.rms = std::sqrt(e2 / out.inliers);
    if (out.ok) vel = (T.p - T0.p) / dt;
    else vel *= 0.95;
    if (want_keyframe(out, r.t)) {
      if (!out.ok) m.clear();
      add_keyframe(r, im, m, out);
      out.keyframe = true;
    }
    return finish(r, out);
  }

  // turn of camera 0 between two image times by the gyro: x_a = R x_b
  Mat3 turn(double a, double b) const {
    a += map.rig.t_imu_minus_cam, b += map.rig.t_imu_minus_cam;
    Mat3 R = Mat3::Identity();
    for (size_t i = 0; i + 1 < imu.size(); ++i) {
      const double s = std::max(a, imu[i].t), e = std::min(b, imu[i + 1].t);
      if (e > s) R = R * Exp(0.5 * (imu[i].gyro + imu[i + 1].gyro) * (e - s));
    }
    return map.rig.T0i.R * R * map.rig.T0i.R.transpose();
  }

private:
  struct Match {
    int pt;
    Vec2 u;
    double s = 0;     // pixels; 0: not matched
    double e2 = 0;
    bool in = false;
  };
  std::deque<Imu> imu;
  double t_last = 0;
  int kf_inliers = 0, kf_frame = 0;
  Pose kf_T;

  FrameResult &finish(const Record &r, FrameResult &out) {
    t_last = r.t, ++frame;
    while (imu.size() > 2 && imu[1].t < r.t + map.rig.t_imu_minus_cam) imu.pop_front();
    return out;
  }
  static int count(const std::vector<Match> &m) { return (int)std::count_if(m.begin(), m.end(), [](const Match &q) { return q.s > 0; }); }

  // Every point of the last keyframes, and of older ones near here that look the same way, if it should be in the image.
  std::vector<Match> candidates() {
    const int K = (int)map.kfs.size();
    std::vector<int> ks;
    for (int k = std::max(0, K - opt.window); k < K; ++k) ks.push_back(k);
    std::vector<std::pair<double, int>> far;
    for (int k = 0; k < K - opt.window; ++k) {
      const Pose &A = map.kfs[k].T;
      const double d = (A.p - T.p).norm(), c = A.R.col(2).dot(T.R.col(2));
      if (d < 8 && c > 0.6) far.emplace_back(d + 5 * (1 - c), k);
    }
    std::sort(far.begin(), far.end());
    for (size_t i = 0; i < far.size() && (int)i < opt.old_keyframes; ++i) ks.push_back(far[i].second);
    std::vector<Match> fresh, other;
    stamp.resize(map.pts.size(), -1);
    for (int k : ks)
      for (const Obs &o : map.kfs[k].obs) {
        if (o.pt < 0 || stamp[o.pt] == frame) continue;
        stamp[o.pt] = frame;
        const Point &p = map.pts[o.pt];
        if (p.bad) continue;
        const Vec3 q = map.at(p, T);
        if (q.z() < 0.15 * q.norm()) continue;
        const Vec2 u = map.rig.cam[0].project(q);
        if (!map.rig.cam[0].inside(u, 12)) continue;
        (p.last >= frame - 2 ? fresh : other).push_back({o.pt, u});
      }
    fresh.insert(fresh.end(), other.begin(), other.end());
    return fresh;
  }
  std::vector<int> stamp;

  // At most n, spread over the image; earlier ones first.
  void thin(std::vector<Match> &m, int n) const {
    if ((int)m.size() <= n) return;
    const int nx = 9, ny = 7;
    std::vector<std::vector<int>> cell(nx * ny);
    for (int i = 0; i < (int)m.size(); ++i) {
      const int x = std::min(nx - 1, std::max(0, (int)(m[i].u.x() * nx / map.rig.cam[0].w))), y = std::min(ny - 1, std::max(0, (int)(m[i].u.y() * ny / map.rig.cam[0].h)));
      cell[y * nx + x].push_back(i);
    }
    std::vector<int> keep;
    for (size_t round = 0; (int)keep.size() < n; ++round) {
      bool any = false;
      for (auto &c : cell)
        if (round < c.size() && (int)keep.size() < n) keep.push_back(c[round]), any = true;
      if (!any) break;
    }
    std::sort(keep.begin(), keep.end());
    std::vector<Match> q;
    for (int i : keep) q.push_back(m[i]);
    m.swap(q);
  }

  // Pixels of the point's keyframe per pixel of a camera at Tc (level 0): the plane through the point that faces its keyframe.
  bool warp(const Point &p, const Pose &Tc, Mat2 &A, int cam = 0) const {
    const Keyframe &K = map.kfs[p.kf];
    const Camera &c0 = map.rig.cam[0], &c1 = map.rig.cam[cam];
    Mat2 B;
    const double d = 4;
    Vec2 uc;
    for (int i = -1; i < 2; ++i) {
      const Vec2 u = p.u + (i < 0 ? Vec2(0, 0) : Vec2(d * Vec2::Unit(i)));
      const Vec3 ray = c0.ray(u);
      Vec3 q = Tc.R.transpose() * (K.T.R * (ray / ray.dot(p.ray)) + p.rho * (K.T.p - Tc.p));
      if (cam) q = map.right(q, p.rho);
      if (q.z() <= 0) return false;
      const Vec2 v = c1.project(q);
      if (i < 0) uc = v;
      else B.col(i) = (v - uc) / d;
    }
    const double det = B.determinant();
    if (!(std::abs(det) > 1 / opt.max_warp && std::abs(det) < opt.max_warp)) return false;
    A = B.inverse();
    return true;
  }

  // Aligns every match from level L down to level `last`; the start is the prediction by the pose.
  void align(const Pyramid &im, std::vector<Match> &m, int L, int last) const {
    for (Match &q : m) {
      const Point &p = map.pts[q.pt];
      q.s = 0, q.in = false;
      const Vec3 x = map.at(p, T);
      if (x.z() < 0.1 * x.norm()) continue;
      Vec2 u = map.rig.cam[0].project(x);
      Mat2 A;
      if (!map.rig.cam[0].inside(u, 6) || !warp(p, T, A)) continue;
      const Vec2 u0 = u;
      for (int l = L; l >= last; --l) {
        Patch t;
        t.cut(map.kfs[p.kf].im, p.u, A, l);
        if (!t.ok) continue;
        Vec2 v = u;
        const float z = t.align(im[l], l, v);
        if (z < opt.zncc) {
          if (l == last) q.s = 0;
          continue;
        }
        u = v, q.u = v, q.s = opt.sigma * (1 << l);
      }
      if (q.s > 0 && (u - u0).norm() > 6.0 * (1 << L)) q.s = 0;
    }
  }

  // The pose from the matches: robust Gauss-Newton; a point whose distance is uncertain counts less along the line on which it would move.
  int solve(std::vector<Match> &m, Pose &P, double loose) const {
    const Camera &cam = map.rig.cam[0];
    int n = 0;
    for (int round = 0; round < 3; ++round) {
      for (int it = 0; it < 8; ++it) {
        Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Identity() * 1e-6;
        Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
        for (Match &q : m) {
          if (q.s <= 0 || (round && !q.in)) continue;
          const Point &p = map.pts[q.pt];
          Mat23 J;
          Vec2 e;
          Mat2 W;
          residual(p, q, P, cam, J, e, W, loose);
          const double c = std::sqrt(e.dot(W * e)), w = c < 1.5 ? 1 : 1.5 / c;
          Eigen::Matrix<double, 2, 6> D;
          D << J * hat(map.at(p, P)), -p.rho * J * P.R.transpose();
          H += w * D.transpose() * W * D, g += w * D.transpose() * W * e;
        }
        const Eigen::Matrix<double, 6, 1> x = -H.ldlt().solve(g);
        if (!x.allFinite()) return 0;
        P.R = orthonormal(P.R * Exp(x.head<3>())), P.p += x.tail<3>();
        if (x.norm() < 1e-6) break;
      }
      n = 0;
      for (Match &q : m) {
        if (q.s <= 0) continue;
        const Point &p = map.pts[q.pt];
        Mat23 J;
        Vec2 e;
        Mat2 W;
        residual(p, q, P, cam, J, e, W, loose);
        q.e2 = e.dot(W * e), q.in = q.e2 < 9.21 && map.at(p, P).z() > 0, n += q.in;
      }
      if (n < 6) return n;
    }
    return n;
  }
  void residual(const Point &p, const Match &q, const Pose &P, const Camera &cam, Mat23 &J, Vec2 &e, Mat2 &W, double loose) const {
    e = cam.project(map.at(p, P), &J) - q.u;
    const Vec2 a = J * (P.R.transpose() * (map.kfs[p.kf].T.p - P.p));  // how the pixel moves with the inverse distance
    const double s = q.s * loose;
    W = (Mat2::Identity() * s * s + p.var * a * a.transpose()).inverse();
  }

  bool want_keyframe(const FrameResult &out, double) const {
    if (!out.ok || out.inliers < 80) return true;
    if (frame - kf_frame < 3) return false;
    const Pose D = kf_T.inverse() * T;
    const double angle = Eigen::AngleAxisd(D.R).angle();
    return out.inliers < 0.6 * kf_inliers || angle > 0.35 || D.p.norm() > 0.6;
  }

  // Finds a corner of the left image (this keyframe) in the right one. guess: its inverse distance, or < 0: search from the horizon to 0.2 m.
  // Returns the inverse distance, or < 0.
  double stereo(const Keyframe &K, const Pyramid &right, const Vec2 &u, const Vec3 &ray, double guess, Vec2 &ur, double &var) const {
    const Camera &c1 = map.rig.cam[1];
    Mat2 A;  // the warp by the pair's own rotation: the inverse distance hardly matters
    {
      Mat2 B;
      const Vec2 v0 = c1.project(map.rig.T10.R * ray);
      for (int i = 0; i < 2; ++i) B.col(i) = (c1.project(map.rig.T10.R * beside(u, i)) - v0) / 4;
      if (std::abs(B.determinant()) < 0.1) return -1;
      A = B.inverse();
    }
    Patch p[3];
    std::vector<std::pair<float, double>> start;  // correlation, inverse distance
    int top = 1;
    if (guess >= 0) {
      start.emplace_back(1, guess);
    } else {
      top = 2;
      p[2].cut(K.im, u, A, 2);
      if (!p[2].norm) return -1;
      const double step = 4 / (c1.fx * map.rig.T10.p.norm());  // a pixel at this level
      std::vector<float> z;
      for (double r = 0; r < 5; r += step) {
        const Vec3 q = map.right(ray, r);
        z.push_back(q.z() <= 0.1 * q.norm() ? -2 : p[2].score(right[2], 2, c1.project(q)));
      }
      for (size_t i = 0; i < z.size(); ++i)
        if (z[i] > 0.5 && (i == 0 || z[i] >= z[i - 1]) && (i + 1 == z.size() || z[i] > z[i + 1])) start.emplace_back(z[i], std::max(1e-3, i * step));
      std::sort(start.begin(), start.end(), [](auto &a, auto &b) { return a.first > b.first; });
      if (start.size() > 3) start.resize(3);
    }
    for (int l = 0; l < 2; ++l) p[l].cut(K.im, u, A, l);
    if (!p[0].ok) return -1;
    double best = opt.zncc + 0.05, rho = -1;
    for (auto &[z0, r0] : start) {
      const Vec3 q0 = map.right(ray, r0);
      if (q0.z() <= 0.1 * q0.norm()) continue;
      Vec2 v = c1.project(q0);
      float z = -2;
      for (int l = top; l >= 0; --l) {
        if (!p[l].ok) continue;
        Vec2 w = v;
        const float zz = p[l].align(right[l], l, w);
        if (zz > (l ? 0.6f : opt.zncc)) v = w, z = zz;
        else if (l == 0) z = -2;
      }
      if (z < best) continue;
      // the inverse distance that brings it nearest; what is left is the distance from the epipolar line
      double r = r0;
      Vec2 e, a;
      for (int it = 0; it < 10; ++it) {
        Mat23 J;
        e = c1.project(map.right(ray, r), &J) - v, a = J * map.rig.T10.p;
        const double d = a.dot(e) / a.squaredNorm();
        r = std::max(1e-4, r - d);
        if (std::abs(d) < 1e-7) break;
      }
      e = c1.project(map.right(ray, r)) - v;
      if (e.norm() > 1.0) continue;
      best = z, rho = r, ur = v, var = opt.sigma * opt.sigma / a.squaredNorm();
    }
    return rho;
  }
  Vec3 beside(const Vec2 &u, int i) const { return map.rig.cam[0].ray(u + 4 * Vec2::Unit(i)); }

  void add_keyframe(const Record &r, const Pyramid &im, const std::vector<Match> &m, FrameResult &out) {
    cv::Mat score;  // where corners are; meanwhile the points followed so far are found in the right image
    std::future<void> corners = std::async(std::launch::async, [&] { cv::cornerMinEigenVal(im[0], score, 5, 3); });
    const Pyramid right = pyramid(r.im[1]);
    map.kfs.emplace_back();
    Keyframe &K = map.kfs.back();
    K.id = (int)map.kfs.size() - 1, K.t = r.t, K.T = T, K.im = im;
    const Camera &c0 = map.rig.cam[0];
    const int nx = c0.w / opt.cell, ny = c0.h / opt.cell;
    cv::Mat taken(c0.h, c0.w, CV_8U, cv::Scalar(0));
    std::vector<int> have(nx * ny, 0);
    auto cell = [&](const Vec2 &u) { return std::min(ny - 1, (int)(u.y() * ny / c0.h)) * nx + std::min(nx - 1, (int)(u.x() * nx / c0.w)); };
    auto add = [&](int id, const Vec2 &u, double s) -> Obs & {
      Obs o;
      o.pt = id, o.u = u, o.s = s;
      map.pts[id].seen.emplace_back(K.id, (int)K.obs.size());
      K.obs.push_back(o);
      ++have[cell(u)];
      cv::circle(taken, cv::Point((int)u.x(), (int)u.y()), 10, cv::Scalar(1), -1);
      return K.obs.back();
    };
    for (const Match &q : m) {
      if (!q.in) continue;
      Obs &o = add(q.pt, q.u, q.s);
      const double rho = map.pts[q.pt].rho / map.at(map.pts[q.pt], T).norm();  // seen from here
      double var;
      Vec2 ur;
      if (stereo(K, right, q.u, c0.ray(q.u), rho, ur, var) > 0) o.stereo = true, o.ur = ur;
    }
    // new corners where there are few
    corners.get();
    double top;
    cv::minMaxLoc(score, nullptr, &top);
    const double low = std::max(1e-4, 0.002 * top);
    for (int y = 0; y < ny; ++y)
      for (int x = 0; x < nx; ++x) {
        int &h = have[y * nx + x];
        const cv::Rect box(x * c0.w / nx, y * c0.h / ny, c0.w / nx, c0.h / ny);
        for (int tries = 0; h < opt.per_cell && tries < 2 * opt.per_cell; ++tries) {
          cv::Mat s = score(box).clone();
          s.setTo(0, taken(box));
          double v;
          cv::Point at;
          cv::minMaxLoc(s, nullptr, &v, nullptr, &at);
          if (v < low) break;
          const Vec2 u(box.x + at.x, box.y + at.y);
          cv::circle(taken, cv::Point((int)u.x(), (int)u.y()), 10, cv::Scalar(1), -1);
          if (!c0.inside(u, 14)) continue;
          const Vec3 ray = c0.ray(u);
          double var;
          Vec2 ur;
          const double rho = stereo(K, right, u, ray, -1, ur, var);
          if (rho < 0) continue;
          Point p;
          p.id = (int)map.pts.size(), p.kf = K.id, p.u = u, p.ray = ray, p.rho = rho, p.var = var, p.last = frame;
          map.pts.push_back(p);
          Obs &o = add(p.id, u, opt.sigma);
          o.stereo = true, o.ur = ur;
          out.tracks.push_back({(float)u.x(), (float)u.y(), 0});
        }
      }
    if (map.kfs.size() > 1) map.adjust(opt.window);
    T = map.kfs.back().T;
    kf_T = T, kf_frame = frame;
    kf_inliers = (int)K.obs.size();
  }
};
}  // namespace vs
