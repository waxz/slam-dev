// Stereo odometry with a local map: predict (gyro), align the map's patches in the image, solve the pose, now and then a keyframe.
#pragma once
#include <chrono>
#include <future>
#include <memory>
#include <opencv2/calib3d.hpp>
#include <thread>
#include "graph.hpp"
#include "map.hpp"
#include "place.hpp"
namespace vs {
struct Options {
  int max_points = 300;        // aligned per frame
  int cell = 60, per_cell = 3; // new corners: so many per square of this size
  double corner = 1e-4;        // weakest corner taken (smaller eigenvalue, OpenCV's scale)
  int window = 8;              // keyframes whose poses the bundle adjustment moves
  int iterations = 6;          // of that adjustment
  int old_keyframes = 30;      // older ones near the camera whose points are tried again
  double sigma = 0.6;          // pixels, of an alignment at full size
  float zncc = 0.8f;
  int min_inliers = 12;
  bool slant = true;           // patches lie on the surface their neighbours show; false: they face the camera
  bool imu = true;             // the inertial state; false: gyro for the prediction only
  double blind = 0.3;          // m: without points the pose counts as known until its place is this uncertain
  double start = 1.0;          // s of vision before the inertial state starts
  bool loops = true;           // recognise old places and correct the map
  bool global = true;          // after loops, adjust the whole map in the background
  int most = 3;                // a keyframe that has so many older ones around it, looking the same way, is retired; 0: all are kept
  int roomy = 150;             // while fewer keyframes than this are active, none is retired. Not more: two layers of one place pull at each other (docs/cases/bounded_memory.md)
  int rest = 0;                // so many keyframes long one is left alone after its time in the window
  double near_p = 1, near_r = 0.45;  // m, rad: "around it"
  double loop_gap = 10;        // s: younger keyframes are not an old place
  int loop_votes = 12;         // corners that look alike, to try a place
  int loop_inliers = 40;       // old patches that must fit in the new image, to believe it
  bool live = false;           // work of the background is taken when it is ready, not waited for: never late, not repeatable
  double budget = 0.1;         // s, live: an image that becomes a keyframe should take no longer; else less is adjusted (Ladder)
  double search_pause = 0;     // s, live, for tests: the search for old places takes so much longer
  double kf_pause = 0.4;       // s between keyframes when points are few
  int odom_ref = 1;            // the odometry's frame hangs on the keyframe so many before the newest: what moves that one is a correction of the map
  double odom_level = 10;      // s: so slowly the odometry's frame follows the estimate of gravity
  double odom_jump = 0.1;      // m: an image that moves the place by more is a correction, not a motion (in health: 0.03 at most)
  double max_warp = 20;        // a patch is not used where it looks so many times larger or smaller (area)
};
struct FrameResult {
  bool ok = false, keyframe = false, blind = false;  // blind: known by the IMU alone
  int candidates = 0, matched = 0, inliers = 0, old = 0;  // old: inliers from keyframes outside the window
  double rms = 0;
  bool frozen = false;    // the same image as before
  bool loop = false;      // an old place was recognised and the map corrected
  std::vector<std::array<float, 3>> tracks;
};

class StereoOdometry {
public:
  Map map;
  Options opt;
  int eye = 0;          // the camera in use: 0, or 1 while camera 0 is blind
  Pose T;               // of that camera in the world, at the last frame
  const Camera &lens() const { return map.rig.cam[eye]; }
  Pose body() const { return T * map.from_imu(eye); }  // of the IMU
  Pose map_odom;        // all corrections of the map so far: map <- odometry. T, nav and body() are in the map
  Vec3 vel = Vec3::Zero();
  Nav nav;              // with an IMU: the inertial state, and its covariance
  Mat15 P = Mat15::Identity();
  // The same in the odometry's frame, which no correction of the map moves: for a controller.
  Pose odom_body() const { return map_odom.inverse() * body(); }
  Nav odom_nav() const {
    const Pose F = map_odom.inverse();
    Nav n = nav;
    n.T = F * nav.T, n.v = F.R * nav.v;
    return n;
  }
  Vec3 odom_gravity() const { return map_odom.R.transpose() * map.gravity(); }  // near down0
  int frame = 0;
  struct Loop { int old, now, alike, inliers; double t, moved, turned, seconds_apart; };
  std::vector<Loop> loops;
  int tried = 0, refused = 0;
  // Live, on a computer that is too slow: what is given up, in the order of what it costs in accuracy for the time it saves (measured: docs/cases/falling_behind.md).
  // 0: nothing; 1: 15 instead of 40 older keyframes in the window adjustment; 2: a window of 5 instead of 8 as well, and 3 iterations.
  // Never the points that are followed: half of them cost three times the error.
  struct Ladder {
    int level = 0, since = 0;
    double mean = 0;          // s per keyframe, of about the last five
    size_t at[3] = {0, 0, 0}; // keyframes made at each level
    void keyframe(double s, double budget) {
      ++at[level], ++since;
      mean = mean > 0 ? 0.8 * mean + 0.2 * s : s;
      if (since < 5) return;
      if (mean > budget && level < 2) ++level, since = 0;
      else if (mean < 0.5 * budget && level > 0) --level, since = 0;
    }
  } ladder;
  int stubborn = 0;            // loops that the graph took only at the second try
  int put_off = 0;             // live: how often the result of the whole-map adjustment was not ready when it was due
  struct Seen { double t; int kf; Pose rel; bool ok; };
  std::vector<Seen> trail;  // every image, relative to a keyframe: the path after all corrections
  int globals = 0;
  double global_ms = 0;
  // After the last image: the whole map once more, for the path after all corrections.
  void finish_map(bool anyway = false) {
    opt.live = false;
    while (!waiting.empty()) old_places();
    if (whole.valid()) merge();
    if (anyway || (!loops.empty() && opt.global)) begin_global(), merge();
  }
  size_t pending() const { return waiting.size(); }  // keyframes whose old places are still being searched
  Pose corrected(const Seen &s) const { return map.kfs[s.kf].T * s.rel; }  // of the IMU

  explicit StereoOdometry(const Rig &rig) { map.rig = rig; }

  FrameResult process(const Record &r) {
    const auto begun = std::chrono::steady_clock::now();
    FrameResult out;
    was_live |= opt.live;
    if (!waiting.empty() && !(opt.live && waiting.front().found.wait_for(std::chrono::seconds(0)) != std::future_status::ready)) out.loop = old_places();  // of the last keyframe: not in the same image as its bundle adjustment
    const bool sees[2] = {seeing(r.im[0]), seeing(r.im[1])};
    if (const int now = sees[0] || !sees[1] ? 0 : 1; now != eye) {  // the same body, the other camera
      T = body() * map.from_imu(now).inverse();
      eye = now;
    }
    const cv::Mat &image = r.im[eye];
    pair = sees[0] && sees[1];
    // the very same image again is no measurement of standing still: the driver hangs
    out.frozen = !last_im.empty() && last_im.size() == image.size() && cv::norm(last_im, image, cv::NORM_INF) == 0;
    last_im = image;
    const Pyramid im = pyramid(image);
    for (const Imu &s : r.imu) {
      while (!imu.empty() && imu.back().guess && imu.back().t >= s.t) imu.pop_back();  // the truth has come after all
      if (imu.empty() || s.t > imu.back().t) imu.push_back(s);
    }
    if (map.inertial)  // silent IMU: go on as the images saw us move, and say that it is a guess
      for (double s = map.rig.t_imu_minus_cam; imu.back().t < r.t + s - 0.02;) {
        Imu q;
        q.t = imu.back().guess ? r.t + s : std::min(r.t + s, imu.back().t + 0.005);
        q.gyro = rate + nav.bg, q.acc = nav.ba - nav.T.R.transpose() * map.gravity(), q.guess = true;
        imu.push_back(q);
      }
    if (map.kfs.empty()) {
      if (!pair) return out;  // the map starts with depth
      t_first = r.t;
      add_keyframe(r, im, {}, out);
      if (opt.loops) places.add(look(im[0], lens(), Vec3::UnitY())), blind_kf.push_back(false);
      out.ok = out.keyframe = true;
      return finish(r, out);
    }
    const double dt = r.t - t_last;
    const Pose T0 = T;
    if (map.inertial) {
      const double s = map.rig.t_imu_minus_cam;
      const Preint q(cut(imu, t_last + s, r.t + s), nav.bg, nav.ba, map.noise);
      Mat15 F, Q;
      q.jacobian(nav, map.noise, F, Q);
      nav = q.forward(nav, map.gravity()), P = F * P * F.transpose() + Q;
      T = nav.T * map.from_imu(eye).inverse();
    } else {
      T.R = T.R * turn(t_last, r.t);
      T.p += vel * dt;
    }
    const Nav seen0 = nav;
    const Mat15 info = map.inertial ? Mat15(P.ldlt().solve(Mat15::Identity())) : Mat15::Zero();
    Nav x = nav, x2;
    Mat15 P1 = P, P2 = P;
    auto pose = [&](std::vector<Match> &q, Pose &to, Nav &n, Mat15 &cov, double loose) {
      if (!map.inertial) return solve(q, to, loose);
      n = seen0;  // always from the prediction: the coarse matches are the same images
      n.T = to * map.from_imu(eye);
      const int k = solve(q, n, seen0, info, cov, loose);
      to = n.T * map.from_imu(eye).inverse();
      return k;
    };
    std::vector<Match> m;
    if (!out.frozen) m = candidates();
    out.candidates = (int)m.size();
    // coarse: the points of the last frame, from small images to larger ones
    std::vector<Match> c;
    for (const Match &q : m)
      if (map.pts[q.pt].last == frame - 1) c.push_back(q);
    if (c.size() < 40) c = m;
    thin(c, 100);
    for (const int L : {3, 2}) {
      align(im, c, L, L - 1);
      if (count(c) >= (map.inertial ? 4 : opt.min_inliers)) pose(c, T, x, P1, 4.0);
    }
    // fine: all
    thin(m, opt.max_points);
    align(im, m, 1, 0);
    out.matched = count(m);
    out.inliers = pose(m, T, x, P1, 1.0);
    if (out.inliers < 60) {  // blurred: what the full size does not show, the half size may
      std::vector<Match> w = m;
      align(im, w, 2, 1);
      Pose T2 = T;
      const int n = pose(w, T2, x2, P2, 1.0);
      if (n > 1.3 * out.inliers) m = w, T = T2, x = x2, P1 = P2, out.inliers = n, out.matched = count(m);
    }
    if (map.inertial) {
      if (out.inliers >= 4) {
        nav = x, P = P1;
        // found again after a time without images: the way was not walked just now, the place was wrong
        if (opt.odom_ref > 0 && (nav.T.p - seen0.T.p).norm() > opt.odom_jump) carry(nav.T * seen0.T.inverse(), seen0.T.p);
      } else {
        nav = seen0, T = nav.T * map.from_imu(eye).inverse(), out.inliers = 0;
        for (Match &q : m) q.in = false;
      }
      out.blind = out.inliers < opt.min_inliers;
      out.ok = !out.blind || std::sqrt(P.block<3, 3>(3, 3).trace()) < opt.blind;
    } else {
      const double step = (T.p - T0.p).norm();
      out.ok = out.inliers >= opt.min_inliers && step < std::max(0.3, 10 * dt);
      if (!out.ok) T.p = T0.p + vel * dt, T.R = T0.R * turn(t_last, r.t);
    }
    double e2 = 0;
    const bool used = map.inertial ? out.inliers > 0 : out.ok;
    for (Match &q : m) {
      Point &p = map.pts[q.pt];
      if (used && q.in) {
        ++p.hits, p.age = p.last == frame - 1 ? p.age + 1 : 1, p.last = frame, e2 += q.e2;
        out.tracks.push_back({(float)q.u.x(), (float)q.u.y(), (float)p.age});
        out.old += p.kf < (int)map.kfs.size() - opt.window;
      } else if (used) {
        ++p.misses;
        if (p.misses > 20 && p.misses > 3 * p.hits) p.bad = true;
      }
    }
    if (out.inliers) out.rms = std::sqrt(e2 / out.inliers);
    if (map.inertial) vel = nav.v;
    else if (out.ok) vel = (T.p - T0.p) / dt;
    else vel *= 0.95;
    if (map.inertial && dt > 0) rate = Log((T0 * map.from_imu(eye)).R.transpose() * nav.T.R) / dt;
    bool begin = false;
    if (opt.imu && !map.inertial) {
      if (!out.ok) past.clear();
      else past.emplace_back(r.t, T * map.from_imu(eye));
      while (!past.empty() && past.front().first < r.t - 1.5 * opt.start) past.pop_front();
      begin = !past.empty() && r.t - past.front().first >= opt.start && start_inertial(r.t);
    }
    std::future<Looks> looks;
    if (begin || (want_keyframe(out, r.t) && !(opt.live && out.loop))) {  // live: not both in one image
      if (!used) m.clear();
      if (opt.loops) {
        const Vec3 down = map.inertial ? Vec3(T.R.transpose() * map.gravity().normalized()) : Vec3(Vec3::UnitY());
        looks = std::async(std::launch::async, [this, im0 = im[0], down, cam = lens()] { return look(im0, cam, down); });
      }
      add_keyframe(r, im, m, out);
      out.keyframe = true;
      if (opt.live) ladder.keyframe(std::chrono::duration<double>(std::chrono::steady_clock::now() - begun).count(), opt.budget);
      blind_kf.push_back(out.inliers < opt.min_inliers);
      if (opt.loops) {
        waiting.push_back({map.kfs.back().id, std::move(looks), pair ? r.im[1] : cv::Mat(), {}, 0});
        if (waiting.size() == 1) search();  // else after the one before (live only)
      }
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
    const Mat3 I = map.from_imu(eye).R;
    return I * R * I.transpose();
  }

private:
  bool pair = true;  // both cameras see
  // Is there anything in the image? Not in the dark, under a cap, in full glare, or when it never came.
  static bool seeing(const cv::Mat &im) {
    if (im.empty()) return false;
    cv::Mat s;
    cv::resize(im, s, cv::Size(im.cols / 8, im.rows / 8), 0, 0, cv::INTER_AREA);
    cv::Scalar mean, dev;
    cv::meanStdDev(s, mean, dev);
    return dev[0] > 2;
  }
  struct Match {
    int pt;
    Vec2 u;
    double s = 0;     // pixels; 0: not matched
    double e2 = 0;
    bool in = false;
  };
  std::deque<Imu> imu;
  cv::Mat last_im;
  Vec3 rate = Vec3::Zero();  // turn of the IMU between the last two images, rad/s
  double t_last = 0;
  int kf_inliers = 0, kf_frame = 0;
  double kf_t = 0, t_first = 0;
  std::deque<std::pair<double, Pose>> past;  // of the IMU, before its state starts
  Pose kf_T;

  FrameResult &finish(const Record &r, FrameResult &out) {
    t_last = r.t, ++frame;
    trail.push_back({r.t, map.kfs.back().id, map.kfs.back().T.inverse() * body(), out.ok});
    while (imu.size() > 2 && imu[1].t < std::min(kf_t, opt.imu && !map.inertial ? r.t - 1.5 * opt.start : r.t) + map.rig.t_imu_minus_cam - 0.02) imu.pop_front();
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
      if (map.kfs[k].retired) continue;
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
        const Vec2 u = lens().project(q);
        if (!lens().inside(u, 12)) continue;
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
      const int x = std::min(nx - 1, std::max(0, (int)(m[i].u.x() * nx / lens().w))), y = std::min(ny - 1, std::max(0, (int)(m[i].u.y() * ny / lens().h)));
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

  // Pixels of the point's keyframe per pixel of a camera at Tc (level 0), by the plane around the point.
  bool warp(const Point &p, const Pose &Tc, Mat2 &A) const {
    const Keyframe &K = map.kfs[p.kf];
    const Camera &c0 = map.rig.cam[K.eye], &c1 = lens();
    Mat2 B;
    const double d = 4;
    Vec2 uc;
    for (int i = -1; i < 2; ++i) {
      const Vec2 u = p.u + (i < 0 ? Vec2(0, 0) : Vec2(d * Vec2::Unit(i)));
      const Vec3 ray = c0.ray(u);
      Vec3 q = Tc.R.transpose() * (K.T.R * ray * (p.rho / std::max(1e-9, p.surface(ray))) + p.rho * (K.T.p - Tc.p));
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
      Vec2 u = lens().project(x);
      Mat2 A;
      if (!lens().inside(u, 6) || !warp(p, T, A)) continue;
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
    const Camera &cam = lens();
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
  // The same with an inertial state: what the IMU predicts (hat, inverse covariance I) counts like one more measurement.
  int solve(std::vector<Match> &m, Nav &x, const Nav &hat_, const Mat15 &I, Mat15 &cov, double loose) const {
    const Camera &cam = lens();
    const Pose Ti0 = map.from_imu(eye).inverse();
    int n = 0;
    for (int round = 0; round < 3; ++round) {
      for (int it = 0; it < 8; ++it) {
        const Pose C = x.T * Ti0;
        const Vec15 d0 = x.minus(hat_);
        Mat15 Jp = Mat15::Identity();
        Jp.block<3, 3>(0, 0) = right_jacobian(d0.head<3>()).inverse();
        Mat15 H = Jp.transpose() * I * Jp;
        Vec15 g = Jp.transpose() * I * d0;
        const Eigen::Matrix<double, 6, 6> L = map.lever(C, eye).inverse();
        for (Match &q : m) {
          if (q.s <= 0 || (round && !q.in)) continue;
          const Point &p = map.pts[q.pt];
          Mat23 J;
          Vec2 e;
          Mat2 W;
          residual(p, q, C, cam, J, e, W, loose);
          const double c = std::sqrt(e.dot(W * e)), w = c < 1.5 ? 1 : 1.5 / c;
          Eigen::Matrix<double, 2, 6> D;
          D << J * hat(map.at(p, C)), -p.rho * J * C.R.transpose();
          D = D * L;
          H.block<6, 6>(0, 0) += w * D.transpose() * W * D, g.head<6>() += w * D.transpose() * W * e;
        }
        const auto f = H.ldlt();
        const Vec15 d = -f.solve(g);
        if (!d.allFinite()) return 0;
        x = x.plus(d);
        cov = f.solve(Mat15::Identity());
        if (d.head<9>().norm() < 1e-6) break;
      }
      n = 0;
      const Pose C = x.T * Ti0;
      for (Match &q : m) {
        if (q.s <= 0) continue;
        const Point &p = map.pts[q.pt];
        Mat23 J;
        Vec2 e;
        Mat2 W;
        residual(p, q, C, cam, J, e, W, loose);
        q.e2 = e.dot(W * e), q.in = q.e2 < 9.21 && map.at(p, C).z() > 0, n += q.in;
      }
    }
    return n;
  }
  // The inertial state from the last second of vision. Stereo gives the scale, so a parabola through the places is enough: its curvature
  // is the acceleration, and what the accelerometer shows beyond that is gravity. The bundle adjustment does the rest.
  bool start_inertial(double t) {
    const double a = past.front().first, s = map.rig.t_imu_minus_cam;
    Eigen::MatrixXd A(past.size(), 3), Y(past.size(), 3);
    Vec3 f = Vec3::Zero();
    int n = 0;
    for (size_t i = 0; i < past.size(); ++i) {
      const double x = past[i].first - t;
      A.row(i) << 1, x, 0.5 * x * x;
      Y.row(i) = past[i].second.p.transpose();
      for (const Imu &q : cut(imu, past[i].first + s, past[i].first + s + 1e-6)) f += past[i].second.R * q.acc, ++n;
    }
    if (n < 10 || imu.empty() || imu.front().t > a + s) return false;
    const Eigen::Matrix3d X = A.colPivHouseholderQr().solve(Y);
    const Vec3 up = (f / n - Vec3(X.row(2).transpose()));
    if (std::abs(up.norm() - 9.81) > 2) return false;
    map.Rg = Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), up.normalized()).toRotationMatrix();
    map.g_var[0] = map.g_var[1] = 0.05 * 0.05 / map.keep;
    map.inertial = true;
    Vec9 var;
    var << Vec3::Constant(0.25), Vec3::Constant(4e-4), Vec3::Constant(0.09);
    for (Keyframe &k : map.kfs) k.v = X.row(1).transpose() + (std::max(k.t, a) - t) * X.row(2).transpose(), k.nav_var = var / map.keep;
    nav = Nav();
    nav.T = T * map.from_imu(eye), nav.v = X.row(1).transpose();
    down0 = map_odom.R.transpose() * map.gravity(), t_level = t;
    past.clear();
    return true;
  }
  void residual(const Point &p, const Match &q, const Pose &P, const Camera &cam, Mat23 &J, Vec2 &e, Mat2 &W, double loose) const {
    e = cam.project(map.at(p, P), &J) - q.u;
    const Vec2 a = J * (P.R.transpose() * (map.kfs[p.kf].T.p - P.p));  // how the pixel moves with the inverse distance
    const double s = q.s * loose;
    W = (Mat2::Identity() * s * s + p.var * a * a.transpose()).inverse();
  }

  bool want_keyframe(const FrameResult &out, double t) const {
    if (out.frozen) return false;
    if (eye != map.kfs.back().eye && t - kf_t > 0.1) return true;  // points of the other camera are seen at an angle: get own ones
    if (map.inertial) {
      if (t - kf_t > 1) return true;  // the IMU's share grows with the time between keyframes
      if (out.inliers < 80 && t - kf_t > opt.kf_pause) return true;
      if (out.inliers < 80 && kf_inliers < 100) return false;  // the last one found little: no better a moment later
    } else if (!out.ok || out.inliers < 80) {
      return true;
    }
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

  // ---- old places ------------------------------------------------------------------------------------------------------------------
  Places places;
  std::vector<bool> blind_kf;  // the keyframe was reached by the IMU alone
  std::vector<Edge> closed;    // loops accepted so far
  double t_loop = -1e9;
  // The search for old places runs beside the images: from the descriptors to the rough pose of the camera as seen from the old keyframe. It does not
  // look at the map: what it needs of it is copied. Until it is waited for, nobody else touches `places`.
  struct Found { int old, same; Pose rel; bool ok; };  // rel: old camera <- camera now
  struct Waiting { int kf; std::future<Looks> looks; cv::Mat right; std::future<std::vector<Found>> found; int before; };
  std::deque<Waiting> waiting;  // keyframes whose old places are not known yet; the first one's are being searched
  void search() {
    Waiting &W = waiting.front();
    const int now = W.kf;
    const double t = map.kfs[now].t;
    int before = 0;
    while (before < now && map.kfs[before].t < t - opt.loop_gap) ++before;
    W.before = before;
    const bool want = !(!map.inertial && opt.imu) && before >= 5 && !(t - t_loop < 1) && !W.right.empty();
    // points of which old keyframes are followed already? There the map is one piece
    std::map<int, int> joined;
    for (const Obs &o : map.kfs[now].obs)
      if (o.pt >= 0 && map.pts[o.pt].kf < before) ++joined[map.pts[o.pt].kf];
    Keyframe K;  // what stereo() looks at
    K.im = map.kfs[now].im, K.eye = map.kfs[now].eye;
    std::vector<int> eyes;
    for (int k = 0; k < before; ++k) eyes.push_back(map.kfs[k].eye);
    W.found = std::async(std::launch::async, [this, K, eyes, joined, before, want, image = W.right, looks = std::move(W.looks)]() mutable {
      std::vector<Found> out;
      places.add(looks.get());
      if (opt.live && opt.search_pause > 0) std::this_thread::sleep_for(std::chrono::duration<double>(opt.search_pause));
      if (!want) return out;
      const Looks L = places.all.back();
      Pyramid right;
      for (auto &[votes, old] : places.find(L, before)) {
        if (votes < opt.loop_votes || out.size() >= 2) break;
        int j = 0;
        for (auto &[k, n] : joined)
          if (std::abs(k - old) <= 8) j += n;
        if (j >= 40) continue;
        if (right.empty()) right = pyramid(image);
        Found f{old, 0, Pose(), false};
        f.ok = recognise(K, eyes[old], L, places.all[old], right, f.rel, f.same);
        out.push_back(f);
      }
      return out;
    });
  }
  int next_old = 1;  // the next keyframe to be looked at
  void retire() {
    int end = (int)map.kfs.size() - opt.window - 4 - opt.rest, active = map.active();
    if (!waiting.empty()) end = std::min(end, waiting.front().kf - 8);
    if (opt.most <= 0) return;
    for (; next_old < end && active >= opt.roomy; ++next_old) {
      const Keyframe &K = map.kfs[next_old];
      int n = 0, ref = -1;
      double best = 1e9;
      for (int k = 0; k < next_old; ++k) {
        const Keyframe &A = map.kfs[k];
        if (A.retired || A.eye != K.eye) continue;
        const double d = (A.T.p - K.T.p).norm();
        if (d > opt.near_p || A.T.R.col(2).dot(K.T.R.col(2)) < std::cos(opt.near_r)) continue;
        ++n;
        if (d < best) best = d, ref = k;
      }
      if (n < opt.most) continue;
      for (Edge &e : closed) {  // its loops go over to the neighbour
        const Pose r = map.kfs[ref].T.inverse() * K.T;
        if (e.a == next_old) e.a = ref, e.Z = r * e.Z;
        if (e.b == next_old) e.b = ref, e.Z = e.Z * r.inverse();
      }
      map.retire(next_old, ref, frame), --active;
      places.drop(next_old);
    }
  }
  bool old_places() {
    const double t = map.kfs.back().t;
    const std::vector<Found> found_ = waiting.front().found.get();
    const int now = waiting.front().kf, before = waiting.front().before;
    waiting.pop_front();
    if (whole.valid() && t >= t_merge) {
      if (!opt.live || whole.wait_for(std::chrono::seconds(0)) == std::future_status::ready) merge();
      else ++put_off;
    }
    const bool found = close_loop(now, before, found_);
    retire();  // (here nobody else reads `places`)
    if (!waiting.empty()) search();
    fresh_loops += found;
    if (opt.global && fresh_loops && !whole.valid() && t >= t_merge + 3) begin_global();
    return found;
  }
  // The adjustment of the whole map works on a copy. It is merged at a moment of the recording fixed when it starts (later for a larger map),
  // and waited for if need be: the result does not depend on the computer's speed.
  struct Whole { std::vector<Pose> T; std::vector<double> rho, var; double ms; int frame; };
  std::future<Whole> whole;
  double t_merge = -1e9;
  int fresh_loops = 0;
  size_t loops_then = 0;  // accepted when the copy was made
  bool was_live = false;
  void begin_global() {
    loops_then = closed.size();
    auto M = std::make_shared<Map>();
    M->rig = map.rig, M->inertial = map.inertial, M->Rg = map.Rg, M->stereo_s = map.stereo_s;
    M->pts = map.pts;
    for (const Keyframe &k : map.kfs) {
      M->kfs.emplace_back();
      M->kfs.back().id = k.id, M->kfs.back().t = k.t, M->kfs.back().eye = k.eye, M->kfs.back().T = k.T, M->kfs.back().obs = k.obs;
      M->kfs.back().retired = k.retired, M->kfs.back().ref = k.ref, M->kfs.back().rel = k.rel;
    }
    const double n = map.active() / 400.0;
    t_merge = map.kfs.back().t + 2 + 4 * n * n * n, fresh_loops = 0;
    whole = std::async(std::launch::async, [M, now = frame] {
      const auto a = std::chrono::steady_clock::now();
      M->adjust(1 << 30, 5, true);
      M->follow();
      Whole w;
      w.frame = now;
      for (const Keyframe &k : M->kfs) w.T.push_back(k.T);
      for (const Point &p : M->pts) w.rho.push_back(p.rho), w.var.push_back(p.var);
      w.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
      return w;
    });
  }
  void merge() {
    const Whole w = whole.get();
    const int n = (int)w.T.size(), last = (int)map.kfs.size() - 1;
    const Pose D = w.T[n - 1] * map.kfs[n - 1].T.inverse();  // younger keyframes move along with the last one that took part
    for (int k = 0; k <= last; ++k) {
      Keyframe &K = map.kfs[k];
      const Pose N = k < n ? w.T[k] : D * K.T;
      K.v = N.R * K.T.R.transpose() * K.v, K.T = Pose(orthonormal(N.R), N.p);
    }
    map.follow();
    for (size_t i = 0; i < w.rho.size(); ++i)
      if (map.pts[i].made < w.frame) map.pts[i].rho = w.rho[i], map.pts[i].var = w.var[i];  // (else: another point by now, or another keyframe's)
    for (size_t i = 0; i < closed.size(); ++i)
      if (Edge &e = closed[i]; e.b < n && i < loops_then) e.Z = map.kfs[e.a].T.inverse() * map.kfs[e.b].T;  // these loops are in the map now
    Pose E;
    if (was_live && closed.size() > loops_then) {  // the copy did not know the loops accepted since, and has just undone them: once more
      std::vector<Pose> G;
      for (const Keyframe &k : map.kfs) G.push_back(k.T);
      const std::vector<Pose> N = graph(G);
      for (int k = 0; k <= last; ++k) map.kfs[k].v = N[k].R * G[k].R.transpose() * map.kfs[k].v, map.kfs[k].T = N[k];
      E = N[last] * G[last].inverse();
    }
    after_move(E * D);
    ++globals, global_ms = std::max(global_ms, w.ms);
  }
  // The map near the camera has been moved by D (the camera has not yet, or is about to be, by its own amount): that is no motion of the body.
  // Down stays down in the odometry's frame, in the long run: the estimate of gravity shakes by degrees from one keyframe to the next, the map does not.
  // So the frame turns with the map and leans towards gravity slowly, about the place where the body is.
  void carry(const Pose &D, const Vec3 &at) {  // at: the body's place in the map before the move
    const Vec3 x = map_odom.inverse() * at, y = D * at;
    Mat3 R = D.R * map_odom.R;
    if (map.inertial && !map.kfs.empty()) {
      const double t = map.kfs.back().t, a = 1 - std::exp(-(t - t_level) / opt.odom_level);
      R = Exp(a * Log(Eigen::Quaterniond::FromTwoVectors(R * down0, map.gravity()).toRotationMatrix())) * R, t_level = t;
    }
    map_odom = Pose(orthonormal(R), Vec3::Zero());
    map_odom.p = y - map_odom.R * x;
  }
  Vec3 down0 = Vec3::UnitY();  // gravity in the odometry's frame
  double t_level = 0;
  void after_move(const Pose &D) {  // the newest keyframe has been moved by D, and the camera with it
    carry(D, body().p);
    nav.T = D * nav.T, nav.v = D.R * nav.v, vel = D.R * vel;
    T = map.inertial ? nav.T * map.from_imu(eye).inverse() : D * T;
    kf_T = map.kfs.back().T;
    for (auto &q : past) q.second = D * q.second;
  }

  // Does keyframe `now` (the newest, or live: one just before) show a place of an older keyframe? Then the map is corrected.
  bool close_loop(int now, int before, const std::vector<Found> &found) {
    for (const Found &f : found) {
      ++tried;
      Pose C = map.kfs[f.old].T * f.rel;  // of the camera at `now`, in the old part of the map
      std::vector<Match> m;
      if (!f.ok || !(tilt(C.R, now) < 0.06) || !confirm(map.kfs[now].im, now, f.old, before, C, m)) {
        ++refused;
        continue;
      }
      correct(now, f.old, C, m, f.same);
      return true;
    }
    return false;
  }

  // Corners that look alike -> the camera's pose in the old part of the map, roughly.
  bool recognise(const Keyframe &K, int old_eye, const Looks &L, const Looks &O, const Pyramid &right, Pose &rel, int &same) const {
    const Camera &c0 = map.rig.cam[K.eye], &co = map.rig.cam[old_eye];
    std::vector<cv::Point3d> X;  // seen from the camera now (its stereo pair is at hand)
    std::vector<cv::Point2d> y;  // in the old image
    for (auto &[i, j] : alike(L, O)) {
      const Vec3 a = c0.ray(L.u[i]), b = co.ray(O.u[j]);
      Vec2 ur;
      double var;
      const double rho = b.z() < 0.2 ? -1 : stereo(K, right, L.u[i], a, -1, ur, var);
      if (rho < 0.01) continue;
      X.emplace_back(a.x() / rho, a.y() / rho, a.z() / rho), y.emplace_back(b.x() / b.z(), b.y() / b.z());
    }
    same = 0;
    if ((int)X.size() < opt.loop_votes) return false;
    cv::Mat rv, tv, in;
    cv::setRNGSeed(1);
    if (!cv::solvePnPRansac(X, y, cv::Mat::eye(3, 3, CV_64F), cv::noArray(), rv, tv, false, 300, 6 / c0.fx, 0.999, in, cv::SOLVEPNP_AP3P)) return false;
    same = in.rows;
    if (same < 10 || same < 0.3 * X.size()) return false;
    const Vec3 w(rv.at<double>(0), rv.at<double>(1), rv.at<double>(2)), t(tv.at<double>(0), tv.at<double>(1), tv.at<double>(2));
    if (!w.allFinite() || !t.allFinite() || t.norm() > 15) return false;
    rel = Pose(Exp(w), t);
    return true;
  }
  // By how much would the camera have to be tilted against what the accelerometer says?
  double tilt(const Mat3 &R, int now) const {
    if (!map.inertial) return 0;
    const Vec3 g = map.gravity().normalized();
    return std::acos(std::min(1.0, (R.transpose() * g).dot(map.kfs[now].T.R.transpose() * g)));
  }
  // The old map's patches must fit in the image now, many of them, with one pose.
  bool confirm(const Pyramid &im, int now, int old, int before, Pose &C, std::vector<Match> &m) {
    const Pose keep = T;
    const int keep_eye = eye;
    eye = map.kfs[now].eye;
    std::vector<char> in(map.pts.size(), 0);
    m.clear();
    std::vector<int> around;  // the keyframe, and six on both sides that are still there
    for (int k = old, n = 0; k >= 0 && n < 7; --k)
      if (!map.kfs[k].retired) around.push_back(k), ++n;
    std::reverse(around.begin(), around.end());
    for (int k = old + 1, n = 0; k < before && n < 6; ++k)
      if (!map.kfs[k].retired) around.push_back(k), ++n;
    for (const int k : around)
      for (const Obs &o : map.kfs[k].obs) {
        if (o.pt < 0 || in[o.pt] || map.pts[o.pt].bad || map.pts[o.pt].kf >= before) continue;
        in[o.pt] = 1;
        const Vec3 q = map.at(map.pts[o.pt], C);
        if (q.z() < 0.15 * q.norm()) continue;
        const Vec2 u = lens().project(q);
        if (lens().inside(u, 12)) m.push_back({o.pt, u});
      }
    thin(m, opt.max_points);
    int n = 0;
    for (const int L : {3, 1}) {
      T = C;
      align(im, m, L, L == 3 ? 1 : 0);
      n = count(m) >= opt.min_inliers ? solve(m, C, L == 3 ? 4.0 : 1.0) : 0;
      if (n < opt.min_inliers) break;
    }
    T = keep, eye = keep_eye;
    return n >= opt.loop_inliers && n >= 0.5 * count(m) && tilt(C.R, now) < 0.03;
  }

  // Where the keyframes should be, by all links between them and all loops accepted so far; the newest of these is looked after.
  std::vector<Pose> graph(const std::vector<Pose> &G) {
    const Vec3 up = map.inertial ? Vec3(-map.gravity().normalized()) : Vec3(-Vec3::UnitY());
    const int last = (int)map.kfs.size() - 1;  // live: keyframes may have come after `now`
    const int now = closed.back().b, old = closed.back().a;
    std::vector<int> node(last + 1, -1), who;  // retired keyframes are not in it
    for (int k = 0; k <= last; ++k)
      if (!map.kfs[k].retired) node[k] = (int)who.size(), who.push_back(k);
    std::vector<Edge> e;
    std::vector<size_t> unseen;  // links across stretches without images
    auto link = [&](int a, int b, double times) {
      const double d = (G[a].p - G[b].p).norm();
      bool blind = blind_kf[a] || blind_kf[b];
      const bool next = node[b] == node[a] + 1;  // for a link in time: what the retired ones between them went through
      for (int k = a + 1; next && k < b; ++k) blind |= blind_kf[k];
      if (blind) unseen.push_back(e.size());
      e.push_back({node[a], node[b], G[a].inverse() * G[b], times * (0.004 + 0.01 * d + (blind ? 0.1 : 0) + (next ? map.unseen(a, b) : 0)), times * (0.001 + (blind ? 0.003 : 0)), false});
    };
    for (size_t i = 1; i < who.size(); ++i) link(who[i - 1], who[i], 1);
    std::map<std::pair<int, int>, int> shared;
    for (const Point &p : map.pts)
      if (!p.bad)
        for (auto &q : p.seen)
          if (q.first > p.kf + 1) ++shared[{p.kf, q.first}];
    for (auto &[k, n] : shared)
      if (n >= 15) link(k.first, k.second, 2);
    for (Edge q : closed)
      if (q.a != q.b) q.a = node[q.a], q.b = node[q.b], e.push_back(q);
    std::vector<Pose> A;
    for (int k : who) A.push_back(G[k]);
    std::vector<Pose> N = G;
    auto solve = [&](int iterations, double wide) {
      std::vector<Pose> B = A;
      relax(B, e, up, iterations, wide);
      for (size_t i = 0; i < who.size(); ++i) N[who[i]] = B[i];
      for (int k = 0; k <= last; ++k)
        if (map.kfs[k].retired) N[k] = N[map.kfs[k].ref] * map.kfs[k].rel;
    };
    solve(10, 1);
    // The images have confirmed this loop. If the graph has set it aside all the same, then what lies between is wrong: a stretch without images (carried away
    // in the dark, or no IMU) is no evidence against it. Once more without those, and with the loop pulling first.
    auto off = [&]() -> Vec3 { return (N[old].inverse() * N[now]).p - closed.back().Z.p; };
    // (Live only: in a replay the next window adjustment comes in time, and the published numbers stay what they are.)
    if (was_live && off().norm() > 10 * closed.back().sp && !unseen.empty()) {
      ++stubborn;
      for (const size_t i : unseen) e[i].sp = std::max(e[i].sp, 10.0), e[i].sy = std::max(e[i].sy, 1.0);
      solve(25, std::max(1.0, ((G[old].inverse() * G[now]).p - closed.back().Z.p).norm() / closed.back().sp / 3));
    }
    return N;
  }

  void correct(int now, int old, const Pose &C, const std::vector<Match> &m, int same) {
    const int last = (int)map.kfs.size() - 1;  // live: keyframes may have come after `now`
    std::vector<Pose> G;
    for (const Keyframe &k : map.kfs) G.push_back(k.T);
    closed.push_back({old, now, G[old].inverse() * C, 0.02, 0.002, true});
    const std::vector<Pose> N = graph(G);
    const Mat3 D = N[now].R * G[now].R.transpose();
    loops.push_back({old, now, same, (int)std::count_if(m.begin(), m.end(), [](const Match &q) { return q.in; }), map.kfs[now].t, (N[now].p - G[now].p).norm(), Eigen::AngleAxisd(D).angle(), map.kfs[now].t - map.kfs[old].t});
    for (int k = 0; k <= last; ++k) map.kfs[k].v = N[k].R * G[k].R.transpose() * map.kfs[k].v, map.kfs[k].T = N[k];
    // the old points seen now belong to this keyframe too: the next bundle adjustment holds the two visits together
    Keyframe &K = map.kfs[now];
    for (const Match &q : m) {
      Point &p = map.pts[q.pt];
      if (!q.in || std::any_of(p.seen.begin(), p.seen.end(), [&](auto &x) { return x.first == now; })) continue;
      Obs o;
      o.pt = q.pt, o.u = q.u, o.s = q.s;
      p.seen.emplace_back(now, (int)K.obs.size()), K.obs.push_back(o), p.last = frame - 1;
    }
    t_loop = K.t;
    after_move(N[last] * G[last].inverse());
  }

  void add_keyframe(const Record &r, const Pyramid &im, const std::vector<Match> &m, FrameResult &out) {
    cv::Mat score;  // where corners are; meanwhile the points followed so far are found in the right image
    std::future<void> corners = std::async(std::launch::async, [&] { cv::cornerMinEigenVal(im[0], score, 5, 3); });
    const Pyramid right = pair ? pyramid(r.im[1]) : Pyramid();
    map.kfs.emplace_back();
    Keyframe &K = map.kfs.back();
    K.id = (int)map.kfs.size() - 1, K.t = r.t, K.eye = eye, K.T = T, K.im = im;
    K.v = nav.v, K.bg = nav.bg, K.ba = nav.ba;
    if (K.id) K.imu = cut(imu, kf_t + map.rig.t_imu_minus_cam, r.t + map.rig.t_imu_minus_cam);
    const Camera &c0 = lens();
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
      if (pair && stereo(K, right, q.u, c0.ray(q.u), rho, ur, var) > 0) o.stereo = true, o.ur = ur;
    }
    // one camera alone: a new point starts at its neighbours' distance, and is not believed until the way walked has measured it
    std::vector<std::pair<Vec2, double>> known;
    if (!pair)
      for (const Obs &o : K.obs) known.emplace_back(o.u, map.pts[o.pt].rho / map.at(map.pts[o.pt], T).norm());
    auto guess = [&](const Vec2 &u) {
      std::vector<std::pair<double, double>> d;
      for (auto &q : known) d.emplace_back((q.first - u).squaredNorm(), q.second);
      if (d.size() < 3) return 0.2;
      std::partial_sort(d.begin(), d.begin() + 3, d.end());
      double a[3] = {d[0].second, d[1].second, d[2].second};
      std::sort(a, a + 3);
      return a[1];
    };
    // new corners where there are few
    corners.get();
    double top;
    cv::minMaxLoc(score, nullptr, &top);
    const double low = std::max(opt.corner, 20 * opt.corner * top);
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
          double rho = pair ? stereo(K, right, u, ray, -1, ur, var) : -1;
          const bool both = rho > 0;
          if (!both && pair) continue;
          if (!both) rho = guess(u), var = 1;
          Point p;
          p.id = (int)map.pts.size(), p.kf = K.id, p.u = u, p.ray = ray, p.rho = rho, p.var = var, p.last = p.made = frame;
          if (map.spare.empty()) map.pts.push_back(p);
          else p.id = map.spare.back(), map.spare.pop_back(), map.pts[p.id] = p;
          Obs &o = add(p.id, u, opt.sigma);
          if (both) o.stereo = true, o.ur = ur;
          out.tracks.push_back({(float)u.x(), (float)u.y(), 0});
        }
      }
    if (map.kfs.size() > 1) {
      const int ref = std::max(0, K.id - opt.odom_ref);
      const Pose A = map.kfs[ref].T;
      const int keep_soft = map.soft_max;
      if (ladder.level > 0) map.soft_max = std::min(map.soft_max, 15);
      map.adjust(ladder.level > 1 ? std::min(opt.window, 5) : opt.window, ladder.level > 1 ? std::min(opt.iterations, 3) : opt.iterations);
      map.soft_max = keep_soft;
      map.follow();
      if (opt.odom_ref > 0) carry(map.kfs[ref].T * A.inverse(), body().p);
    }
    if (opt.slant)
      for (int k = std::max(0, K.id - 1); k <= K.id; ++k) map.slants(k);
    T = map.kfs.back().T;
    if (map.inertial) nav = map.nav(K.id), P = map.last_P;
    kf_T = T, kf_frame = frame, kf_t = r.t;
    kf_inliers = (int)K.obs.size();
  }
};
}  // namespace vs
