// The map: keyframes, and points seen from them. A point is a direction in its first keyframe and an inverse distance along it, so that a point
// at the horizon is as easy as one at arm's length. Local bundle adjustment with the stereo pair.
#pragma once
#include <algorithm>
#include <deque>
#include <functional>
#include <map>
#include "imu.hpp"
#include "patch.hpp"
namespace vs {
struct Obs {
  int pt = -1;        // -1: removed
  Vec2 u, ur;         // in camera 0; in camera 1, when stereo
  bool stereo = false;
  double s = 1;       // standard deviation, pixels
};
struct Keyframe {
  int id = 0;
  double t = 0;
  int eye = 0;  // the camera whose image this is: 0, or 1 while camera 0 is blind
  Pose T;       // of that camera in the world
  Pyramid im;
  std::vector<Obs> obs;
  Vec3 v = Vec3::Zero(), bg = Vec3::Zero(), ba = Vec3::Zero();  // of the IMU, in the world
  Vec9 nav_var = Vec9::Zero();                                  // their variances after the last adjustment
  std::vector<Imu> imu;                                         // from the keyframe before to this one
  bool retired = false;  // nothing is left of it but its place, fixed to keyframe `ref`: T = T_ref rel
  int ref = -1;
  Pose rel;
};
struct Point {
  int id = 0, kf = 0;  // the keyframe it is a direction of
  Vec2 u;              // its pixel there
  Vec3 ray;
  double rho = 0.1, var = 1;  // inverse distance (1/m) and its variance
  Vec3 n = Vec3::Zero();      // the plane around it in the first keyframe: n . x = 1, up to a factor (rho moves on); zero: facing the camera
  // Inverse distance of the surface in a direction near the point's.
  double surface(const Vec3 &r) const { return n.isZero() ? rho * r.dot(ray) : rho * r.dot(n) / ray.dot(n); }
  std::vector<std::pair<int, int>> seen;  // (keyframe, index in its obs)
  int hits = 0, misses = 0, last = -1;    // frames in which it was matched / should have been; the last one
  int age = 0;                            // frames in a row
  int made = 0;                           // the frame in which it came into being, or was given to another keyframe
  bool bad = false;
};
struct Map {
  Rig rig;
  std::deque<Keyframe> kfs;
  std::deque<Point> pts;
  double soft_p = 0.05, soft_r = 0.005;  // m, rad: how far an older keyframe may be off, seen from the newest ones; 0: not at all
  int soft_max = 40;
  double tie = 1;  // older keyframes that follow each other keep their relative pose to 3 mm + 1 % of the way and 1 mrad, times this; 0: not tied
  double stereo_s = 1;  // standard deviation of a pixel in the right camera, relative to one in the left

  // with an IMU: gravity's direction is part of the map
  bool inertial = false;
  Mat3 Rg = Mat3::Identity();  // gravity is Rg (0, 0, -9.81); two of its angles are estimated
  double g_var[2] = {0, 0};
  ImuNoise noise;
  double keep = 8;             // variances are passed on so many times larger: the window has used its data more than once
  double keep_b = 8, keep_g = 8;  // the same for the biases and for gravity's direction
  double g_walk = 0;           // rad per sqrt(s): the map's tilt drifts
  Mat15 last_P = Mat15::Identity();  // covariance of the newest keyframe's inertial state
  Vec3 gravity() const { return -9.81 * Rg.col(2); }
  // How far the way between two keyframes may be off because no image was seen for long: the IMU's error grows with the square of the time.
  // Keyframes are at most a second apart otherwise.
  double unseen(int a, int b) const {
    double s = 0;  // step by step: between two there may be retired ones
    for (int k = std::min(a, b); k < std::max(a, b); ++k) {
      const double t = std::max(0.0, std::abs(kfs[k].t - kfs[k + 1].t) - 1.5);
      s += 0.03 * t * t;
    }
    return s;
  }
  bool pairs(int k) const {  // does the keyframe have stereo points?
    int n = 0;
    for (const Obs &o : kfs[k].obs) n += o.pt >= 0 && o.stereo;
    return n >= 15;
  }
  Pose from_imu(int eye) const { return eye ? rig.T10 * rig.T0i : rig.T0i; }  // camera <- IMU
  Nav nav(int k) const { return {kfs[k].T * from_imu(kfs[k].eye), kfs[k].v, kfs[k].bg, kfs[k].ba}; }
  // the IMU's error (turn, place) by the camera's
  Eigen::Matrix<double, 6, 6> lever(const Pose &T, int eye) const {
    const Pose I = from_imu(eye);
    Eigen::Matrix<double, 6, 6> M = Eigen::Matrix<double, 6, 6>::Identity();
    M.block<3, 3>(0, 0) = I.R.transpose(), M.block<3, 3>(3, 0) = -T.R * hat(I.p);
    return M;
  }

  // The point's direction in a camera at T, times its inverse distance (so nothing is divided by a distance).
  Vec3 at(const Point &p, const Pose &T) const {
    const Pose &A = kfs[p.kf].T;
    return T.R.transpose() * (A.R * p.ray + p.rho * (A.p - T.p));
  }
  Vec3 right(const Vec3 &q, double rho) const { return rig.T10.R * q + rho * rig.T10.p; }
  // After keyframes have moved: the retired ones with them.
  void follow() {
    for (Keyframe &k : kfs)
      if (k.retired) k.T = kfs[k.ref].T * k.rel;
  }
  std::vector<int> spare;  // points that nobody refers to any more: their places are used again
  // Keyframe k gives up everything but its place, which is fixed to `ref`. Points that began in it go on from another keyframe that sees them, if one does.
  void retire(int k, int ref, int frame) {
    Keyframe &K = kfs[k];
    for (int i = 0; i < (int)K.obs.size(); ++i) {
      if (K.obs[i].pt < 0) continue;
      Point &p = pts[K.obs[i].pt];
      p.seen.erase(std::remove(p.seen.begin(), p.seen.end(), std::make_pair(k, i)), p.seen.end());
      if (p.kf == k && !p.bad) {
        const std::pair<int, int> *best = nullptr;
        double near = 0;
        for (auto &q : p.seen) {  // where it is seen largest; a stereo match counts more
          const Obs &o = kfs[q.first].obs[q.second];
          const Vec3 x = at(p, kfs[q.first].T);
          if (x.z() < 0.1 * x.norm()) continue;
          const double c = (o.stereo ? 2 : 1) / (x.norm() * o.s);
          if (c > near) near = c, best = &q;
        }
        if (best) {
          Keyframe &N = kfs[best->first];
          const Obs &o = N.obs[best->second];
          const Vec3 x = at(p, N.T);
          const double m = x.norm();
          if (!p.n.isZero()) {  // the plane n . x = 1, carried over
            const Pose R = K.T.inverse() * N.T;
            const Vec3 a = p.n * (p.rho / p.ray.dot(p.n));
            const double d = 1 - a.dot(R.p);
            p.n = d > 1e-3 ? Vec3(R.R.transpose() * a / d) : Vec3(Vec3::Zero());
          }
          p.kf = best->first, p.u = o.u, p.ray = rig.cam[N.eye].ray(o.u), p.rho /= m, p.var /= m * m, p.made = frame;
          if (!p.n.isZero() && !(p.ray.dot(p.n) > 1e-6)) p.n.setZero();
        }
        if (!best) p.bad = true;
      }
      // seen by one keyframe with one eye: nothing holds its distance
      if (p.seen.size() == 1 && !kfs[p.seen[0].first].obs[p.seen[0].second].stereo) p.bad = true;
      if (p.bad) {
        for (auto &q : p.seen) kfs[q.first].obs[q.second].pt = -1;
        std::vector<std::pair<int, int>>().swap(p.seen);
        spare.push_back(p.id);
      }
    }
    std::vector<Obs>().swap(K.obs), Pyramid().swap(K.im), std::vector<Imu>().swap(K.imu);
    for (Keyframe &q : kfs)
      if (q.retired && q.ref == k) q.ref = ref, q.rel = kfs[ref].T.inverse() * q.T;
    K.retired = true, K.ref = ref, K.rel = kfs[ref].T.inverse() * K.T;
  }
  int active() const { return (int)std::count_if(kfs.begin(), kfs.end(), [](const Keyframe &k) { return !k.retired; }); }
  Vec3 world(const Point &p) const { return kfs[p.kf].T * (p.ray / p.rho); }
  void remove_obs(int kf, int i) {
    Obs &o = kfs[kf].obs[i];
    if (o.pt < 0) return;
    Point &p = pts[o.pt];
    p.seen.erase(std::remove(p.seen.begin(), p.seen.end(), std::make_pair(kf, i)), p.seen.end());
    if (p.kf == kf || p.seen.empty()) p.bad = true;
    o.pt = -1;
  }

  // The slant of the surface around each point that keyframe k was the first to see. On a plane n . x = 1, so the inverse distance along a
  // direction r is n . r: linear, and the neighbours in the image give n. Where they disagree (an edge in depth) it stays facing the camera.
  void slants(int k, double radius = 70) {
    const Keyframe &K = kfs[k];
    struct Nb { Vec2 u; Vec3 r; double rho, w; };
    std::vector<Nb> nb;
    for (const Obs &o : K.obs) {
      if (o.pt < 0 || !(o.stereo || pts[o.pt].seen.size() > 2)) continue;
      const Point &p = pts[o.pt];
      const Vec3 q = at(p, K.T);
      const double d = q.norm(), rho = p.rho / d;  // inverse distance from here
      nb.push_back({o.u, q / d, rho, 1 / (p.var + 1e-4 * rho * rho + 1e-8)});
    }
    for (const Obs &o : K.obs) {
      if (o.pt < 0 || pts[o.pt].kf != k) continue;
      Point &p = pts[o.pt];
      const Vec3 flat = p.rho * p.ray;
      Vec3 n = flat;
      double misfit = 0, sum = 0;
      int near = 0;
      for (int it = 0; it < 4; ++it) {
        // before any neighbour: facing the camera, give or take 45 degrees; and through the point itself
        Mat3 H = Mat3::Identity() / (p.rho * p.rho) + 100 / (p.rho * p.rho) * p.ray * p.ray.transpose();
        Vec3 g = H * flat;
        misfit = sum = near = 0;
        for (const Nb &b : nb) {
          const double d2 = (b.u - o.u).squaredNorm();
          if (d2 > radius * radius || d2 < 1) continue;
          const double e = b.r.dot(n) - b.rho, c = std::abs(e) * std::sqrt(b.w), h = (it == 0 || c < 2 ? 1 : 2 / c), w = b.w * h;
          H += w * b.r * b.r.transpose(), g += w * b.rho * b.r;
          misfit += std::min(c, 5.0), sum += 1, ++near;
        }
        n = H.ldlt().solve(g);
      }
      const double c = n.normalized().dot(p.ray);
      p.n = near >= 4 && misfit < 2 * sum && c > 0.15 ? n : Vec3(Vec3::Zero());
    }
  }

  struct BaReport { int poses = 0, points = 0, residuals = 0, removed = 0, iterations = 0; double cost0 = 0, cost = 0; };
  // Poses of the last `window` keyframes and all points they see. Older keyframes that see those points take part, held softly where they are:
  // held firmly, they would hand on the scale of the map as if it were exact, and the stereo pair could not correct it.
  // everything: the whole map, in one thread and without the inertial states (six numbers per keyframe instead of fifteen). In their place:
  // where gravity was seen from each keyframe, and a loose tie between keyframes that follow each other, for stretches without points.
  BaReport adjust(int window, int iterations = 6, bool everything = false) {
    const bool inertial = this->inertial && !everything;
    typedef Eigen::Matrix<double, 6, 1> V6;
    const int K = (int)kfs.size(), first = std::max(1, K - window);  // keyframe 0 holds the world
    BaReport rep;
    if (K - first < 1) return rep;
    std::vector<int> ids;
    {
      std::vector<char> in(pts.size(), 0);
      for (int k = first; k < K; ++k)
        for (const Obs &o : kfs[k].obs)
          if (o.pt >= 0 && !in[o.pt] && !pts[o.pt].bad) in[o.pt] = 1, ids.push_back(o.pt);
    }
    rep.points = (int)ids.size();
    if (rep.points < 10 && !inertial) return rep;
    std::vector<int> slots(K, -1), order;  // keyframe -> place in the equations; and back
    {
      std::vector<int> shared(K, 0);
      for (int id : ids)
        for (auto &q : pts[id].seen) ++shared[q.first];
      std::vector<std::pair<int, int>> older;
      if (soft_p > 0)
        for (int k = 1; k < first; ++k)
          if (shared[k] >= 5 || (inertial && k == first - 1)) older.emplace_back(inertial && k == first - 1 ? -1000000 : -shared[k], k);  // the IMU ties the window to the one before it
      std::sort(older.begin(), older.end());
      if ((int)older.size() > soft_max) older.resize(soft_max);
      for (auto &q : older) order.push_back(q.second);
      std::sort(order.begin(), order.end());
      for (int k = first; k < K; ++k)
        if (!kfs[k].retired) order.push_back(k);  // (none in the window)
      for (size_t i = 0; i < order.size(); ++i) slots[order[i]] = (int)i;
    }
    rep.poses = (int)order.size();
    const int soft = (int)std::count_if(order.begin(), order.end(), [&](int k) { return k < first; }), nav0 = first - 1, navs = inertial ? K - nav0 : 0, at_nav = 6 * rep.poses, at_g = at_nav + 9 * navs;
    const int np = at_g + (inertial ? 2 : 0);
    std::vector<Preint> pre;  // from keyframe nav0 + i to the next
    for (int i = 0; i + 1 < navs; ++i) pre.emplace_back(kfs[nav0 + i + 1].imu, kfs[nav0 + i].bg, kfs[nav0 + i].ba, noise);
    std::vector<Eigen::Matrix<double, 9, 9>> weight;
    for (const Preint &p : pre) {
      Mat9 C = p.C;
      C.diagonal().array() += 1e-12;
      weight.push_back(C.ldlt().solve(Mat9::Identity()));
    }
    Vec9 nav_prior, nav_info;
    Mat3 Rg_prior = Rg;
    if (navs) {
      nav_prior << kfs[nav0].v, kfs[nav0].bg, kfs[nav0].ba;
      Vec9 k;
      k << Vec3::Constant(keep), Vec3::Constant(keep_b), Vec3::Constant(keep_b);
      nav_info = k.cwiseProduct(kfs[nav0].nav_var).cwiseMax(1e-12).cwiseInverse();
    }
    std::vector<Vec3> down;
    if (everything && this->inertial)
      for (int k : order) down.push_back(kfs[k].T.R.transpose() * gravity().normalized());
    std::vector<Pose> prior;
    for (int i = 0; i < soft; ++i) prior.push_back(kfs[order[i]].T);
    struct Tie { int a, b; Pose Z; double wp, wr; };
    std::vector<Tie> ties;
    if (tie > 0)
      for (int i = 0; i + 1 < soft; ++i) {
        const Pose &A = kfs[order[i]].T, &B = kfs[order[i + 1]].T;
        const double gap = order[i + 1] - order[i], d = (A.p - B.p).norm(), sp = tie * (0.003 + 0.01 * d), sr = tie * 0.001 * std::sqrt(gap);
        if (gap <= 5) ties.push_back({i, i + 1, A.inverse() * B, 1 / (sp * sp), 1 / (sr * sr)});
      }
    if (everything)
      for (int i = 0; i + 1 < rep.poses; ++i) {
        const Pose &A = kfs[order[i]].T, &B = kfs[order[i + 1]].T;
        // Where one camera was alone, only the inertial states knew the scale, and they are not here: keep the way as it was measured then.
        const bool alone = !pairs(order[i]) || !pairs(order[i + 1]);
        const double d = (A.p - B.p).norm(), sp = (alone ? 0.002 + 0.005 * d : 0.01 + 0.03 * d) + unseen(order[i], order[i + 1]), sr = alone ? 0.001 : 0.003;
        ties.push_back({i, i + 1, A.inverse() * B, 1 / (sp * sp), 1 / (sr * sr)});
      }
    const double huber = 1.5;  // sigmas
    struct Lin {  // one point's part of the normal equations
      double h = 0, b = 0;
      std::vector<std::pair<int, V6>> w;  // coupling with a pose
    };
    std::vector<Lin> lin(ids.size());
    Eigen::MatrixXd H(np, np);
    Eigen::VectorXd g(np);
    auto slot = [&](int k) { return slots[k]; };

    // Sums over the points, in parts that do not depend on the number of threads: the same result on every machine and every time.
    const int parts = everything ? 1 : 6, np6 = 6 * rep.poses;  // points only touch poses
    struct Part { Eigen::MatrixXd H; Eigen::VectorXd g; double cost; int residuals; };
    std::vector<Part> part(parts);
    auto split = [&](const std::function<void(Part &, size_t)> &one) {
      const auto work = [&](const cv::Range &q) {
        for (int i = q.start; i < q.end; ++i) {
          Part &P = part[i];
          P.H.setZero(np6, np6), P.g.setZero(np6), P.cost = 0, P.residuals = 0;
          for (size_t n = ids.size() * i / parts; n < ids.size() * (i + 1) / parts; ++n) one(P, n);
        }
      };
      if (parts == 1) work(cv::Range(0, 1));
      else cv::parallel_for_(cv::Range(0, parts), work, parts);
    };
    auto eliminate = [&](Eigen::MatrixXd &S, Eigen::VectorXd *r, double lam) {  // the points' distances, out of the lower half of S
      split([&](Part &P, size_t n) {
        const Lin &l = lin[n];
        const double hi = 1 / (l.h * (1 + lam) + 1e-9);
        for (auto &a : l.w) {
          const V6 ah = a.second * hi;
          P.g.segment<6>(6 * a.first) -= ah * l.b;
          for (auto &b : l.w)
            if (b.first <= a.first) P.H.block<6, 6>(6 * a.first, 6 * b.first).noalias() -= ah * b.second.transpose();
        }
      });
      for (Part &P : part) {
        S.topLeftCorner(np6, np6) += P.H;
        if (r) r->head(np6) += P.g;
      }
    };

    auto run = [&] {  // the cost, and the equations at the current values
      double cost = 0;
      rep.residuals = 0;
      H.setZero(), g.setZero();
      split([&](Part &sum, size_t n) {
        Eigen::MatrixXd &H = sum.H;
        Eigen::VectorXd &g = sum.g;
        double &cost = sum.cost;
        const Point &p = pts[ids[n]];
        const Pose &A = kfs[p.kf].T;
        const int sa = slot(p.kf);
        Lin &l = lin[n];
        l.h = 0, l.b = 0, l.w.clear();
        auto couple = [&](int s) -> V6 & {
          for (auto &q : l.w)
            if (q.first == s) return q.second;
          l.w.emplace_back(s, V6::Zero());
          return l.w.back().second;
        };
        for (auto &[k, i] : p.seen) {
          const Obs &o = kfs[k].obs[i];
          const Pose &T = kfs[k].T;
          const int sk = slot(k);
          const Mat3 Rt = T.R.transpose();
          const Vec3 d = A.p - T.p, q = Rt * (A.R * p.ray + p.rho * d);
          for (int c = 0; c < 2; ++c) {
            if (c == 0 ? k == p.kf : !o.stereo) continue;
            const Vec3 y = c ? right(q, p.rho) : q;
            Mat23 J;
            const Vec2 e = (rig.cam[c ? 1 : kfs[k].eye].project(y, &J) - (c ? o.ur : o.u)) / (c ? o.s * stereo_s : o.s);
            const double m = e.norm(), w = m <= huber ? 1 : huber / m;
            cost += m <= huber ? m * m : 2 * huber * m - huber * huber;
            ++sum.residuals;
            if (c) J = J * rig.T10.R;
            J /= c ? o.s * stereo_s : o.s;
            // derivatives by: rotation (right: R Exp(x)) and place of keyframe k, the same of the point's own keyframe, the inverse distance
            const Vec2 Jr = J * (Rt * d + (c ? Vec3(rig.T10.R.transpose() * rig.T10.p) : Vec3(Vec3::Zero())));
            Eigen::Matrix<double, 2, 6> Jk = Eigen::Matrix<double, 2, 6>::Zero(), Ja = Jk;
            if (k != p.kf) {
              Jk << J * hat(q), -p.rho * J * Rt;
              Ja << -J * Rt * A.R * hat(p.ray), p.rho * J * Rt;
            }
            l.h += w * Jr.squaredNorm(), l.b += w * Jr.dot(e);
            if (k == p.kf) continue;
            if (sk >= 0) {
              H.block<6, 6>(6 * sk, 6 * sk) += w * Jk.transpose() * Jk, g.segment<6>(6 * sk) += w * Jk.transpose() * e;
              couple(sk) += w * Jk.transpose() * Jr;
            }
            if (sa >= 0) {
              H.block<6, 6>(6 * sa, 6 * sa) += w * Ja.transpose() * Ja, g.segment<6>(6 * sa) += w * Ja.transpose() * e;
              couple(sa) += w * Ja.transpose() * Jr;
            }
            if (sk >= 0 && sa >= 0) {
              const Eigen::Matrix<double, 6, 6> X = w * Jk.transpose() * Ja;
              H.block<6, 6>(6 * sk, 6 * sa) += X, H.block<6, 6>(6 * sa, 6 * sk) += X.transpose();
            }
          }
        }
      });
      for (Part &P : part) H.topLeftCorner(np6, np6) += P.H, g.head(np6) += P.g, cost += P.cost, rep.residuals += P.residuals;
      for (int i = 0; i < soft; ++i) {
        const Pose &T = kfs[order[i]].T;
        const Eigen::AngleAxisd a(prior[i].R.transpose() * T.R);
        const Vec3 er = a.angle() * a.axis(), ep = T.p - prior[i].p;
        const double wr = 1 / (soft_r * soft_r), wp = 1 / (soft_p * soft_p);
        cost += wr * er.squaredNorm() + wp * ep.squaredNorm();
        H.diagonal().segment<3>(6 * i).array() += wr, H.diagonal().segment<3>(6 * i + 3).array() += wp;
        g.segment<3>(6 * i) += wr * er, g.segment<3>(6 * i + 3) += wp * ep;
      }
      for (size_t i = 0; i < down.size(); ++i) {  // gravity from here, within half a degree
        const Vec3 q = kfs[order[i]].T.R.transpose() * gravity().normalized(), e = q - down[i];
        const Mat3 J = hat(q);
        const double w = 1 / (0.01 * 0.01);
        cost += w * e.squaredNorm();
        H.block<3, 3>(6 * i, 6 * i) += w * J.transpose() * J, g.segment<3>(6 * i) += w * J.transpose() * e;
      }
      for (const Tie &e : ties) {
        const Pose &A = kfs[order[e.a]].T, &B = kfs[order[e.b]].T;
        const Mat3 At = A.R.transpose();
        const Vec3 er = Log(e.Z.R.transpose() * At * B.R), y = At * (B.p - A.p), ep = y - e.Z.p;
        cost += e.wr * er.squaredNorm() + e.wp * ep.squaredNorm();
        Eigen::Matrix<double, 6, 6> Ja = Eigen::Matrix<double, 6, 6>::Zero(), Jb = Ja;
        const Mat3 Ji = right_jacobian(er).inverse();
        Ja.block<3, 3>(0, 0) = -Ji * B.R.transpose() * A.R, Jb.block<3, 3>(0, 0) = Ji;
        Ja.block<3, 3>(3, 0) = hat(y), Ja.block<3, 3>(3, 3) = -At, Jb.block<3, 3>(3, 3) = At;
        Eigen::Matrix<double, 6, 1> w, er6;
        w << Vec3::Constant(e.wr), Vec3::Constant(e.wp);
        er6 << er, ep;
        const int a = 6 * e.a, b = 6 * e.b;
        H.block<6, 6>(a, a) += Ja.transpose() * w.asDiagonal() * Ja, H.block<6, 6>(b, b) += Jb.transpose() * w.asDiagonal() * Jb;
        const Eigen::Matrix<double, 6, 6> X = Ja.transpose() * w.asDiagonal() * Jb;
        H.block<6, 6>(a, b) += X, H.block<6, 6>(b, a) += X.transpose();
        g.segment<6>(a) += Ja.transpose() * w.cwiseProduct(er6), g.segment<6>(b) += Jb.transpose() * w.cwiseProduct(er6);
      }
      for (int i = 0; i < navs; ++i) {
        const int s = at_nav + 9 * i;
        const Keyframe &a = kfs[nav0 + i];
        if (i == 0) {
          Vec9 e;
          e << a.v, a.bg, a.ba;
          e -= nav_prior;
          cost += e.dot(nav_info.cwiseProduct(e));
          H.diagonal().segment<9>(s) += nav_info, g.segment<9>(s) += nav_info.cwiseProduct(e);
        }
        if (i + 1 == navs) break;
        const Keyframe &b = kfs[nav0 + i + 1];
        const Preint &p = pre[i];
        Mat9x15 Ja, Jb;
        Eigen::Matrix<double, 9, 3> Jg;
        const Vec9 e = p.residual(nav(nav0 + i), nav(nav0 + i + 1), gravity(), &Ja, &Jb, &Jg);
        const Mat9 &W = weight[i];
        cost += e.dot(W * e);
        // in terms of: pose of a, pose of b, rest of a, rest of b, gravity
        Eigen::Matrix<double, 9, 32> J;
        J << Ja.leftCols<6>() * lever(a.T, a.eye), Jb.leftCols<6>() * lever(b.T, b.eye), Ja.rightCols<9>(), Jb.rightCols<9>(), Jg * (9.81 * Rg * hat(Vec3::UnitZ())).leftCols<2>();
        const int at[5] = {slot(nav0 + i) < 0 ? -1 : 6 * slot(nav0 + i), 6 * slot(nav0 + i + 1), s, s + 9, at_g}, from[5] = {0, 6, 12, 21, 30}, len[5] = {6, 6, 9, 9, 2};
        const Eigen::Matrix<double, 9, 32> WJ = W * J;
        for (int x = 0; x < 5; ++x) {
          if (at[x] < 0) continue;
          g.segment(at[x], len[x]) += WJ.middleCols(from[x], len[x]).transpose() * e;
          for (int y = 0; y < 5; ++y)
            if (at[y] >= 0) H.block(at[x], at[y], len[x], len[y]) += J.middleCols(from[x], len[x]).transpose() * WJ.middleCols(from[y], len[y]);
        }
        const Vec3 db = b.bg - a.bg, da = b.ba - a.ba;  // the biases wander slowly
        const double wg = 1 / (noise.gyro_walk * noise.gyro_walk * std::max(p.dt, 1e-3)), wa = 1 / (noise.acc_walk * noise.acc_walk * std::max(p.dt, 1e-3));
        cost += wg * db.squaredNorm() + wa * da.squaredNorm();
        for (int c = 0; c < 6; ++c) {
          const int m = s + 3 + c, n = m + 9;
          const double w = c < 3 ? wg : wa, q = w * (c < 3 ? db[c] : da[c - 3]);
          H(m, m) += w, H(n, n) += w, H(m, n) -= w, H(n, m) -= w, g(m) -= q, g(n) += q;
        }
      }
      if (navs) {
        const Vec3 e = Log(Rg_prior.transpose() * Rg);
        for (int c = 0; c < 2; ++c) {
          const double w = 1 / std::max(1e-10, keep_g * g_var[c] + g_walk * g_walk * (kfs[K - 1].t - kfs[K - 2].t));
          cost += w * e[c] * e[c], H(at_g + c, at_g + c) += w, g(at_g + c) += w * e[c];
        }
      }
      return cost;
    };

    double lam = 1e-5, cost = run();
    rep.cost0 = cost;
    for (int it = 0; it < iterations; ++it) {
      Eigen::MatrixXd S = H;
      Eigen::VectorXd r = g;
      S.diagonal() += lam * H.diagonal() + Eigen::VectorXd::Constant(np, 1e-6);
      eliminate(S, &r, lam);
      const Eigen::VectorXd x = everything ? Eigen::VectorXd(-S.llt().solve(r)) : Eigen::VectorXd(-S.ldlt().solve(r));
      if (!x.allFinite()) break;
      std::vector<Pose> oldT;
      std::vector<Vec9> oldn;
      const Mat3 oldg = Rg;
      std::vector<double> oldr;
      for (int i = 0; i < rep.poses; ++i) {
        Pose &T = kfs[order[i]].T;
        oldT.push_back(T);
        const int s = 6 * i;
        T.R = orthonormal(T.R * Exp(x.segment<3>(s))), T.p += x.segment<3>(s + 3);
      }
      for (int i = 0; i < navs; ++i) {
        Keyframe &k = kfs[nav0 + i];
        Vec9 n;
        n << k.v, k.bg, k.ba;
        oldn.push_back(n);
        const int s = at_nav + 9 * i;
        k.v += x.segment<3>(s), k.bg += x.segment<3>(s + 3), k.ba += x.segment<3>(s + 6);
      }
      if (navs) Rg = orthonormal(Rg * Exp(Vec3(x(at_g), x(at_g + 1), 0)));
      double biggest = x.cwiseAbs().maxCoeff();
      for (size_t n = 0; n < ids.size(); ++n) {
        double b = lin[n].b;
        for (auto &a : lin[n].w) b += a.second.dot(x.segment<6>(6 * a.first));
        Point &p = pts[ids[n]];
        oldr.push_back(p.rho);
        p.rho = std::min(20.0, std::max(1e-4, p.rho - b / (lin[n].h * (1 + lam) + 1e-9)));
      }
      const double c = run();  // nearly every step is kept: its equations are needed next
      ++rep.iterations;
      if (c < cost) {
        const bool done = cost - c < 1e-4 * cost || biggest < 1e-6;
        cost = c, lam = std::max(lam * 0.1, 1e-9);
        if (done) break;
      } else {
        for (int i = 0; i < rep.poses; ++i) kfs[order[i]].T = oldT[i];
        for (int i = 0; i < navs; ++i) kfs[nav0 + i].v = oldn[i].head<3>(), kfs[nav0 + i].bg = oldn[i].segment<3>(3), kfs[nav0 + i].ba = oldn[i].tail<3>();
        Rg = oldg;
        for (size_t n = 0; n < ids.size(); ++n) pts[ids[n]].rho = oldr[n];
        lam *= 100;
        run();
        if (lam > 1e3) break;
      }
    }
    rep.cost = cost;
    if (navs) {  // how well the inertial states are known now
      Eigen::MatrixXd S = H;
      eliminate(S, nullptr, 0);
      S.diagonal().array() += 1e-9;
      const int a = 6 * slot(K - 1), cols = np - a;  // the newest pose, the inertial states and gravity: the last ones
      Eigen::MatrixXd P = Eigen::MatrixXd::Zero(np, np);
      P.rightCols(cols) = S.ldlt().solve(Eigen::MatrixXd(Eigen::MatrixXd::Identity(np, np).rightCols(cols)));
      for (int i = 0; i < navs; ++i) kfs[nav0 + i].nav_var = P.diagonal().segment<9>(at_nav + 9 * i).cwiseMax(0);
      for (int c = 0; c < 2; ++c) g_var[c] = std::max(0.0, P(at_g + c, at_g + c));
      const int b = at_nav + 9 * (navs - 1);
      last_P << P.block<6, 6>(a, a), P.block<6, 9>(a, b), P.block<9, 6>(b, a), P.block<9, 9>(b, b);
      Mat15 L = Mat15::Identity();
      L.block<6, 6>(0, 0) = lever(kfs[K - 1].T, kfs[K - 1].eye);
      last_P = L * last_P * L.transpose();
    }
    // what does not fit goes; the variance of each inverse distance is kept for the tracking
    for (size_t n = 0; n < ids.size(); ++n) {
      Point &p = pts[ids[n]];
      p.var = std::min(1.0, 1 / (lin[n].h + 1e-9));
      const auto seen = p.seen;
      for (auto &[k, i] : seen) {
        const Obs &o = kfs[k].obs[i];
        const Vec3 q = at(p, kfs[k].T);
        double e2 = k == p.kf ? 0 : ((rig.cam[kfs[k].eye].project(q) - o.u) / o.s).squaredNorm();
        if (o.stereo) e2 = std::max(e2, ((rig.cam[1].project(right(q, p.rho)) - o.ur) / o.s).squaredNorm());
        if (e2 > 9.21 || q.z() <= 0) {
          if (k == p.kf) {  // its first stereo match was wrong: without it the other views may still hold the point
            kfs[k].obs[i].stereo = false;
            if (p.seen.size() < 3) p.bad = true;
          } else {
            remove_obs(k, i);
          }
          ++rep.removed;
        }
      }
    }
    return rep;
  }
};
}  // namespace vs
