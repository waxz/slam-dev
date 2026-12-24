// The map: keyframes, and points seen from them. A point is a direction in its first keyframe and an inverse distance along it, so that a point
// at the horizon is as easy as one at arm's length. Local bundle adjustment with the stereo pair.
#pragma once
#include <algorithm>
#include <deque>
#include <map>
#include "patch.hpp"
#include "recording.hpp"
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
  Pose T;  // of camera 0 in the world
  Pyramid im;
  std::vector<Obs> obs;
};
struct Point {
  int id = 0, kf = 0;  // the keyframe it is a direction of
  Vec2 u;              // its pixel there
  Vec3 ray;
  double rho = 0.1, var = 1;  // inverse distance (1/m) and its variance
  std::vector<std::pair<int, int>> seen;  // (keyframe, index in its obs)
  int hits = 0, misses = 0, last = -1;    // frames in which it was matched / should have been; the last one
  int age = 0;                            // frames in a row
  bool bad = false;
};
struct Map {
  Rig rig;
  std::deque<Keyframe> kfs;
  std::deque<Point> pts;
  double soft_p = 0.05, soft_r = 0.005;  // m, rad: how far an older keyframe may be off, seen from the newest ones; 0: not at all
  int soft_max = 20;
  double stereo_s = 1;  // standard deviation of a pixel in the right camera, relative to one in the left

  // The point's direction in a camera at T, times its inverse distance (so nothing is divided by a distance).
  Vec3 at(const Point &p, const Pose &T) const {
    const Pose &A = kfs[p.kf].T;
    return T.R.transpose() * (A.R * p.ray + p.rho * (A.p - T.p));
  }
  Vec3 right(const Vec3 &q, double rho) const { return rig.T10.R * q + rho * rig.T10.p; }
  Vec3 world(const Point &p) const { return kfs[p.kf].T * (p.ray / p.rho); }
  void remove_obs(int kf, int i) {
    Obs &o = kfs[kf].obs[i];
    if (o.pt < 0) return;
    Point &p = pts[o.pt];
    p.seen.erase(std::remove(p.seen.begin(), p.seen.end(), std::make_pair(kf, i)), p.seen.end());
    if (p.kf == kf || p.seen.empty()) p.bad = true;
    o.pt = -1;
  }

  struct BaReport { int poses = 0, points = 0, residuals = 0, removed = 0, iterations = 0; double cost0 = 0, cost = 0; };
  // Poses of the last `window` keyframes and all points they see. Older keyframes that see those points take part, held softly where they are:
  // held firmly, they would hand on the scale of the map as if it were exact, and the stereo pair could not correct it.
  BaReport adjust(int window, int iterations = 6) {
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
    if (rep.points < 10) return rep;
    std::vector<int> slots(K, -1), order;  // keyframe -> place in the equations; and back
    {
      std::vector<int> shared(K, 0);
      for (int id : ids)
        for (auto &q : pts[id].seen) ++shared[q.first];
      std::vector<std::pair<int, int>> older;
      if (soft_p > 0)
        for (int k = 1; k < first; ++k)
          if (shared[k] >= 5) older.emplace_back(-shared[k], k);
      std::sort(older.begin(), older.end());
      if ((int)older.size() > soft_max) older.resize(soft_max);
      for (auto &q : older) order.push_back(q.second);
      std::sort(order.begin(), order.end());
      for (int k = first; k < K; ++k) order.push_back(k);
      for (size_t i = 0; i < order.size(); ++i) slots[order[i]] = (int)i;
    }
    rep.poses = (int)order.size();
    const int np = 6 * rep.poses, soft = rep.poses - (K - first);
    std::vector<Pose> prior;
    for (int i = 0; i < soft; ++i) prior.push_back(kfs[order[i]].T);
    const double huber = 1.5;  // sigmas
    struct Lin {  // one point's part of the normal equations
      double h = 0, b = 0;
      std::vector<std::pair<int, V6>> w;  // coupling with a pose
    };
    std::vector<Lin> lin(ids.size());
    Eigen::MatrixXd H(np, np);
    Eigen::VectorXd g(np);
    auto slot = [&](int k) { return slots[k]; };

    auto run = [&] {  // the cost, and the equations at the current values
      double cost = 0;
      rep.residuals = 0;
      H.setZero(), g.setZero();
      for (size_t n = 0; n < ids.size(); ++n) {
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
            const Vec2 e = (rig.cam[c].project(y, &J) - (c ? o.ur : o.u)) / (c ? o.s * stereo_s : o.s);
            const double m = e.norm(), w = m <= huber ? 1 : huber / m;
            cost += m <= huber ? m * m : 2 * huber * m - huber * huber;
            ++rep.residuals;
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
      }
      for (int i = 0; i < soft; ++i) {
        const Pose &T = kfs[order[i]].T;
        const Eigen::AngleAxisd a(prior[i].R.transpose() * T.R);
        const Vec3 er = a.angle() * a.axis(), ep = T.p - prior[i].p;
        const double wr = 1 / (soft_r * soft_r), wp = 1 / (soft_p * soft_p);
        cost += wr * er.squaredNorm() + wp * ep.squaredNorm();
        H.diagonal().segment<3>(6 * i).array() += wr, H.diagonal().segment<3>(6 * i + 3).array() += wp;
        g.segment<3>(6 * i) += wr * er, g.segment<3>(6 * i + 3) += wp * ep;
      }
      return cost;
    };

    double lam = 1e-5, cost = run();
    rep.cost0 = cost;
    for (int it = 0; it < iterations; ++it) {
      Eigen::MatrixXd S = H;
      Eigen::VectorXd r = g;
      S.diagonal() += lam * H.diagonal() + Eigen::VectorXd::Constant(np, 1e-6);
      for (Lin &l : lin) {
        const double hi = 1 / (l.h * (1 + lam) + 1e-9);
        for (auto &a : l.w) {
          r.segment<6>(6 * a.first) -= a.second * (hi * l.b);
          for (auto &b : l.w) S.block<6, 6>(6 * a.first, 6 * b.first) -= a.second * hi * b.second.transpose();
        }
      }
      const Eigen::VectorXd x = -S.ldlt().solve(r);
      if (!x.allFinite()) break;
      std::vector<Pose> oldT;
      std::vector<double> oldr;
      for (int i = 0; i < rep.poses; ++i) {
        Pose &T = kfs[order[i]].T;
        oldT.push_back(T);
        const int s = 6 * i;
        T.R = orthonormal(T.R * Exp(x.segment<3>(s))), T.p += x.segment<3>(s + 3);
      }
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
        for (size_t n = 0; n < ids.size(); ++n) pts[ids[n]].rho = oldr[n];
        lam *= 100;
        run();
        if (lam > 1e3) break;
      }
    }
    rep.cost = cost;
    // what does not fit goes; the variance of each inverse distance is kept for the tracking
    for (size_t n = 0; n < ids.size(); ++n) {
      Point &p = pts[ids[n]];
      p.var = 1 / (lin[n].h + 1e-9);
      const auto seen = p.seen;
      for (auto &[k, i] : seen) {
        const Obs &o = kfs[k].obs[i];
        const Vec3 q = at(p, kfs[k].T);
        double e2 = k == p.kf ? 0 : ((rig.cam[0].project(q) - o.u) / o.s).squaredNorm();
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
