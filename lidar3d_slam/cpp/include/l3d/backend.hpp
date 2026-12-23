// Back end: keyframes, loop candidates (radius / Scan Context), ICP
// verification, robust sparse pose-graph solve.
#pragma once
#include <Eigen/Sparse>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>

#include "frontend.hpp"

namespace l3d {

inline Params sub(const Params &p, const std::string &prefix) {
  Params q;
  for (auto &kv : p.num)
    if (kv.first.rfind(prefix, 0) == 0)
      q.num[kv.first.substr(prefix.size())] = kv.second;
  for (auto &kv : p.str)
    if (kv.first.rfind(prefix, 0) == 0)
      q.str[kv.first.substr(prefix.size())] = kv.second;
  return q;
}

// Polar max-height image (rings x sectors) of a keyframe cloud, plus its
// yaw-invariant ring key.
struct ScanContext {
  int nr, ns;
  double rmax, z_off;
  explicit ScanContext(const Params &p)
      : nr((int)p.get("n_ring", 20)), ns((int)p.get("n_sector", 60)),
        rmax(p.get("rmax", 25.0)), z_off(p.get("z_off", 2.0)) {}
  void compute(const Cloud &c, Eigen::MatrixXd &img,
               Eigen::VectorXd &key) const {
    img = Eigen::MatrixXd::Zero(nr, ns);
    for (const Vec3 &p : c) {
      const double r = std::hypot(p.x(), p.y());
      if (r >= rmax)
        continue;
      const int ri = std::min((int)(r / rmax * nr), nr - 1);
      double th = std::atan2(p.y(), p.x());
      if (th < 0)
        th += 2 * M_PI;
      const int si = std::min((int)(th / (2 * M_PI) * ns), ns - 1);
      img(ri, si) = std::max(img(ri, si), p.z() + z_off);
    }
    key = img.rowwise().mean();
  }
  // mean cosine distance of the aligned columns, minimised over column shifts
  // of b; returns (distance, shift)
  std::pair<double, int> distance(const Eigen::MatrixXd &a,
                                  const Eigen::MatrixXd &b) const {
    Eigen::VectorXd na(ns), nb(ns);
    for (int c = 0; c < ns; ++c) {
      na(c) = a.col(c).norm();
      nb(c) = b.col(c).norm();
    }
    double best = 2.0;
    int shift = 0;
    for (int s = 0; s < ns; ++s) {
      double sum = 0;
      int cnt = 0;
      for (int c = 0; c < ns; ++c) {
        const int cb =
            ((c - s) % ns + ns) %
            ns; // numpy roll(b, s): column c of the rolled b is b[:, c - s]
        if (na(c) > 0 && nb(cb) > 0) {
          sum += 1.0 - a.col(c).dot(b.col(cb)) / (na(c) * nb(cb));
          ++cnt;
        }
      }
      if (cnt < 0.3 * ns)
        continue;
      if (sum / cnt < best) {
        best = sum / cnt;
        shift = s;
      }
    }
    return {best, shift};
  }
};

struct RadiusDetector : IDetector {
  double radius, min_path;
  int max_cand;
  explicit RadiusDetector(const Params &p)
      : radius(p.get("radius", 6.0)), min_path(p.get("min_path", 40.0)),
        max_cand((int)p.get("max_cand", 2)) {}
  void add(const Keyframe &) override {}
  std::vector<std::pair<int, Mat4>>
  candidates(const Keyframe &kf, const std::vector<Keyframe> &kfs) override {
    std::vector<std::pair<double, int>> d;
    for (const auto &k : kfs)
      if (kf.path_len - k.path_len > min_path)
        d.emplace_back((trans(k.T_opt) - trans(kf.T_opt)).norm(), k.id);
    std::sort(d.begin(), d.end());
    std::vector<std::pair<int, Mat4>> out;
    for (int i = 0; i < (int)d.size() && i < max_cand; ++i)
      if (d[i].first < radius)
        out.emplace_back(d[i].second, inv(kfs[d[i].second].T_opt) * kf.T_opt);
    return out;
  }
};
L3D_REGISTER(IDetector, "radius", RadiusDetector);

// Place recognition by Scan Context: ring-key retrieval, then column-shift
// distance; gives a yaw guess.
struct ScanContextDetector : IDetector {
  ScanContext sc;
  double threshold, min_path;
  int n_retrieve, max_cand;
  std::map<int, Eigen::MatrixXd> imgs;
  std::map<int, Eigen::VectorXd> keys;
  explicit ScanContextDetector(const Params &p)
      : sc(p), threshold(p.get("threshold", 0.25)),
        min_path(p.get("min_path", 40.0)),
        n_retrieve((int)p.get("n_retrieve", 8)),
        max_cand((int)p.get("max_cand", 2)) {}
  void add(const Keyframe &kf) override {
    sc.compute(kf.cloud, imgs[kf.id], keys[kf.id]);
  }
  std::vector<std::pair<int, Mat4>>
  candidates(const Keyframe &kf, const std::vector<Keyframe> &kfs) override {
    std::vector<std::pair<double, int>> d;
    for (const auto &k : kfs)
      if (kf.path_len - k.path_len > min_path && keys.count(k.id))
        d.emplace_back((keys[k.id] - keys[kf.id]).norm(), k.id);
    std::sort(d.begin(), d.end());
    std::vector<std::tuple<double, int, int>> scored;
    for (int i = 0; i < (int)d.size() && i < n_retrieve; ++i) {
      auto [dist, shift] = sc.distance(imgs[kf.id], imgs[d[i].second]);
      if (dist < threshold)
        scored.emplace_back(dist, d[i].second, shift);
    }
    std::sort(scored.begin(), scored.end());
    std::vector<std::pair<int, Mat4>> out;
    for (int i = 0; i < (int)scored.size() && i < max_cand; ++i) {
      const double yaw = std::get<2>(scored[i]) * 2 * M_PI / sc.ns;
      out.emplace_back(std::get<1>(scored[i]),
                       makeT(rpyMat(0, 0, yaw), Vec3::Zero()));
    }
    return out;
  }
};
L3D_REGISTER(IDetector, "scancontext", ScanContextDetector);

// Position candidates first (the estimate says we are back), then
// place-recognition ones (it may be lost).
struct CombinedDetector : IDetector {
  RadiusDetector rad;
  ScanContextDetector scd;
  int max_cand;
  explicit CombinedDetector(const Params &p)
      : rad(sub(p, "radius.")), scd(sub(p, "sc.")),
        max_cand((int)p.get("max_cand", 3)) {}
  void add(const Keyframe &kf) override { scd.add(kf); }
  std::vector<std::pair<int, Mat4>>
  candidates(const Keyframe &kf, const std::vector<Keyframe> &kfs) override {
    std::vector<std::pair<int, Mat4>> out;
    for (auto *d : std::initializer_list<IDetector *>{&rad, &scd})
      for (auto &c : d->candidates(kf, kfs)) {
        bool seen = false;
        for (auto &o : out)
          seen |= o.first == c.first;
        if (!seen)
          out.push_back(c);
      }
    if ((int)out.size() > max_cand)
      out.resize(max_cand);
    return out;
  }
};
L3D_REGISTER(IDetector, "combined", CombinedDetector);

// Keyframes k-half..k+half merged in the frame of k through the front-end chain
// (locally consistent).
inline Cloud submap(const std::vector<Keyframe> &kfs, int k, int half,
                    double voxel) {
  const Mat4 Tk = inv(kfs[k].T_odom);
  Cloud all;
  for (int m = std::max(0, k - half);
       m < std::min<int>(kfs.size(), k + half + 1); ++m) {
    const Mat4 R = Tk * kfs[m].T_odom;
    for (const Vec3 &p : kfs[m].cloud)
      all.push_back(apply(R, p));
  }
  return voxel_centroid(all, voxel);
}

// Verify a loop candidate by ICP between submaps: overlap, median residual,
// translation degeneracy, bounded shift.
struct ICPVerifier : IVerifier {
  int half;
  double voxel, min_overlap, max_med, degen_ratio, max_shift,
      sigma_scale; // sigma_scale: loop edges are this much less certain than
                   // the registration claims (measured loop error on Newer
                   // College is 2x its sigma)
  PointToPlaneICP icp;
  struct Log {
    int i, j;
    bool ok;
    std::string why;
    double overlap, med;
  };
  std::vector<Log> log;
  static Params icp_params() {
    Params q;
    q.num = {{"max_iter", 12},   {"d0", 3.0}, {"d1", 1.5},
             {"d2", 0.8},        {"d3", 0.5}, {"planarity", 0.15},
             {"degen_remap", 0}, {"k", 10},   {"neigh_radius", 1.2}};
    return q;
  }
  explicit ICPVerifier(const Params &p)
      : half((int)p.get("half", 4)), voxel(p.get("voxel", 0.4)),
        sigma_scale(p.get("sigma_scale", 1.0)),
        min_overlap(p.get("min_overlap", 0.45)),
        max_med(p.get("max_med", 0.06)),
        degen_ratio(p.get("degen_ratio", 0.05)),
        max_shift(p.get("max_shift", 8.0)), icp(icp_params()) {}
  EdgePtr verify(const Keyframe &kf, const Keyframe &other, const Mat4 &T_init,
                 const std::vector<Keyframe> &kfs) override {
    Cloud src = submap(kfs, kf.id, half, voxel),
          tgt = submap(kfs, other.id, half, voxel);
    const CloudMap tgt_map(tgt);
    const KdTree &tree = tgt_map.kd;
    std::vector<Mat4> inits{T_init};
    if (trans(T_init).norm() < 1e-9)
      inits.push_back(
          makeT(rpyMat(0, 0, -toRpy(rot(T_init)).z()), Vec3::Zero()));
    bool have = false;
    MatchOut best;
    double best_ov = 0, best_score = -1e9;
    for (const Mat4 &T0 : inits) {
      MatchOut r = icp.match(src, T0, tgt_map);
      if (!r.ok)
        continue;
      int hit = 0;
      int idx[2];
      double d2[2];
      for (const Vec3 &q : src)
        hit += tree.knn(apply(r.T, q), 1, 0.09, idx, d2) > 0;
      const double ov = (double)hit / src.size(), score = ov - r.med;
      if (!have || score > best_score) {
        have = true;
        best = r;
        best_ov = ov;
        best_score = score;
      }
    }
    Log rec{kf.id, other.id, false, "", best_ov, best.med};
    if (!have) {
      rec.why = "no match";
      log.push_back(rec);
      return nullptr;
    }
    if (best_ov < min_overlap || best.med > max_med) {
      rec.why = "fitness";
      log.push_back(rec);
      return nullptr;
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(
        best.H.bottomRightCorner<3, 3>());
    if (es.eigenvalues()(0) < degen_ratio * es.eigenvalues()(2)) {
      rec.why = "degenerate";
      log.push_back(rec);
      return nullptr;
    }
    const Mat4 T_est = inv(other.T_opt) * kf.T_opt;
    if ((trans(best.T) - trans(T_est)).norm() > max_shift) {
      rec.why = "consistency";
      log.push_back(rec);
      return nullptr;
    }
    rec.ok = true;
    log.push_back(rec);
    auto e = std::make_shared<Edge>();
    e->i = other.id;
    e->j = kf.id;
    e->T = best.T;
    e->loop = true;
    const double f = (1 + 10 * best.med) * sigma_scale;
    e->sigma << 0.01 * f, 0.01 * f, 0.01 * f, 0.03 * f, 0.03 * f, 0.03 * f;
    return e;
  }
};
L3D_REGISTER(IVerifier, "icp", ICPVerifier);

inline Vec6 edge_residual(const Mat4 &Ti, const Mat4 &Tj, const Mat4 &Z,
                          const Vec6 &sigma) {
  Vec6 r;
  r.head<3>() = logSO3(rot(Z).transpose() * rot(Ti).transpose() * rot(Tj));
  r.tail<3>() = rot(Ti).transpose() * (trans(Tj) - trans(Ti)) - trans(Z);
  return r.cwiseQuotient(sigma);
}

// Levenberg-Marquardt on SE(3) poses (node 0 fixed): relative edges, gravity
// priors; per-edge robust weights (IRLS) when loss is "huber" or "cauchy";
// linear by default (verified loops; see the Python reference).
struct SparseLM : IOptimizer {
  std::string loss;
  double f_scale, gravity_sigma;
  int max_iter;
  explicit SparseLM(const Params &p)
      : loss(p.gets("loss", "linear")), f_scale(p.get("f_scale", 2.0)),
        gravity_sigma(p.get("gravity_sigma", 0.01)),
        max_iter((int)p.get("max_iter", 30)) {}
  double rho(double z2) const {
    if (loss == "cauchy")
      return f_scale * f_scale * std::log(1 + z2 / (f_scale * f_scale));
    if (loss == "huber")
      return z2 <= f_scale * f_scale
                 ? z2
                 : 2 * f_scale * std::sqrt(z2) - f_scale * f_scale;
    return z2;
  }
  double weight(double z2) const {
    if (loss == "cauchy")
      return 1.0 / (1 + z2 / (f_scale * f_scale));
    if (loss == "huber")
      return z2 <= f_scale * f_scale ? 1.0 : f_scale / std::sqrt(z2);
    return 1.0;
  }
  using Grav = std::vector<std::pair<int, Eigen::Vector2d>>;
  double cost(const std::vector<Mat4> &P, const std::vector<EdgePtr> &E,
              const Grav &G) const {
    double c = 0;
    for (auto &e : E)
      c += rho(edge_residual(P[e->i], P[e->j], e->T, e->sigma).squaredNorm());
    for (auto &[k, g] : G) {
      const Vec3 a = toRpy(rot(P[k]));
      c += ((a.head<2>() - g) / gravity_sigma).squaredNorm();
    }
    return c;
  }
  std::vector<Mat4> solve(std::vector<Mat4> P, const std::vector<EdgePtr> &E,
                          const Grav &G) const override {
    const int n = (int)P.size();
    if (n < 2)
      return P;
    const int m = 6 * (n - 1);
    double lambda = 1e-4, c0 = cost(P, E, G);
    const double eps = 1e-6;
    for (int it = 0; it < max_iter; ++it) {
      std::vector<Eigen::Triplet<double>> trip;
      Eigen::VectorXd b = Eigen::VectorXd::Zero(m);
      auto add_block =
          [&](int a, int c,
              const Eigen::MatrixXd &B) { // node a, node c (>=1 means free)
            if (a < 1 || c < 1)
              return;
            for (int r = 0; r < 6; ++r)
              for (int s = 0; s < 6; ++s)
                trip.emplace_back(6 * (a - 1) + r, 6 * (c - 1) + s, B(r, s));
          };
      for (auto &e : E) {
        const Vec6 r0 = edge_residual(P[e->i], P[e->j], e->T, e->sigma);
        Eigen::Matrix<double, 6, 6> Ji = Eigen::Matrix<double, 6, 6>::Zero(),
                                    Jj = Ji;
        for (int d = 0; d < 6; ++d) {
          Vec6 dv = Vec6::Zero();
          dv(d) = eps;
          Ji.col(d) =
              (edge_residual(perturb(P[e->i], dv), P[e->j], e->T, e->sigma) -
               r0) /
              eps;
          Jj.col(d) =
              (edge_residual(P[e->i], perturb(P[e->j], dv), e->T, e->sigma) -
               r0) /
              eps;
        }
        const double w = weight(r0.squaredNorm());
        add_block(e->i, e->i, w * Ji.transpose() * Ji);
        add_block(e->i, e->j, w * Ji.transpose() * Jj);
        add_block(e->j, e->i, w * Jj.transpose() * Ji);
        add_block(e->j, e->j, w * Jj.transpose() * Jj);
        if (e->i > 0)
          b.segment<6>(6 * (e->i - 1)) += w * Ji.transpose() * r0;
        if (e->j > 0)
          b.segment<6>(6 * (e->j - 1)) += w * Jj.transpose() * r0;
      }
      for (auto &[k, g] : G) {
        if (k < 1)
          continue;
        const Vec3 a0 = toRpy(rot(P[k]));
        const Eigen::Vector2d r0 = (a0.head<2>() - g) / gravity_sigma;
        Eigen::Matrix<double, 2, 6> J;
        for (int d = 0; d < 6; ++d) {
          Vec6 dv = Vec6::Zero();
          dv(d) = eps;
          J.col(d) =
              ((toRpy(rot(perturb(P[k], dv))).head<2>() - g) / gravity_sigma -
               r0) /
              eps;
        }
        Eigen::MatrixXd B = J.transpose() * J;
        add_block(k, k, B);
        b.segment<6>(6 * (k - 1)) += J.transpose() * r0;
      }
      Eigen::SparseMatrix<double> H(m, m);
      H.setFromTriplets(trip.begin(), trip.end());
      bool accepted = false;
      for (int tries = 0; tries < 10 && !accepted; ++tries) {
        Eigen::SparseMatrix<double> A = H;
        for (int d = 0; d < m; ++d)
          A.coeffRef(d, d) += lambda * std::max(H.coeff(d, d), 1e-9);
        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> ldlt(A);
        if (ldlt.info() != Eigen::Success) {
          lambda *= 10;
          continue;
        }
        const Eigen::VectorXd dx = -ldlt.solve(b);
        std::vector<Mat4> Q = P;
        for (int k = 1; k < n; ++k)
          Q[k] = perturb(P[k], dx.segment<6>(6 * (k - 1)));
        const double c1 = cost(Q, E, G);
        if (c1 < c0) {
          const double rel = (c0 - c1) / std::max(c0, 1e-12);
          P = Q;
          c0 = c1;
          lambda = std::max(lambda / 5, 1e-9);
          accepted = true;
          if (rel < 1e-9 || dx.cwiseAbs().maxCoeff() < 1e-8)
            return P;
        } else {
          lambda *= 5;
        }
      }
      if (!accepted)
        break;
    }
    return P;
  }
};
L3D_REGISTER(IOptimizer, "lm", SparseLM);

class PoseGraphBackend {
public:
  std::vector<Keyframe> kfs;
  std::vector<EdgePtr> edges, loops, pending, dropped;
  std::unique_ptr<IDetector> detector;
  std::unique_ptr<IVerifier> verifier;
  std::unique_ptr<IOptimizer> optimizer;
  Mat4 correction = Mat4::Identity();
  int window;
  double tol_t, tol_r, st0, st1, sr0, sr1, max_loop_chi, chain_gate, drift_rate,
      rot_rate;
  int n_dropped_chain = 0, n_dropped_chi = 0;
  bool use_gravity;

  explicit PoseGraphBackend(const Params &p)
      : window((int)p.get("confirm_window", 4)),
        tol_t(p.get("confirm_tol_t", 0.6)), tol_r(p.get("confirm_tol_r", 0.06)),
        st0(p.get("odom_sigma_t0", 0.02)), st1(p.get("odom_sigma_t1", 0.01)),
        sr0(p.get("odom_sigma_r0", 0.004)), sr1(p.get("odom_sigma_r1", 0.01)),
        max_loop_chi(p.get("max_loop_chi", 4.0)),
        chain_gate(p.get("chain_gate", 5.0)),
        drift_rate(p.get("drift_rate", 0.03)),
        rot_rate(p.get("rot_rate", 3e-4)),
        use_gravity(p.get("use_gravity", 1) != 0) {
    detector = Registry<IDetector>::get().build(p.gets("detector", "combined"),
                                                sub(p, "det."));
    verifier = Registry<IVerifier>::get().build(p.gets("verifier", "icp"),
                                                sub(p, "ver."));
    optimizer = Registry<IOptimizer>::get().build(p.gets("optimizer", "lm"),
                                                  sub(p, "opt."));
  }

  const Keyframe &add_keyframe(int frame_index, double stamp,
                               const Mat4 &T_odom, Cloud cloud,
                               std::optional<Eigen::Vector2d> grav) {
    Keyframe kf;
    kf.id = (int)kfs.size();
    kf.frame_index = frame_index;
    kf.stamp = stamp;
    kf.T_odom = T_odom;
    kf.T_opt = correction * T_odom;
    kf.cloud = std::move(cloud);
    kf.gravity = grav;
    if (!kfs.empty()) {
      const Keyframe &prev = kfs.back();
      const Mat4 rel = inv(prev.T_odom) * T_odom;
      const double d = trans(rel).norm(), a = logSO3(rot(rel)).norm();
      kf.path_len = prev.path_len + d;
      auto e = std::make_shared<Edge>();
      e->i = prev.id;
      e->j = kf.id;
      e->T = rel;
      const double sr = std::max(sr0, sr1 * a), stt = std::max(st0, st1 * d);
      e->sigma << sr, sr, sr, stt, stt, stt;
      edges.push_back(e);
    }
    kfs.push_back(std::move(kf));
    const Keyframe &k = kfs.back();
    detector->add(k);
    const size_t before = loops.size();
    search(k);
    if (loops.size() > before)
      optimize();
    return kfs.back();
  }

  bool consistent(const Edge &a, const Edge &b) const {
    const Mat4 rel_i = inv(kfs[a.i].T_odom) * kfs[b.i].T_odom,
               rel_j = inv(kfs[a.j].T_odom) * kfs[b.j].T_odom;
    const Mat4 err = inv(a.T) * (rel_i * b.T * inv(rel_j));
    return trans(err).norm() < tol_t && logSO3(rot(err)).norm() < tol_r;
  }
  void search(const Keyframe &kf) {
    for (auto &[j, T_init] : detector->candidates(kf, kfs)) {
      EdgePtr e = verifier->verify(kf, kfs[j], T_init, kfs);
      if (!e)
        continue;
      std::vector<EdgePtr> ok;
      for (auto &p : pending)
        if (std::abs(p->i - e->i) <= window &&
            std::abs(p->j - e->j) <= window && (p->i != e->i || p->j != e->j) &&
            consistent(*e, *p))
          ok.push_back(p);
      pending.push_back(e);
      if (!ok.empty()) {
        ok.insert(ok.begin(), e);
        for (auto &c : ok)
          if (std::find(loops.begin(), loops.end(), c) == loops.end())
            loops.push_back(c);
      }
    }
  }
  // Is the loop's correction within what the odometry chain between its
  // endpoints could have drifted by?
  bool chain_ok(const Edge &e) const {
    const int lo = std::min(e.i, e.j), hi = std::max(e.i, e.j);
    double st2 = 0, sr2 = 0, path = 0;
    for (auto &c : edges)
      if (!c->loop && c->i >= lo && c->i < hi) {
        st2 += c->sigma(3) * c->sigma(3);
        sr2 += c->sigma(0) * c->sigma(0);
        path += trans(c->T).norm();
      }
    // random part (sum of the edge variances) plus a systematic part
    // proportional to the distance travelled
    const double bt = chain_gate * std::sqrt(st2) + drift_rate * path,
                 br = chain_gate * std::sqrt(sr2) + rot_rate * path;
    const Mat4 err = inv(inv(kfs[e.i].T_odom) * kfs[e.j].T_odom) * e.T;
    return trans(err).norm() < bt && logSO3(rot(err)).norm() < br;
  }
  void optimize() {
    for (auto it = loops.begin(); it != loops.end();) {
      if (!chain_ok(**it)) {
        dropped.push_back(*it);
        ++n_dropped_chain;
        it = loops.erase(it);
      } else {
        ++it;
      }
    }
    std::vector<std::pair<int, Eigen::Vector2d>> grav;
    if (use_gravity)
      for (auto &k : kfs)
        if (k.gravity)
          grav.emplace_back(k.id, *k.gravity);
    std::vector<Mat4> base, now;
    for (auto &k : kfs)
      base.push_back(k.T_opt);
    for (int round = 0; round < 4;
         ++round) { // solve, drop the worst loop the rest of the graph
                    // contradicts, repeat
      std::vector<EdgePtr> all = edges;
      all.insert(all.end(), loops.begin(), loops.end());
      now = optimizer->solve(base, all, grav);
      int worst = -1;
      double wchi = 0;
      for (int a = 0; a < (int)loops.size(); ++a) {
        const double chi =
            std::sqrt(edge_residual(now[loops[a]->i], now[loops[a]->j],
                                    loops[a]->T, loops[a]->sigma)
                          .squaredNorm() /
                      6);
        if (chi > wchi) {
          wchi = chi;
          worst = a;
        }
      }
      if (worst < 0 || wchi < max_loop_chi)
        break;
      dropped.push_back(loops[worst]);
      ++n_dropped_chi;
      loops.erase(loops.begin() + worst);
    }
    for (size_t k = 0; k < kfs.size(); ++k)
      kfs[k].T_opt = now[k];
    correction = kfs.back().T_opt * inv(kfs.back().T_odom);
  }
  void finalize() {
    if (!loops.empty())
      optimize();
  }
};
} // namespace l3d
