// Scan matchers behind one interface, chosen at run time with --matcher NAME.
//
// Every place the front end registers a scan (the main match, the odometry heading check, the constant-velocity seed
// check, rescue, the basin test) calls IScanMatcher::match, so a matcher swapped in gets the same predictions, priors,
// checks and map as the default one, and its effect on the whole SLAM can be measured on its own.
//
//   ct          continuous-time Gauss-Newton on the sweep's begin and end poses (b, e), GICP or point-to-line
//               chosen by the measured range noise, priors b = anchor (continuity) and inv(b) e = du (odometry).
//               The default; its output is the front end's output before this interface existed
//   ct-p2l      the same, point-to-line residuals only
//   ct-gicp     the same, GICP residuals only
//   icp-p2l     single-pose ICP (the sweep deskewed with the predicted motion, e = b + du): point-to-line residuals,
//               a Geman-McClure kernel whose scale adapts to the observed prediction error (KISS-ICP), a prior on the
//               predicted pose with the odometry's uncertainty
//   icp-symm    the same, symmetric residuals (Rusinkiewicz 2019): the map's and the scan's normals together
//   icp-p2c     the same, point-to-centroid residuals (the map block's mean; isotropic, no normals)
//   csm+ct      correlative search first (Olson 2009): scan points scored against the map's lines over a window in
//               x, y and heading, coarse then fine; the best pose seeds ct when it scores clearly better than the
//               prediction. Finds a pose a bad seed puts outside the local basin
//   ceres-p2l   (built with -DWITH_CERES=ON) single-pose point-to-line solved by Ceres with a Huber loss and the same
//               pose prior: a reference solver for icp-p2l
//
// Adding a matcher: implement IScanMatcher, add it to make_matcher and to the list above.
#pragma once
// included by ct_frontend.cpp inside its anonymous namespace, after its standard and Ceres headers

struct MatchReq {
  VoxelMap* map;
  const float* r;                   // ranges, N beams
  const std::vector<double>* ang;   // beam angles
  const std::vector<double>* frac;  // beam time as a fraction of the interval to the next stamp
  int N;
  const Params* P;
  Pose anchor;  // the previous sweep's end pose (continuity prior on b)
  Pose du;      // odometry motion over the interval (prior on inv(b) e)
  Pose b, e;    // initial guess
  int mode;     // ct: 0 point-to-line, 1 GICP
  double dts;   // interval length (s)
  bool weak_odom;
  // the odometry increment's information (3x3, row-major; body frame at b: along, sideways, heading), or null: the
  // diagonal noise model. Only the ct matchers use it; the others keep their own odometry prior.
  const double* odom_info = nullptr;
};

class IScanMatcher {
 public:
  virtual ~IScanMatcher() = default;
  virtual const char* name() const = 0;
  virtual RegOut match(const MatchReq& q, std::vector<double>& absr) = 0;
  virtual std::string stats() const { return ""; }  // extra JSON fields (", \"key\": value"), may be empty
};

// ------------------------------------------------------------------------------------------------------------ ct
class CtMatcher : public IScanMatcher {
 public:
  explicit CtMatcher(int force_mode = -1) : force_(force_mode) {}
  const char* name() const override { return force_ < 0 ? "ct" : force_ == 0 ? "ct-p2l" : "ct-gicp"; }
  RegOut match(const MatchReq& q, std::vector<double>& absr) override {
    return register_scan(*q.map, q.r, *q.ang, *q.frac, q.N, *q.P, q.anchor, q.du, q.b, q.e, absr,
                         force_ < 0 ? q.mode : force_, q.dts, q.weak_odom, q.odom_info);
  }

 private:
  int force_;
};

// ------------------------------------------------------------------------------------------- shared helpers
namespace mt {

// The sweep in the frame of its begin pose, deskewed with the predicted in-sweep motion (b -> e)
inline void body_points(const MatchReq& q, std::vector<double>& px, std::vector<double>& py, std::vector<int>& beam) {
  const Pose rel = comp(inv(q.b), q.e);
  px.clear(), py.clear(), beam.clear();
  for (int j = 0; j < q.N; j += q.P->stride) {
    const double rj = q.r[j];
    if (!std::isfinite(rj) || rj < q.P->rmin || rj > q.P->rmax) continue;
    const double s = q.P->deskew ? (*q.frac)[j] : 0.0;
    const double th = s * rel.t + (*q.ang)[j];
    px.push_back(s * rel.x + rj * std::cos(th));
    py.push_back(s * rel.y + rj * std::sin(th));
    beam.push_back(j);
  }
}

// Odometry-derived sigmas of the predicted pose (as ct's odometry prior); weak when the odometry is not trusted
inline void pose_sigmas(const MatchReq& q, double& st, double& sr) {
  const Params& P = *q.P;
  const bool trust = P.odom_prior && !q.weak_odom;
  st = trust ? std::max(P.sig_lon_a + P.sig_lon_b * std::fabs(q.du.x), P.sig_lat) : 0.05;
  sr = trust ? P.sig_rot_a + P.sig_rot_b * std::fabs(q.du.t) : 0.05;
  if (trust && P.odom_tau > 0 && q.dts > 0) sr = std::hypot(sr, P.odom_tau * std::fabs(q.du.t) / q.dts);
}

inline bool solve3(double A[3][3], const double g[3], double x[3]) {
  const double a = A[0][0], b = A[0][1], c = A[0][2], d = A[1][1], e = A[1][2], f = A[2][2];
  const double det = a * (d * f - e * e) - b * (b * f - c * e) + c * (b * e - c * d);
  if (!(std::fabs(det) > 1e-18)) return false;
  const double i00 = d * f - e * e, i01 = c * e - b * f, i02 = b * e - c * d, i11 = a * f - c * c, i12 = b * c - a * e,
               i22 = a * d - b * b;
  x[0] = (i00 * g[0] + i01 * g[1] + i02 * g[2]) / det;
  x[1] = (i01 * g[0] + i11 * g[1] + i12 * g[2]) / det;
  x[2] = (i02 * g[0] + i12 * g[1] + i22 * g[2]) / det;
  return true;
}

// fill RegOut's information fields from the scan's 3x3 information (pose x, y, heading)
inline void finish_info(RegOut& o, double H[3][3]) {
  for (int a = 0; a < 3; ++a)
    for (int b = 0; b < 3; ++b) o.H[a][b] = H[a][b];
  double ev[3];
  eig3(H, ev);
  o.eig_min = ev[0], o.eig_max = ev[2];
  const double t11 = H[0][0], t12 = H[0][1], t22 = H[1][1];
  const double dsc = std::sqrt(std::max(0.25 * (t11 - t22) * (t11 - t22) + t12 * t12, 0.0));
  o.tratio = o.tratio_n = (0.5 * (t11 + t22) - dsc) / std::max(0.5 * (t11 + t22) + dsc, 1e-12);
}

}  // namespace mt

// -------------------------------------------------------------------------------------------- single-pose ICP
class IcpMatcher : public IScanMatcher {
 public:
  enum Kind { P2L, SYMM, P2C };
  explicit IcpMatcher(Kind k) : k_(k) {}
  const char* name() const override { return k_ == P2L ? "icp-p2l" : k_ == SYMM ? "icp-symm" : "icp-p2c"; }
  std::string stats() const override {
    char b[96];
    std::snprintf(b, sizeof(b), ", \"icp_sigma_cm\": %.2f", 100 * sigma_);
    return b;
  }

  RegOut match(const MatchReq& q, std::vector<double>& absr) override {
    const Params& P = *q.P;
    mt::body_points(q, px_, py_, beam_);
    const int M = (int)px_.size();
    if (k_ == SYMM) scan_normals(q);
    double st, sr;
    mt::pose_sigmas(q, st, sr);
    const Pose pred = q.b;
    Pose b = q.b;
    // adaptive threshold (KISS-ICP): 3 sigma of the prediction errors seen so far, never below 5 cm
    const double thr = std::max(3.0 * sigma_, 0.05);
    const double ks = thr / 3;  // kernel scale
    RegOut o;
    double Hs[3][3] = {};
    int it = 0, ncorr = 0;
    double chi2 = 0;
    for (it = 0; it < P.iters; ++it) {
      double H[3][3] = {}, g[3] = {};
      std::memset(Hs, 0, sizeof(Hs));
      absr.clear();
      ncorr = 0, chi2 = 0;
      const double c = std::cos(b.t), s = std::sin(b.t);
      for (int k = 0; k < M; ++k) {
        const double X = b.x + c * px_[k] - s * py_[k], Y = b.y + s * px_[k] + c * py_[k];
        const double dXt = -s * px_[k] - c * py_[k], dYt = c * px_[k] - s * py_[k];
        const Line& L = q.map->line(X, Y);
        if (k_ == P2C ? !L.cov : !L.ok) continue;
        auto add = [&](double nx, double ny, double res) {  // one scalar residual along (nx, ny)
          if (std::fabs(res) > thr) return false;
          const double w = 1.0 / ((1 + res * res / (ks * ks)) * (1 + res * res / (ks * ks)));  // Geman-McClure
          const double J[3] = {nx, ny, nx * dXt + ny * dYt};
          for (int a = 0; a < 3; ++a) {
            g[a] += w * J[a] * res;
            for (int bb = 0; bb < 3; ++bb) H[a][bb] += w * J[a] * J[bb], Hs[a][bb] += J[a] * J[bb];
          }
          chi2 += w * res * res;
          absr.push_back(std::fabs(res));
          return true;
        };
        bool used = false;
        if (k_ == P2L) {
          used = add(L.nx, L.ny, L.nx * (X - L.mx) + L.ny * (Y - L.my));
        } else if (k_ == SYMM) {
          // symmetric: the residual along the sum of the map's and the scan's normal (both unit, same side)
          double sx = c * snx_[k] - s * sny_[k], sy = s * snx_[k] + c * sny_[k];
          if (snx_[k] == 0 && sny_[k] == 0) sx = L.nx, sy = L.ny;
          if (sx * L.nx + sy * L.ny < 0) sx = -sx, sy = -sy;
          double nx = L.nx + sx, ny = L.ny + sy;
          const double nn = std::hypot(nx, ny);
          if (nn < 1e-6) continue;
          nx /= nn, ny /= nn;
          used = add(nx, ny, nx * (X - L.mx) + ny * (Y - L.my));
        } else {
          const double ex = X - L.mx, ey = Y - L.my;
          if (std::hypot(ex, ey) <= thr) { used = add(1, 0, ex); add(0, 1, ey); }
        }
        ncorr += used;
      }
      // prior on the predicted pose (odometry uncertainty), in the predicted pose's frame
      {
        const double cp = std::cos(pred.t), sp = std::sin(pred.t);
        const double dx = b.x - pred.x, dy = b.y - pred.y;
        const double rl = cp * dx + sp * dy, rt = -sp * dx + cp * dy, rr = wrap(b.t - pred.t);
        const double Jl[3] = {cp, sp, 0}, Jt[3] = {-sp, cp, 0}, Jr[3] = {0, 0, 1};
        const double wt = 1 / (st * st), wr = 1 / (sr * sr);
        for (int a = 0; a < 3; ++a) {
          g[a] += wt * (Jl[a] * rl + Jt[a] * rt) + wr * Jr[a] * rr;
          for (int bb = 0; bb < 3; ++bb) H[a][bb] += wt * (Jl[a] * Jl[bb] + Jt[a] * Jt[bb]) + wr * Jr[a] * Jr[bb];
        }
      }
      if (ncorr < 10) { ncorr = 0; break; }
      double dx[3], mg[3] = {-g[0], -g[1], -g[2]};
      if (!mt::solve3(H, mg, dx)) { ncorr = 0; break; }
      b = {b.x + dx[0], b.y + dx[1], wrap(b.t + dx[2])};
      if (std::max({std::fabs(dx[0]), std::fabs(dx[1]), std::fabs(dx[2])}) < P.tol) { ++it; break; }
    }
    o.ncorr = ncorr, o.it = it, o.chi2 = chi2;
    o.b = ncorr > 0 ? b : q.b;
    o.e = comp(o.b, comp(inv(q.b), q.e));
    if (!absr.empty()) {
      o.inl = 0;
      for (double v : absr) o.inl += (v < 0.03);
      o.inl /= std::max(q.N, 1);
      std::vector<double> tmp = absr;
      std::nth_element(tmp.begin(), tmp.begin() + tmp.size() / 2, tmp.end());
      o.kappa = std::max(1.4826 * tmp[tmp.size() / 2], P.kappa_min);
    }
    mt::finish_info(o, Hs);
    if (ncorr > 0) {  // the prediction error feeds the adaptive threshold
      const double dev = std::hypot(o.b.x - pred.x, o.b.y - pred.y) + 10.0 * std::fabs(wrap(o.b.t - pred.t));
      sum_dev2_ += dev * dev, ++n_dev_;
      sigma_ = std::sqrt(sum_dev2_ / n_dev_);
    }
    return o;
  }

 private:
  void scan_normals(const MatchReq& q) {  // from the neighbouring beams' points (PCA of 5)
    const int M = (int)px_.size();
    snx_.assign(M, 0), sny_.assign(M, 0);
    for (int k = 2; k + 2 < M; ++k) {
      if (beam_[k + 2] - beam_[k - 2] > 4 * q.P->stride) continue;
      double mx = 0, my = 0;
      for (int d = -2; d <= 2; ++d) mx += px_[k + d], my += py_[k + d];
      mx /= 5, my /= 5;
      double cxx = 0, cxy = 0, cyy = 0, ext = 0;
      for (int d = -2; d <= 2; ++d) {
        const double ax = px_[k + d] - mx, ay = py_[k + d] - my;
        cxx += ax * ax, cxy += ax * ay, cyy += ay * ay;
        ext = std::max(ext, std::hypot(ax, ay));
      }
      if (ext > 0.3) continue;  // a jump between surfaces
      const double tr = cxx + cyy, dt = cxx * cyy - cxy * cxy;
      const double l0 = 0.5 * tr - std::sqrt(std::max(0.25 * tr * tr - dt, 0.0));
      double nx = cxy, ny = l0 - cxx;
      if (std::hypot(nx, ny) < 1e-12) nx = l0 - cyy, ny = cxy;
      const double nn = std::hypot(nx, ny);
      if (nn < 1e-12) continue;
      snx_[k] = nx / nn, sny_[k] = ny / nn;
    }
  }

  Kind k_;
  std::vector<double> px_, py_, snx_, sny_;
  std::vector<int> beam_;
  double sigma_ = 0.1, sum_dev2_ = 0;
  long n_dev_ = 0;
};

// ------------------------------------------------------------------------------------------- correlative + ct
class CsmMatcher : public IScanMatcher {
 public:
  const char* name() const override { return "csm+ct"; }
  std::string stats() const override {
    char b[128];
    std::snprintf(b, sizeof(b), ", \"csm_searches\": %ld, \"csm_moved\": %ld, \"csm_max_move_cm\": %.1f", n_, moved_,
                  100 * max_move_);
    return b;
  }

  RegOut match(const MatchReq& q, std::vector<double>& absr) override {
    const Params& P = *q.P;
    mt::body_points(q, px_, py_, beam_);
    ++n_;
    // coarse: the window around the prediction; fine: around the coarse best. Scores: Gaussian closeness of the scan
    // points to the map's lines, times a weak prior on the move from the prediction
    Pose best{0, 0, 0};
    const double s0 = score(q, {0, 0, 0}, 0.05);
    double sb = -1;
    search(q, {0, 0, 0}, P.csm_win, P.csm_step, P.csm_deg, 1.0, 0.05, best, sb);
    const Pose coarse = best;
    search(q, coarse, P.csm_step, 0.01, 1.0, 0.25, 0.03, best, sb);
    MatchReq z = q;
    if (std::hypot(best.x, best.y) > 1e-9 || std::fabs(best.t) > 1e-12) {
      const double sbest = score(q, best, 0.05);
      if (sbest > P.csm_gain * s0) {
        // move the seed and the continuity anchor rigidly by the found correction (as the heading search does)
        const Pose nb = comp(q.b, best);
        const Pose T = comp(nb, inv(q.b));
        z.b = nb, z.e = comp(T, q.e), z.anchor = comp(T, q.anchor);
        ++moved_;
        max_move_ = std::max(max_move_, std::hypot(best.x, best.y));
      }
    }
    return register_scan(*z.map, z.r, *z.ang, *z.frac, z.N, P, z.anchor, z.du, z.b, z.e, absr, z.mode, z.dts,
                         z.weak_odom);
  }

 private:
  // score of the scan at the predicted pose moved by d (body frame of the prediction)
  double score(const MatchReq& q, const Pose& d, double sig) {
    const Pose p = comp(q.b, d);
    const double c = std::cos(p.t), s = std::sin(p.t), w = -0.5 / (sig * sig);
    double sc = 0;
    for (size_t k = 0; k < px_.size(); k += 2) {
      const double X = p.x + c * px_[k] - s * py_[k], Y = p.y + s * px_[k] + c * py_[k];
      const Line& L = q.map->line(X, Y);
      if (!L.ok) continue;
      const double res = L.nx * (X - L.mx) + L.ny * (Y - L.my);
      sc += std::exp(w * res * res);
    }
    return sc;
  }
  void search(const MatchReq& q, const Pose& c0, double win, double step, double wdeg, double sdeg, double sig,
              Pose& best, double& sbest) {
    const int K = (int)std::round(win / step), R = (int)std::round(wdeg / sdeg);
    const double sw = q.P->csm_win;  // the prior on the move: weak, the window's size
    for (int a = -R; a <= R; ++a)
      for (int ix = -K; ix <= K; ++ix)
        for (int iy = -K; iy <= K; ++iy) {
          const Pose d{c0.x + ix * step, c0.y + iy * step, c0.t + a * sdeg * M_PI / 180};
          const double sc = score(q, d, sig) * std::exp(-0.5 * (d.x * d.x + d.y * d.y) / (sw * sw));
          if (sc > sbest) sbest = sc, best = d;
        }
  }

  std::vector<double> px_, py_;
  std::vector<int> beam_;
  long n_ = 0, moved_ = 0;
  double max_move_ = 0;
};

#ifdef CT_WITH_CERES
// ------------------------------------------------------------------------------------- Ceres point-to-line
class CeresMatcher : public IScanMatcher {
 public:
  const char* name() const override { return "ceres-p2l"; }
  RegOut match(const MatchReq& q, std::vector<double>& absr) override {
    const Params& P = *q.P;
    mt::body_points(q, px_, py_, beam_);
    double st, sr;
    mt::pose_sigmas(q, st, sr);
    double x[3] = {q.b.x, q.b.y, q.b.t};
    RegOut o;
    // correspondences re-found a few times (outer loop), each solved by Ceres
    for (int outer = 0; outer < 4; ++outer) {
      ceres::Problem prob;
      const double c = std::cos(x[2]), s = std::sin(x[2]);
      int nc = 0;
      for (size_t k = 0; k < px_.size(); ++k) {
        const double X = x[0] + c * px_[k] - s * py_[k], Y = x[1] + s * px_[k] + c * py_[k];
        const Line& L = q.map->line(X, Y);
        if (!L.ok) continue;
        if (std::fabs(L.nx * (X - L.mx) + L.ny * (Y - L.my)) > (outer == 0 ? P.gate0 : 0.1)) continue;
        prob.AddResidualBlock(new ceres::AutoDiffCostFunction<P2L, 1, 3>(new P2L(px_[k], py_[k], L)),
                              new ceres::HuberLoss(0.02), x);
        ++nc;
      }
      if (nc < 10) break;
      prob.AddResidualBlock(new ceres::AutoDiffCostFunction<Prior, 3, 3>(new Prior(q.b, st, sr)), nullptr, x);
      ceres::Solver::Options opt;
      opt.linear_solver_type = ceres::DENSE_QR;
      opt.max_num_iterations = 10;
      opt.num_threads = 1;
      ceres::Solver::Summary sum;
      ceres::Solve(opt, &prob, &sum);
      o.ncorr = nc, o.it += (int)sum.iterations.size(), o.chi2 = 2 * sum.final_cost;
    }
    o.b = {x[0], x[1], wrap(x[2])};
    o.e = comp(o.b, comp(inv(q.b), q.e));
    // residuals and information at the result
    absr.clear();
    double Hs[3][3] = {};
    const double c = std::cos(o.b.t), s = std::sin(o.b.t);
    for (size_t k = 0; k < px_.size(); ++k) {
      const double X = o.b.x + c * px_[k] - s * py_[k], Y = o.b.y + s * px_[k] + c * py_[k];
      const Line& L = q.map->line(X, Y);
      if (!L.ok) continue;
      const double res = L.nx * (X - L.mx) + L.ny * (Y - L.my);
      if (std::fabs(res) > 0.1) continue;
      absr.push_back(std::fabs(res));
      const double J[3] = {L.nx, L.ny, L.nx * (-s * px_[k] - c * py_[k]) + L.ny * (c * px_[k] - s * py_[k])};
      for (int a = 0; a < 3; ++a)
        for (int bb = 0; bb < 3; ++bb) Hs[a][bb] += J[a] * J[bb];
    }
    if (!absr.empty()) {
      o.inl = 0;
      for (double v : absr) o.inl += (v < 0.03);
      o.inl /= std::max(q.N, 1);
      std::vector<double> tmp = absr;
      std::nth_element(tmp.begin(), tmp.begin() + tmp.size() / 2, tmp.end());
      o.kappa = std::max(1.4826 * tmp[tmp.size() / 2], P.kappa_min);
    } else {
      o.ncorr = 0;
    }
    mt::finish_info(o, Hs);
    return o;
  }

 private:
  struct P2L {
    P2L(double px, double py, const Line& L) : px(px), py(py), mx(L.mx), my(L.my), nx(L.nx), ny(L.ny) {}
    template <typename T>
    bool operator()(const T* x, T* r) const {
      const T c = ceres::cos(x[2]), s = ceres::sin(x[2]);
      const T X = x[0] + c * px - s * py, Y = x[1] + s * px + c * py;
      r[0] = nx * (X - mx) + ny * (Y - my);
      return true;
    }
    double px, py, mx, my, nx, ny;
  };
  struct Prior {
    Prior(const Pose& p, double st, double sr) : p(p), st(st), sr(sr) {}
    template <typename T>
    bool operator()(const T* x, T* r) const {
      r[0] = (x[0] - p.x) / st;
      r[1] = (x[1] - p.y) / st;
      T d = x[2] - p.t;
      while (d > T(M_PI)) d -= T(2 * M_PI);
      while (d < T(-M_PI)) d += T(2 * M_PI);
      r[2] = d / sr;
      return true;
    }
    Pose p;
    double st, sr;
  };
  std::vector<double> px_, py_;
  std::vector<int> beam_;
};
#endif

inline const char* matcher_names() {
  return "ct, ct-p2l, ct-gicp, icp-p2l, icp-symm, icp-p2c, csm+ct"
#ifdef CT_WITH_CERES
         ", ceres-p2l"
#endif
      ;
}

inline std::unique_ptr<IScanMatcher> make_matcher(const std::string& n) {
  if (n == "ct") return std::make_unique<CtMatcher>(-1);
  if (n == "ct-p2l") return std::make_unique<CtMatcher>(0);
  if (n == "ct-gicp") return std::make_unique<CtMatcher>(1);
  if (n == "icp-p2l") return std::make_unique<IcpMatcher>(IcpMatcher::P2L);
  if (n == "icp-symm") return std::make_unique<IcpMatcher>(IcpMatcher::SYMM);
  if (n == "icp-p2c") return std::make_unique<IcpMatcher>(IcpMatcher::P2C);
  if (n == "csm+ct") return std::make_unique<CsmMatcher>();
#ifdef CT_WITH_CERES
  if (n == "ceres-p2l") return std::make_unique<CeresMatcher>();
#endif
  return nullptr;
}
