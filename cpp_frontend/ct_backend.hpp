// Loop closure and pose graph for ct_frontend (included from ct_frontend.cpp after Pose, comp, inv, wrap,
// VoxelMap, Line, Params and solve6). No dependencies.
//
//   keyframes   every kf_dist metres / kf_ang radians / kf_time seconds; each keeps its deskewed scan (keyframe frame)
//   candidates  keyframes older than min_age_s whose global pose is within search_radius of the current one
//   matching    local cloud of the current keyframe (itself and the win previous keyframes, front-end relative
//               poses) against the candidate's local cloud (win keyframes on each side): brute-force correlative
//               search on a Gaussian likelihood grid (+-win_t, +-win_r), then point-to-line ICP (voxel-block lines)
//   verification (false loops in look-alike aisles are the failure that matters):
//               score >= min_score; unique peak: best score elsewhere (> 0.5 m or > 5 deg away) < max_second x best;
//               translation information ratio of the ICP >= min_tratio (no corridor matches); inlier fraction
//               >= min_inlier; ICP result within 0.3 m / 3 deg of the correlative peak
//   pose graph  nodes = keyframes; odometry edges from the front end, loop edges with a Cauchy kernel; dense
//               Gauss-Newton (a few hundred keyframes), first node fixed. The front end keeps its own local map;
//               the back end only corrects the global trajectory (as Cartographer's local / global split).

// (no includes: this header is included inside ct_frontend.cpp's anonymous namespace)

struct BackendParams {
  double kf_dist = 0.5, kf_ang = 0.17, kf_time = 5.0;
  int win = 10, check_every = 3, max_cand = 3;
  double min_age_s = 30.0, search_radius = 6.0;
  double win_t = 1.0, win_r = 0.17, step_t = 0.05, step_r = 0.0087;
  double grid_res = 0.05, grid_sigma = 0.05;
  double min_score = 0.55, max_second = 0.9, min_tratio = 0.1, min_inlier = 0.5;
  double sig_lc_t = 0.02, sig_lc_r = 0.005, cauchy = 3.0;
  bool global_clouds = false;  // build loop-matching clouds from the current optimised poses (submap-level regret)
  double sig_od_t = 0.01, sig_od_tk = 0.01, sig_od_r = 0.002, sig_od_rk = 0.01;  // + k x distance / angle
  int opt_iters = 6, final_iters = 20, opt_every_kf = 10;
};

struct KeyFrame {
  int scan;
  double t;
  Pose local, global;
  std::vector<float> px, py;  // scan points in the keyframe frame
};

struct GraphEdge {
  int a, b;
  Pose z;
  double wt, wr;
  bool loop;
};

struct LoopStats {
  int checked = 0, candidates = 0, accepted = 0, rej_score = 0, rej_ambiguous = 0, rej_degenerate = 0,
      rej_inlier = 0, rej_consistency = 0, optimisations = 0;
  double search_s = 0, opt_s = 0;
};

class Backend {
 public:
  Backend(const BackendParams& bp, const Params& fp) : bp_(bp), fp_(fp) {}

  bool wants_keyframe(double t, const Pose& local) const {
    if (kf_.empty()) return true;
    const KeyFrame& k = kf_.back();
    return std::hypot(local.x - k.local.x, local.y - k.local.y) > bp_.kf_dist ||
           std::fabs(wrap(local.t - k.local.t)) > bp_.kf_ang || t - k.t > bp_.kf_time;
  }

  // pts: scan points in the LOCAL (front-end) frame
  void add_keyframe(int scan, double t, const Pose& local, const std::vector<float>& wx,
                    const std::vector<float>& wy) {
    KeyFrame k;
    k.scan = scan;
    k.t = t;
    k.local = local;
    if (kf_.empty()) {
      k.global = local;
    } else {
      const KeyFrame& p = kf_.back();
      k.global = comp(p.global, comp(inv(p.local), local));
      const Pose z = comp(inv(p.local), local);
      const double dist = std::hypot(z.x, z.y);
      const double st = bp_.sig_od_t + bp_.sig_od_tk * dist, sr = bp_.sig_od_r + bp_.sig_od_rk * std::fabs(z.t);
      edges_.push_back({(int)kf_.size() - 1, (int)kf_.size(), z, 1 / (st * st), 1 / (sr * sr), false});
    }
    const Pose il = inv(local);
    const double c = std::cos(il.t), s = std::sin(il.t);
    for (size_t j = 0; j < wx.size(); ++j) {
      k.px.push_back(static_cast<float>(il.x + c * wx[j] - s * wy[j]));
      k.py.push_back(static_cast<float>(il.y + s * wx[j] + c * wy[j]));
    }
    kf_.push_back(std::move(k));
    const int cur = (int)kf_.size() - 1;
    if (cur % bp_.check_every == 0) search(cur);
    if (pending_ && cur - last_opt_ >= bp_.opt_every_kf) optimise(bp_.opt_iters), pending_ = false, last_opt_ = cur;
  }

  void finish() {
    if (std::any_of(edges_.begin(), edges_.end(), [](const GraphEdge& e) { return e.loop; }))
      optimise(bp_.final_iters);
  }

  // global pose of any front-end (local) pose at scan i, through the last keyframe at or before it
  Pose global_of(int scan, const Pose& local) const {
    if (kf_.empty()) return local;
    int lo = 0, hi = (int)kf_.size() - 1, k = 0;
    while (lo <= hi) {
      const int m = (lo + hi) / 2;
      if (kf_[m].scan <= scan) k = m, lo = m + 1;
      else hi = m - 1;
    }
    return comp(kf_[k].global, comp(inv(kf_[k].local), local));
  }

  const LoopStats& stats() const { return st_; }
  size_t keyframes() const { return kf_.size(); }
  const std::vector<GraphEdge>& edges() const { return edges_; }
  const KeyFrame& keyframe(size_t k) const { return kf_[k]; }

 private:
  struct Grid {
    double x0 = 0, y0 = 0, res = 0.05;
    int nx = 0, ny = 0;
    std::vector<float> v;
    float at(double x, double y) const {
      const int i = (int)std::floor((x - x0) / res), j = (int)std::floor((y - y0) / res);
      return (i < 0 || j < 0 || i >= nx || j >= ny) ? 0.f : v[(size_t)j * nx + i];
    }
  };

  // points of keyframes [a, b] expressed in keyframe `ref`'s frame (front-end relative poses)
  void cloud(int ref, int a, int b, std::vector<float>& X, std::vector<float>& Y, int stride) const {
    a = std::max(a, 0);
    b = std::min(b, (int)kf_.size() - 1);
    // front-end (local) relative poses, or the current optimised (global) ones: after an optimisation the latter
    // undo the front end's errors inside the cloud
    const bool gl = bp_.global_clouds;
    const Pose ir = inv(gl ? kf_[ref].global : kf_[ref].local);
    for (int j = a; j <= b; ++j) {
      const Pose T = comp(ir, gl ? kf_[j].global : kf_[j].local);
      const double c = std::cos(T.t), s = std::sin(T.t);
      for (size_t q = 0; q < kf_[j].px.size(); q += stride) {
        X.push_back(static_cast<float>(T.x + c * kf_[j].px[q] - s * kf_[j].py[q]));
        Y.push_back(static_cast<float>(T.y + s * kf_[j].px[q] + c * kf_[j].py[q]));
      }
    }
  }

  Grid likelihood(const std::vector<float>& X, const std::vector<float>& Y) const {
    Grid g;
    g.res = bp_.grid_res;
    const double m = 3 * bp_.grid_sigma + bp_.win_t;
    double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
    for (size_t i = 0; i < X.size(); ++i)
      x0 = std::min(x0, (double)X[i]), y0 = std::min(y0, (double)Y[i]), x1 = std::max(x1, (double)X[i]),
      y1 = std::max(y1, (double)Y[i]);
    g.x0 = x0 - m;
    g.y0 = y0 - m;
    g.nx = (int)std::ceil((x1 - x0 + 2 * m) / g.res) + 1;
    g.ny = (int)std::ceil((y1 - y0 + 2 * m) / g.res) + 1;
    g.v.assign((size_t)g.nx * g.ny, 0.f);
    const int R = (int)std::ceil(3 * bp_.grid_sigma / g.res);
    for (size_t i = 0; i < X.size(); ++i) {
      const int ci = (int)std::floor((X[i] - g.x0) / g.res), cj = (int)std::floor((Y[i] - g.y0) / g.res);
      for (int dj = -R; dj <= R; ++dj)
        for (int di = -R; di <= R; ++di) {
          const int ii = ci + di, jj = cj + dj;
          if (ii < 0 || jj < 0 || ii >= g.nx || jj >= g.ny) continue;
          const double cx = g.x0 + (ii + 0.5) * g.res - X[i], cy = g.y0 + (jj + 0.5) * g.res - Y[i];
          const float val = (float)std::exp(-0.5 * (cx * cx + cy * cy) / (bp_.grid_sigma * bp_.grid_sigma));
          float& cell = g.v[(size_t)jj * g.nx + ii];
          cell = std::max(cell, val);
        }
    }
    return g;
  }

  void search(int cur) {
    const auto t0 = std::chrono::steady_clock::now();
    st_.checked++;
    const KeyFrame& K = kf_[cur];
    std::vector<std::pair<double, int>> cands;
    for (int j = 0; j < cur; ++j) {
      if (K.t - kf_[j].t < bp_.min_age_s) break;  // keyframes are in time order
      const double d = std::hypot(K.global.x - kf_[j].global.x, K.global.y - kf_[j].global.y);
      if (d < bp_.search_radius) cands.push_back({d, j});
    }
    std::sort(cands.begin(), cands.end());
    // spread the candidates: skip ones within win keyframes of an already chosen one
    std::vector<int> chosen;
    for (auto& c : cands) {
      bool near = false;
      for (int q : chosen) near |= std::abs(q - c.second) < bp_.win;
      if (!near) chosen.push_back(c.second);
      if ((int)chosen.size() >= bp_.max_cand) break;
    }
    if (!chosen.empty()) {
      std::vector<float> QX, QY;
      cloud(cur, cur - bp_.win, cur, QX, QY, 1);
      for (int c : chosen) {
        st_.candidates++;
        try_match(c, cur, QX, QY);
      }
    }
    st_.search_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

  void try_match(int c, int cur, const std::vector<float>& QX, const std::vector<float>& QY) {
    std::vector<float> MX, MY;
    cloud(c, c - bp_.win, c + bp_.win, MX, MY, 1);
    if (MX.size() < 200 || QX.size() < 200) return;
    const Grid g = likelihood(MX, MY);
    // query subsample for the search
    std::vector<float> sx, sy;
    const size_t stride = std::max<size_t>(1, QX.size() / 600);
    for (size_t i = 0; i < QX.size(); i += stride) sx.push_back(QX[i]), sy.push_back(QY[i]);
    const Pose T0 = comp(inv(kf_[c].global), kf_[cur].global);  // prior guess: current keyframe in candidate frame
    // coarse-to-fine correlative search: a coarse grid (2x the fine steps) over the whole window gives the peak
    // and the second peak (ambiguity test); a fine grid refines around the coarse peak
    struct Hit { double s, x, y, t; };
    std::vector<float> rx(sx.size()), ry(sx.size());
    auto sweep = [&](double cx, double cy, double ct, double wt, double wr, double stt, double str,
                     std::vector<Hit>& hits) {
      const int na = (int)std::round(wr / str), nt = (int)std::round(wt / stt);
      for (int ia = -na; ia <= na; ++ia) {
        const double th = ct + ia * str, cth = std::cos(th), sth = std::sin(th);
        for (size_t i = 0; i < sx.size(); ++i)
          rx[i] = (float)(cth * sx[i] - sth * sy[i]), ry[i] = (float)(sth * sx[i] + cth * sy[i]);
        for (int ix = -nt; ix <= nt; ++ix)
          for (int iy = -nt; iy <= nt; ++iy) {
            const double tx = cx + ix * stt, ty = cy + iy * stt;
            double sc = 0;
            for (size_t i = 0; i < rx.size(); ++i) sc += g.at(tx + rx[i], ty + ry[i]);
            hits.push_back({sc / rx.size(), tx, ty, th});
          }
      }
    };
    auto top = [](const std::vector<Hit>& h) {
      return *std::max_element(h.begin(), h.end(), [](const Hit& a, const Hit& b) { return a.s < b.s; });
    };
    std::vector<Hit> coarse, fine;
    sweep(T0.x, T0.y, T0.t, bp_.win_t, bp_.win_r, 2 * bp_.step_t, 2 * bp_.step_r, coarse);
    const Hit cb = top(coarse);
    sweep(cb.x, cb.y, cb.t, 2 * bp_.step_t, 2 * bp_.step_r, bp_.step_t, bp_.step_r, fine);
    const Hit best = top(fine);
    double second = 0;
    for (const Hit& h : coarse)
      if (std::hypot(h.x - best.x, h.y - best.y) > 0.5 || std::fabs(wrap(h.t - best.t)) > 0.087)
        second = std::max(second, h.s);
    if (best.s < bp_.min_score) { st_.rej_score++; return; }
    if (second > bp_.max_second * best.s) { st_.rej_ambiguous++; return; }
    // ICP refinement against voxel-block lines of the candidate cloud
    VoxelMap vm(fp_);
    for (size_t i = 0; i < MX.size(); ++i) vm.add(MX[i], MY[i]);
    Pose T{best.x, best.y, best.t};
    double tratio = 0, inl = 0;
    std::vector<double> absr;
    double kappa = 0.05;
    for (int it = 0; it < 15; ++it) {
      vm.new_scan();
      double H[3][3] = {}, gg[3] = {};
      absr.clear();
      int n = 0, ninl = 0;
      const double c = std::cos(T.t), s = std::sin(T.t);
      for (size_t i = 0; i < QX.size(); ++i) {
        const double X = T.x + c * QX[i] - s * QY[i], Y = T.y + s * QX[i] + c * QY[i];
        const Line& L = vm.line(X, Y);
        if (!L.ok) continue;
        const double res = L.nx * (X - L.mx) + L.ny * (Y - L.my);
        if (std::fabs(res) > std::max(5 * kappa, 0.1)) continue;
        absr.push_back(std::fabs(res));
        ninl += std::fabs(res) < std::max(0.05, 2.5 * kappa);
        ++n;
        const double gt = L.nx * (-s * QX[i] - c * QY[i]) + L.ny * (c * QX[i] - s * QY[i]);
        const double J[3] = {L.nx, L.ny, gt};
        const double k2 = kappa * kappa, q = k2 + res * res, w = k2 / (q * q);
        for (int a = 0; a < 3; ++a) {
          gg[a] += w * J[a] * res;
          for (int b = 0; b < 3; ++b) H[a][b] += w * J[a] * J[b];
        }
      }
      if (n < 100) return;
      inl = (double)ninl / QX.size();  // of all query points: a true loop overlaps most of the local cloud
      const double a = H[0][0], cc = H[1][1], bb = H[0][1];
      const double dsc = std::sqrt(std::max(0.25 * (a - cc) * (a - cc) + bb * bb, 0.0));
      tratio = (0.5 * (a + cc) - dsc) / std::max(0.5 * (a + cc) + dsc, 1e-12);
      double H6[6][6] = {}, g6[6] = {}, st[6];
      for (int r = 0; r < 3; ++r) {
        g6[r] = -gg[r];
        for (int q = 0; q < 3; ++q) H6[r][q] = H[r][q];
      }
      for (int r = 3; r < 6; ++r) H6[r][r] = 1;
      for (int r = 0; r < 3; ++r) H6[r][r] += 1e-6;
      if (!solve6(H6, g6, st)) return;
      T = {T.x + st[0], T.y + st[1], wrap(T.t + st[2])};
      std::nth_element(absr.begin(), absr.begin() + absr.size() / 2, absr.end());
      kappa = std::max(1.4826 * absr[absr.size() / 2], 0.01);
      if (std::max({std::fabs(st[0]), std::fabs(st[1]), std::fabs(st[2])}) < 1e-5) break;
    }
    if (tratio < bp_.min_tratio) { st_.rej_degenerate++; return; }
    if (inl < bp_.min_inlier) { st_.rej_inlier++; return; }
    if (std::hypot(T.x - best.x, T.y - best.y) > 0.3 || std::fabs(wrap(T.t - best.t)) > 0.052) {
      st_.rej_consistency++;
      return;
    }
    edges_.push_back({c, cur, T, 1 / (bp_.sig_lc_t * bp_.sig_lc_t), 1 / (bp_.sig_lc_r * bp_.sig_lc_r), true});
    st_.accepted++;
    pending_ = true;
  }

  // dense Gauss-Newton over all keyframe global poses (node 0 fixed)
  void optimise(int iters) {
    const auto t0 = std::chrono::steady_clock::now();
    const int n = (int)kf_.size(), D = 3 * n;
    std::vector<double> H((size_t)D * D), g(D), L((size_t)D * D), y(D), dx(D);
    for (int it = 0; it < iters; ++it) {
      std::fill(H.begin(), H.end(), 0.0);
      std::fill(g.begin(), g.end(), 0.0);
      for (const GraphEdge& e : edges_) {
        const Pose& A = kf_[e.a].global;
        const Pose& B = kf_[e.b].global;
        const double c = std::cos(A.t), s = std::sin(A.t);
        const double dxw = B.x - A.x, dyw = B.y - A.y;
        double r[3] = {c * dxw + s * dyw - e.z.x, -s * dxw + c * dyw - e.z.y, wrap(B.t - A.t - e.z.t)};
        const double w[3] = {e.wt, e.wt, e.wr};
        double scale = 1.0;
        if (e.loop) {  // Cauchy
          const double chi2 = w[0] * r[0] * r[0] + w[1] * r[1] * r[1] + w[2] * r[2] * r[2];
          scale = 1.0 / (1.0 + chi2 / (bp_.cauchy * bp_.cauchy));
        }
        // Jacobians wrt (A.x, A.y, A.t, B.x, B.y, B.t)
        const double Ja[3][3] = {{-c, -s, -s * dxw + c * dyw}, {s, -c, -c * dxw - s * dyw}, {0, 0, -1}};
        const double Jb[3][3] = {{c, s, 0}, {-s, c, 0}, {0, 0, 1}};
        const int ia = 3 * e.a, ib = 3 * e.b;
        for (int k = 0; k < 3; ++k) {
          const double wk = w[k] * scale;
          for (int p = 0; p < 3; ++p) {
            g[ia + p] += wk * Ja[k][p] * r[k];
            g[ib + p] += wk * Jb[k][p] * r[k];
            for (int q = 0; q < 3; ++q) {
              H[(size_t)(ia + p) * D + ia + q] += wk * Ja[k][p] * Ja[k][q];
              H[(size_t)(ia + p) * D + ib + q] += wk * Ja[k][p] * Jb[k][q];
              H[(size_t)(ib + p) * D + ia + q] += wk * Jb[k][p] * Ja[k][q];
              H[(size_t)(ib + p) * D + ib + q] += wk * Jb[k][p] * Jb[k][q];
            }
          }
        }
      }
      for (int p = 0; p < 3; ++p) H[(size_t)p * D + p] += 1e12;  // fix node 0
      for (int p = 0; p < D; ++p) H[(size_t)p * D + p] += 1e-9;
      // Cholesky (the graph is a chain plus loops: dense is fine for a few hundred keyframes)
      for (int i = 0; i < D; ++i) {
        for (int j = 0; j <= i; ++j) {
          double sum = H[(size_t)i * D + j];
          for (int k = 0; k < j; ++k) sum -= L[(size_t)i * D + k] * L[(size_t)j * D + k];
          if (i == j) {
            if (sum <= 0) return;
            L[(size_t)i * D + i] = std::sqrt(sum);
          } else {
            L[(size_t)i * D + j] = sum / L[(size_t)j * D + j];
          }
        }
      }
      for (int i = 0; i < D; ++i) {
        double sum = -g[i];
        for (int k = 0; k < i; ++k) sum -= L[(size_t)i * D + k] * y[k];
        y[i] = sum / L[(size_t)i * D + i];
      }
      for (int i = D - 1; i >= 0; --i) {
        double sum = y[i];
        for (int k = i + 1; k < D; ++k) sum -= L[(size_t)k * D + i] * dx[k];
        dx[i] = sum / L[(size_t)i * D + i];
      }
      double mx = 0;
      for (int k = 0; k < n; ++k) {
        kf_[k].global = {kf_[k].global.x + dx[3 * k], kf_[k].global.y + dx[3 * k + 1],
                         wrap(kf_[k].global.t + dx[3 * k + 2])};
        mx = std::max({mx, std::fabs(dx[3 * k]), std::fabs(dx[3 * k + 1])});
      }
      if (mx < 1e-5) break;
    }
    st_.optimisations++;
    st_.opt_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

  BackendParams bp_;
  const Params& fp_;
  std::vector<KeyFrame> kf_;
  std::vector<GraphEdge> edges_;
  LoopStats st_;
  bool pending_ = false;
  int last_opt_ = 0;
};
