// Modular SLAM runner: one pipeline, stages chosen at run time, to attribute errors to stages.
//
//   slam_modular <in.bin> <out.tum> <config_dir> --matcher ours|carto_ceres|carto_csm_ceres
//                [--odom data|none] [--no-graph] [--render-submaps k] [--kf-unc s]
//
// Pipeline: scan filter (5-beam median gate) -> odometry module (prediction) -> matcher module -> keyframe map with
// adaptive submaps and submap pose graph (ct_kfmap.hpp, shared by every matcher) -> corrected tracker state.
// Output: <out.tum> (every scan through its keyframe's final pose) and <out.tum>.online.tum. Built in the conda env
// with Cartographer (-DWITH_CARTOGRAPHER=ON).

#define main ct_frontend_main
#include "ct_frontend.cpp"
#undef main

#include "carto_api.hpp"
#include "slam_modules.hpp"

namespace {

// ------------------------------------------------------------------------------------------------ odometry modules
class DataOdometry : public IOdometry {
 public:
  explicit DataOdometry(const std::vector<Pose>& d) : d_(d) {}
  const char* name() const override { return "data"; }
  Pose delta(int i) override { return d_[i]; }

 private:
  const std::vector<Pose>& d_;
};

class ConstantVelocity : public IOdometry {  // no odometry: the last estimated motion
 public:
  const char* name() const override { return "none"; }
  Pose delta(int) override { return last_; }
  void feedback(int, const Pose& d) override { last_ = d; }

 private:
  Pose last_{};
};

// ------------------------------------------------------------------------------------------------- matcher modules
class OursMatcher : public IScanMatcher {  // continuous-time GICP / point-to-line with priors (ct_frontend)
 public:
  explicit OursMatcher(const Params& P) : P_(P) {}
  const char* name() const override { return "ours"; }
  MatchOut match(const ScanIn& s, const Prediction& p, KeyframeMap& map, int mode) override {
    MatchOut o;
    VoxelMap& vm = map.map();
    vm.new_scan();
    if (vm.size() <= 50) return o;
    const RegOut z = register_scan(vm, s.r, *s.ang, *s.frac, s.N, P_, p.anchor, p.du, p.b, p.e, absr_, mode);
    if (z.ncorr == 0) return o;
    o.ok = true, o.b = z.b, o.e = z.e, o.kappa = z.kappa, o.ncorr = z.ncorr;
    o.tratio = info_ratio(vm, s, o.b, o.e);
    return o;
  }

 private:
  const Params& P_;
  std::vector<double> absr_;
};

class CartoMatcher : public IScanMatcher {  // Cartographer's CeresScanMatcher2D (optionally after its correlative search)
 public:
  CartoMatcher(const CartoModules& cm, bool csm) : cm_(cm), csm_(csm) {}
  const char* name() const override { return csm_ ? "carto_csm_ceres" : "carto_ceres"; }
  MatchOut match(const ScanIn& s, const Prediction& p, KeyframeMap& map, int) override {
    MatchOut o;
    if (map.size() == 0) return o;
    sync_grid(map, p.b);
    // deskew with the predicted in-scan motion, into the frame of the predicted begin pose (Cartographer deskews
    // with its pose extrapolator in the same way)
    const Pose rel = comp(inv(p.b), p.e);
    std::vector<carto::sensor::RangefinderPoint> pts;
    for (int j = 0; j < s.N; ++j) {
      const double rj = s.r[j];
      if (!std::isfinite(rj) || rj < 0.15 || rj > 14.0) continue;
      const double sj = (*s.frac)[j];
      const double th = sj * rel.t + (*s.ang)[j];
      pts.push_back({Eigen::Vector3f(sj * rel.x + rj * std::cos(th), sj * rel.y + rj * std::sin(th), 0)});
    }
    const carto::sensor::PointCloud filtered = carto::sensor::AdaptiveVoxelFilter(carto::sensor::PointCloud(pts), cm_.avf);
    carto::transform::Rigid2d init({p.b.x, p.b.y}, p.b.t), est;
    if (csm_) {
      cm_.csm->Match(init, filtered, *grid_, &est);
      init = est;
    }
    ceres::Solver::Summary summary;
    // Cartographer's local SLAM uses the prediction as the target translation (prior)
    cm_.ceres->Match(Eigen::Vector2d(p.b.x, p.b.y), init, filtered, *grid_, &est, &summary);
    o.ok = true;
    o.b = {est.translation().x(), est.translation().y(), est.rotation().angle()};
    o.e = comp(o.b, rel);
    o.tratio = info_ratio(map.map(), s, o.b, o.e);
    o.ncorr = (int)filtered.size();
    return o;
  }

 private:
  // probability grid from the keyframe map: rebuilt when keyframe poses change or the active window moves,
  // otherwise the newest keyframes are inserted incrementally
  void sync_grid(KeyframeMap& map, const Pose& around) {
    long ver = map.version();
    int first = -1, count = 0;
    map.for_active([&](const KfRec& K) {
      if (first < 0) first = K.scan;
      ++count;
    });
    const bool rebuild = !grid_ || ver != ver_ || first != first_ || std::hypot(around.x - cx_, around.y - cy_) > 25.0;
    if (rebuild) {
      cx_ = around.x, cy_ = around.y;
      const double half = 40.0, res = 0.05;
      const int nc = (int)(2 * half / res);
      grid_ = std::make_unique<carto::mapping::ProbabilityGrid>(
          carto::mapping::MapLimits(res, Eigen::Vector2d(cx_ + half, cy_ + half), carto::mapping::CellLimits(nc, nc)),
          &tables_);
      inserted_ = 0;
    }
    int idx = 0;
    map.for_active([&](const KfRec& K) {
      if (idx++ < inserted_) return;
      carto::sensor::RangeData rd;
      rd.origin = Eigen::Vector3f(K.pose.x, K.pose.y, 0);
      std::vector<carto::sensor::RangefinderPoint> pts;
      const double c = std::cos(K.pose.t), s = std::sin(K.pose.t);
      for (size_t j = 0; j < K.px.size(); ++j)
        pts.push_back({Eigen::Vector3f(K.pose.x + c * K.px[j] - s * K.py[j], K.pose.y + s * K.px[j] + c * K.py[j], 0)});
      rd.returns = carto::sensor::PointCloud(pts);
      cm_.inserter->Insert(rd, grid_.get());
      grid_->FinishUpdate();
    });
    inserted_ = idx;
    ver_ = ver, first_ = first;
  }

  const CartoModules& cm_;
  bool csm_;
  std::unique_ptr<carto::mapping::ProbabilityGrid> grid_;
  carto::mapping::ValueConversionTables tables_;
  long ver_ = -1;
  int first_ = -1, inserted_ = 0;
  double cx_ = 0, cy_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) {
    std::fprintf(stderr, "usage: %s in.bin out.tum config_dir --matcher ours|carto_ceres|carto_csm_ceres [--odom data|none]\n"
                         "       [--no-graph] [--render-submaps k] [--kf-unc s]\n", argv[0]);
    return 2;
  }
  std::string matcher = "ours", odom = "data";
  Params P;
  KfParams KP;
  KP.win = 1, KP.kf_dist = 0.1, KP.kf_time = 0.25, KP.render_submaps = 4, KP.unc_ref = 0.05, KP.graph = true;
  for (int a = 4; a < argc; ++a) {
    const std::string s = argv[a];
    if (s == "--matcher") matcher = argv[++a];
    else if (s == "--odom") odom = argv[++a];
    else if (s == "--no-graph") KP.graph = false;
    else if (s == "--render-submaps") KP.render_submaps = std::atoi(argv[++a]);
    else if (s == "--kf-unc") KP.unc_ref = std::atof(argv[++a]);
    else { std::fprintf(stderr, "unknown option %s\n", s.c_str()); return 2; }
  }
  Data d;
  if (!load(argv[1], d)) { std::fprintf(stderr, "cannot read %s\n", argv[1]); return 1; }
  const int n = d.n, N = d.N;
  std::vector<Pose> dod(n);
  for (int i = 0; i + 1 < n; ++i)
    dod[i] = comp(inv(Pose{d.odom[3 * i], d.odom[3 * i + 1], d.odom[3 * i + 2]}),
                  Pose{d.odom[3 * i + 3], d.odom[3 * i + 4], d.odom[3 * i + 5]});
  if (n > 1) dod[n - 1] = dod[n - 2];

  std::unique_ptr<IOdometry> od;
  if (odom == "data") od = std::make_unique<DataOdometry>(dod);
  else if (odom == "none") od = std::make_unique<ConstantVelocity>(), P.odom_prior = false;
  else { std::fprintf(stderr, "unknown odometry %s\n", odom.c_str()); return 2; }

  std::unique_ptr<CartoModules> cm;
  std::unique_ptr<IScanMatcher> mt;
  if (matcher == "ours") mt = std::make_unique<OursMatcher>(P);
  else if (matcher == "carto_ceres" || matcher == "carto_csm_ceres") {
    cm = std::make_unique<CartoModules>(argv[3]);
    mt = std::make_unique<CartoMatcher>(*cm, matcher == "carto_csm_ceres");
  } else { std::fprintf(stderr, "unknown matcher %s\n", matcher.c_str()); return 2; }

  KeyframeMap kmap(KP, P);
  std::vector<Pose> out(n);
  std::vector<int> scan_kf(n, -1);
  std::vector<Pose> scan_rel(n);
  std::vector<float> rbuf(N), nbh, kx, ky;
  std::vector<double> frac(N), sd2;
  double scan_noise = 0.02;
  Pose e_prev{0, 0, 0};
  int n_ok = 0;
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < n; ++i) {
    const float* r0 = &d.scans[(size_t)i * N];
    // scan filter (5-beam median gate) and scan noise, as in ct_frontend
    sd2.clear();
    for (int j = 1; j + 1 < N; ++j) {
      const float a = r0[j - 1], m = r0[j], c = r0[j + 1];
      if (std::isfinite(a) && std::isfinite(m) && std::isfinite(c) && std::fabs(c - a) < 0.1 && m < P.rmax)
        sd2.push_back(std::fabs(m - 0.5 * (a + c)));
    }
    if (sd2.size() > 50) {
      std::nth_element(sd2.begin(), sd2.begin() + sd2.size() / 2, sd2.end());
      const double sig = 1.4826 * sd2[sd2.size() / 2] / std::sqrt(1.5);
      scan_noise = i == 0 ? sig : 0.95 * scan_noise + 0.05 * sig;
    }
    for (int j = 0; j < N; ++j) {
      nbh.clear();
      for (int k = -2; k <= 2; ++k) {
        const float v = r0[(j + k + N) % N];
        if (std::isfinite(v)) nbh.push_back(v);
      }
      rbuf[j] = INFINITY;
      if (!std::isfinite(r0[j]) || nbh.empty()) continue;
      std::nth_element(nbh.begin(), nbh.begin() + nbh.size() / 2, nbh.end());
      if (std::fabs(r0[j] - nbh[nbh.size() / 2]) < P.median_gate) rbuf[j] = r0[j];
    }
    const double dti = i + 1 < n ? d.t[i + 1] - d.t[i] : d.dt;
    for (int j = 0; j < N; ++j) frac[j] = std::min(d.beam_time[j] / std::max(dti, 1e-6), 1.0);
    const int mode = scan_noise < P.gicp_noise ? 1 : 0;
    // prediction from the odometry module
    const Pose du = od->delta(i);
    Prediction pr{e_prev, comp(e_prev, du), e_prev, du};
    Pose b = pr.b, e = pr.e;
    double tr = 0;
    const ScanIn scan_in{i, d.t[i], rbuf.data(), N, &d.ang, &frac};
    if (i > 0) {
      const MatchOut mo = mt->match(scan_in, pr, kmap, mode);
      if (mo.ok) b = mo.b, e = mo.e, tr = mo.tratio, ++n_ok;
    }
    // keyframe map (shared by every matcher)
    if (kmap.wants(d.t[i], b)) {
      kx.clear(), ky.clear();
      const double det = wrap(e.t - b.t);
      for (int j = 0; j < N; ++j) {
        const double rj = rbuf[j];
        if (!std::isfinite(rj) || rj < P.rmin || rj > P.rmax) continue;
        const double th = b.t + frac[j] * det + d.ang[j];
        kx.push_back((float)(b.x + frac[j] * (e.x - b.x) + rj * std::cos(th)));
        ky.push_back((float)(b.y + frac[j] * (e.y - b.y) + rj * std::sin(th)));
      }
      const Pose corr = kmap.add(i, d.t[i], b, kx, ky, tr);
      b = comp(corr, b), e = comp(corr, e);
    }
    const int kk = (int)kmap.size() - 1;
    scan_kf[i] = kk;
    scan_rel[i] = comp(inv(kmap.keyframe(kk).pose), b);
    out[i] = b;
    od->feedback(i, comp(inv(b), e));
    e_prev = e;
  }
  kmap.finish();
  const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  auto write = [&](const std::string& path, bool smoothed) {
    FILE* f = std::fopen(path.c_str(), "w");
    if (!f) return false;
    for (int i = 0; i < n; ++i) {
      const Pose p = smoothed ? comp(kmap.keyframe(scan_kf[i]).pose, scan_rel[i]) : out[i];
      std::fprintf(f, "%.6f %.9f %.9f 0 0 0 %.12f %.12f\n", d.t[i], p.x, p.y, std::sin(p.t / 2), std::cos(p.t / 2));
    }
    std::fclose(f);
    return true;
  };
  if (!write(std::string(argv[2]) + ".online.tum", false) || !write(argv[2], true)) return 1;
  const KfStats& K = kmap.stats();
  std::printf("{\"matcher\": \"%s\", \"odom\": \"%s\", \"ms_per_scan\": %.3f, \"matched\": %d, \"kf\": %d, \"submaps\": %d, "
              "\"loops\": %d, \"loop_cands\": %d, \"optimisations\": %d}\n",
              mt->name(), od->name(), 1e3 * el / n, n_ok, K.keyframes, K.submaps, K.loops, K.loop_cands, K.optimisations);
  return 0;
}
