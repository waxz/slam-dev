// Matcher-only benchmark: our ICP / GICP against Cartographer's scan matchers on the same scans, the same map and the
// same perturbed starts. Built in the conda env with Cartographer (-DWITH_CARTOGRAPHER=ON).
//
//   matcher_bench <bench.bin from bench_prep.py> <config_dir> [--seed 1] [--reps 4]
//
// For every test scan: the reference map is made of the 60 preceding scans placed at their ground-truth poses, as a
// Cartographer probability grid (its default inserter: 5 cm, hit 0.55, miss 0.49) and as our voxel map. The query is
// the scan deskewed with ground truth. Each matcher starts from ground truth + a perturbation and returns a pose;
// the error is against ground truth. Matchers:
//   carto_ceres        CeresScanMatcher2D, Cartographer's defaults (adaptive voxel filter, prior to the start pose:
//                      translation_weight 10, rotation_weight 40), as in its local SLAM
//   carto_ceres_noprior  the same with translation_weight = rotation_weight = 0 (pure matching)
//   carto_csm_ceres    RealTimeCorrelativeScanMatcher2D (0.1 m, 20 deg window) then CeresScanMatcher2D (defaults)
//   ours_line          point-to-line on 5x5 voxel-block lines, Geman-McClure, Gauss-Newton, no prior
//   ours_gicp          the block-covariance (GICP / NDT-style) residual, no prior

#include <random>

#define main ct_frontend_main
#include "ct_frontend.cpp"
#undef main

#include "cartographer/common/configuration_file_resolver.h"
#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/2d/probability_grid_range_data_inserter_2d.h"
#include "cartographer/mapping/proto/scan_matching/ceres_scan_matcher_options_2d.pb.h"
#include "cartographer/mapping/proto/scan_matching/real_time_correlative_scan_matcher_options.pb.h"
#include "cartographer/mapping/value_conversion_tables.h"
#include "cartographer/sensor/point_cloud.h"
#include "cartographer/sensor/proto/adaptive_voxel_filter_options.pb.h"
#include "cartographer/sensor/range_data.h"
#include "cartographer/transform/rigid_transform.h"
#include "ceres/ceres.h"

// Declarations of exported library classes whose headers the conda package does not install (Cartographer 1.0,
// mapping/internal/2d/scan_matching/*.h, sensor/internal/voxel_filter.h). Objects are placement-new'd into
// oversized buffers, so a layout difference cannot overrun memory.
namespace cartographer {
namespace sensor {
PointCloud AdaptiveVoxelFilter(const PointCloud& point_cloud, const proto::AdaptiveVoxelFilterOptions& options);
proto::AdaptiveVoxelFilterOptions CreateAdaptiveVoxelFilterOptions(common::LuaParameterDictionary* dict);
}  // namespace sensor
namespace mapping {
namespace scan_matching {
proto::CeresScanMatcherOptions2D CreateCeresScanMatcherOptions2D(common::LuaParameterDictionary* dict);
proto::RealTimeCorrelativeScanMatcherOptions CreateRealTimeCorrelativeScanMatcherOptions(
    common::LuaParameterDictionary* dict);
class CeresScanMatcher2D {
 public:
  explicit CeresScanMatcher2D(const proto::CeresScanMatcherOptions2D& options);
  virtual ~CeresScanMatcher2D();
  void Match(const Eigen::Vector2d& target_translation, const transform::Rigid2d& initial_pose_estimate,
             const sensor::PointCloud& point_cloud, const Grid2D& grid, transform::Rigid2d* pose_estimate,
             ceres::Solver::Summary* summary) const;
};
class RealTimeCorrelativeScanMatcher2D {
 public:
  explicit RealTimeCorrelativeScanMatcher2D(const proto::RealTimeCorrelativeScanMatcherOptions& options);
  double Match(const transform::Rigid2d& initial_pose_estimate, const sensor::PointCloud& point_cloud,
               const Grid2D& grid, transform::Rigid2d* pose_estimate) const;
};
}  // namespace scan_matching
}  // namespace mapping
}  // namespace cartographer

namespace carto = ::cartographer;
namespace sm = ::cartographer::mapping::scan_matching;

namespace {

struct Scan {
  Pose gt;
  bool test;
  std::vector<float> xy;
};

std::vector<Scan> load_bench(const char* path) {
  std::vector<Scan> v;
  FILE* f = std::fopen(path, "rb");
  int32_t n = 0;
  if (!f || std::fread(&n, 4, 1, f) != 1) return v;
  for (int i = 0; i < n; ++i) {
    Scan s;
    double p[3];
    int32_t tm[2];
    if (std::fread(p, 8, 3, f) != 3 || std::fread(tm, 4, 2, f) != 2) break;
    s.gt = {p[0], p[1], p[2]};
    s.test = tm[0] != 0;
    s.xy.resize(2 * (size_t)tm[1]);
    if (std::fread(s.xy.data(), 4, s.xy.size(), f) != s.xy.size()) break;
    v.push_back(std::move(s));
  }
  std::fclose(f);
  return v;
}

// rigid ICP on our voxel map, no prior; mode 0 point-to-line, 1 block covariance (GICP / NDT-style)
Pose our_match(VoxelMap& vm, const std::vector<float>& xy, Pose T, int mode) {
  double kappa = 0.1, gate = 0.3;
  std::vector<double> absr;
  for (int it = 0; it < 20; ++it) {
    vm.new_scan();
    double H[6][6] = {}, g[6] = {};
    absr.clear();
    int n = 0;
    const double c = std::cos(T.t), s = std::sin(T.t);
    for (size_t i = 0; i < xy.size(); i += 2) {
      const double qx = xy[i], qy = xy[i + 1];
      const double X = T.x + c * qx - s * qy, Y = T.y + s * qx + c * qy;
      const Line& L = vm.line(X, Y);
      const double dXdt = -s * qx - c * qy, dYdt = c * qx - s * qy;
      if (mode == 0) {
        if (!L.ok) continue;
        const double res = L.nx * (X - L.mx) + L.ny * (Y - L.my);
        if (std::fabs(res) > gate) continue;
        absr.push_back(std::fabs(res));
        const double J[6] = {L.nx, L.ny, L.nx * dXdt + L.ny * dYdt, 0, 0, 0};
        const double k2 = kappa * kappa, q = k2 + res * res;
        add_res(H, g, J, res, k2 / (q * q));
      } else {
        if (!L.cov) continue;
        const double k2 = kappa * kappa;
        const double a11 = L.cxx + k2, a12 = L.cxy, a22 = L.cyy + k2, det = a11 * a22 - a12 * a12;
        if (det <= 0) continue;
        const double o11 = a22 / det, o12 = -a12 / det, o22 = a11 / det;
        const double rx = X - L.mx, ry = Y - L.my;
        const double d2 = rx * (o11 * rx + o12 * ry) + ry * (o12 * rx + o22 * ry);
        if (d2 > 25.0) continue;
        absr.push_back(std::sqrt(d2) * kappa);
        const double w = 1.0 / ((1.0 + d2 / 9.0) * (1.0 + d2 / 9.0));
        const double Jx[3] = {1, 0, dXdt}, Jy[3] = {0, 1, dYdt};
        for (int a = 0; a < 3; ++a) {
          const double ox = o11 * Jx[a] + o12 * Jy[a], oy = o12 * Jx[a] + o22 * Jy[a];
          g[a] += w * (ox * rx + oy * ry);
          for (int b = 0; b < 3; ++b) H[a][b] += w * (ox * Jx[b] + oy * Jy[b]);
        }
      }
      ++n;
    }
    if (n < 30) break;
    for (int r = 3; r < 6; ++r) H[r][r] = 1;
    double st[6];
    for (double& v : g) v = -v;
    if (!solve6(H, g, st)) break;
    T = {T.x + st[0], T.y + st[1], wrap(T.t + st[2])};
    std::nth_element(absr.begin(), absr.begin() + absr.size() / 2, absr.end());
    kappa = std::max(1.4826 * absr[absr.size() / 2], 0.01);
    gate = std::max(5 * kappa, 0.05);
    if (std::max({std::fabs(st[0]), std::fabs(st[1]), std::fabs(st[2])}) < 1e-6) break;
  }
  return T;
}

carto::transform::Rigid2d R2(const Pose& p) { return carto::transform::Rigid2d({p.x, p.y}, p.t); }
Pose P2(const carto::transform::Rigid2d& r) { return {r.translation().x(), r.translation().y(), r.rotation().angle()}; }

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s bench.bin config_dir [--seed s] [--reps r]\n", argv[0]);
    return 2;
  }
  int seed = 1, reps = 4;
  for (int a = 3; a + 1 < argc; a += 2) {
    if (std::string(argv[a]) == "--seed") seed = std::atoi(argv[a + 1]);
    if (std::string(argv[a]) == "--reps") reps = std::atoi(argv[a + 1]);
  }
  const auto scans = load_bench(argv[1]);
  auto resolver = std::make_unique<carto::common::ConfigurationFileResolver>(std::vector<std::string>{
      argv[2], std::string(std::getenv("CONDA_PREFIX") ? std::getenv("CONDA_PREFIX") : "") +
                   "/share/cartographer/configuration_files"});
  // non-reference-counted: only some of the options are read here
  auto tbp = carto::common::LuaParameterDictionary::NonReferenceCounted(
      "include \"trajectory_builder_2d.lua\" return TRAJECTORY_BUILDER_2D", std::move(resolver));
  auto& tb = *tbp;
  const auto ceres_opts = sm::CreateCeresScanMatcherOptions2D(tb.GetDictionary("ceres_scan_matcher").get());
  auto ceres_noprior = ceres_opts;
  ceres_noprior.set_translation_weight(1e-6);  // Cartographer requires > 0; negligible against the scan term
  ceres_noprior.set_rotation_weight(1e-6);
  const auto csm_opts =
      sm::CreateRealTimeCorrelativeScanMatcherOptions(tb.GetDictionary("real_time_correlative_scan_matcher").get());
  const auto avf = carto::sensor::CreateAdaptiveVoxelFilterOptions(tb.GetDictionary("adaptive_voxel_filter").get());
  auto sub = tb.GetDictionary("submaps");
  const auto ins_opts = carto::mapping::CreateProbabilityGridRangeDataInserterOptions2D(
      sub->GetDictionary("range_data_inserter")->GetDictionary("probability_grid_range_data_inserter").get());
  const double res = sub->GetDictionary("grid_options_2d")->GetDouble("resolution");

  alignas(64) static char buf1[1 << 16], buf2[1 << 16], buf3[1 << 16];
  auto* m_ceres = new (buf1) sm::CeresScanMatcher2D(ceres_opts);
  auto* m_ceres_np = new (buf2) sm::CeresScanMatcher2D(ceres_noprior);
  auto* m_csm = new (buf3) sm::RealTimeCorrelativeScanMatcher2D(csm_opts);
  carto::mapping::ProbabilityGridRangeDataInserter2D inserter(ins_opts);
  carto::mapping::ValueConversionTables tables;
  Params P;  // our front end's defaults (voxel 0.1 m, 5x5 blocks, planar 0.5)

  const std::vector<std::pair<double, double>> pert = {{0, 0}, {0.05, 0.0175}, {0.1, 0.035}, {0.2, 0.087},
                                                       {0.5, 0.175}};
  const char* names[5] = {"carto_ceres", "carto_ceres_noprior", "carto_csm_ceres", "ours_line", "ours_gicp"};
  // results[method][pert] -> errors (m, rad), time (s)
  std::vector<std::vector<std::vector<std::array<double, 3>>>> out(5, std::vector<std::vector<std::array<double, 3>>>(pert.size()));
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> U(0, 2 * M_PI);
  std::bernoulli_distribution coin(0.5);
  auto clock = [] { return std::chrono::steady_clock::now(); };
  int tests = 0;
  for (size_t i = 0; i < scans.size(); ++i) {
    if (!scans[i].test || i < 65) continue;
    ++tests;
    // reference map: scans i-60 .. i-5 at ground truth
    double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
    std::vector<std::pair<Pose, const std::vector<float>*>> refs;
    for (size_t j = i - 60; j + 5 <= i; j += 2) refs.push_back({scans[j].gt, &scans[j].xy});
    for (auto& [p, xy] : refs) {
      const double c = std::cos(p.t), s = std::sin(p.t);
      for (size_t k = 0; k < xy->size(); k += 2) {
        const double X = p.x + c * (*xy)[k] - s * (*xy)[k + 1], Y = p.y + s * (*xy)[k] + c * (*xy)[k + 1];
        x0 = std::min(x0, X), y0 = std::min(y0, Y), x1 = std::max(x1, X), y1 = std::max(y1, Y);
      }
    }
    const double margin = 2.0;
    const int nx = (int)std::ceil((x1 - x0 + 2 * margin) / res), ny = (int)std::ceil((y1 - y0 + 2 * margin) / res);
    carto::mapping::ProbabilityGrid grid(
        carto::mapping::MapLimits(res, Eigen::Vector2d(x1 + margin, y1 + margin), carto::mapping::CellLimits(ny, nx)),
        &tables);
    VoxelMap vm(P);
    for (auto& [p, xy] : refs) {
      const double c = std::cos(p.t), s = std::sin(p.t);
      carto::sensor::RangeData rd;
      rd.origin = Eigen::Vector3f(p.x, p.y, 0);
      std::vector<carto::sensor::RangefinderPoint> pts;
      for (size_t k = 0; k < xy->size(); k += 2) {
        const double X = p.x + c * (*xy)[k] - s * (*xy)[k + 1], Y = p.y + s * (*xy)[k] + c * (*xy)[k + 1];
        pts.push_back({Eigen::Vector3f(X, Y, 0)});
        vm.add(X, Y);
      }
      rd.returns = carto::sensor::PointCloud(pts);
      inserter.Insert(rd, &grid);
      grid.FinishUpdate();
    }
    // query
    std::vector<carto::sensor::RangefinderPoint> q;
    for (size_t k = 0; k < scans[i].xy.size(); k += 2) q.push_back({Eigen::Vector3f(scans[i].xy[k], scans[i].xy[k + 1], 0)});
    const carto::sensor::PointCloud full(q);
    const carto::sensor::PointCloud filtered = carto::sensor::AdaptiveVoxelFilter(full, avf);
    const Pose G = scans[i].gt;
    for (size_t k = 0; k < pert.size(); ++k)
      for (int rep = 0; rep < (k == 0 ? 1 : reps); ++rep) {
        const double a = U(rng);
        const Pose S{G.x + pert[k].first * std::cos(a), G.y + pert[k].first * std::sin(a),
                     wrap(G.t + (coin(rng) ? 1 : -1) * pert[k].second)};
        for (int m = 0; m < 5; ++m) {
          const auto c0 = clock();
          Pose E = S;
          if (m <= 2) {
            carto::transform::Rigid2d init = R2(S), est;
            ceres::Solver::Summary summary;
            if (m == 2) {
              m_csm->Match(init, filtered, grid, &est);
              init = est;
            }
            (m == 1 ? m_ceres_np : m_ceres)->Match(init.translation(), init, filtered, grid, &est, &summary);
            E = P2(est);
          } else {
            E = our_match(vm, scans[i].xy, S, m - 3);
          }
          const double dt = std::chrono::duration<double>(clock() - c0).count();
          out[m][k].push_back({std::hypot(E.x - G.x, E.y - G.y), std::fabs(wrap(E.t - G.t)), dt});
        }
      }
  }
  std::printf("{\"tests\": %d, \"query_points_full_vs_filtered\": \"see per-scan\", \"results\": [", tests);
  bool first = true;
  for (int m = 0; m < 5; ++m)
    for (size_t k = 0; k < pert.size(); ++k) {
      auto& v = out[m][k];
      if (v.empty()) continue;
      std::vector<double> et, er;
      double tsum = 0;
      int fail = 0;
      for (auto& e : v) et.push_back(e[0]), er.push_back(e[1]), tsum += e[2], fail += (e[0] > 0.05 || e[1] > 0.0175);
      std::sort(et.begin(), et.end());
      std::sort(er.begin(), er.end());
      std::printf("%s{\"method\": \"%s\", \"pert_m\": %.2f, \"pert_deg\": %.0f, \"n\": %zu, \"err_cm_p50\": %.3f, "
                  "\"err_cm_p95\": %.3f, \"yaw_deg_p50\": %.4f, \"yaw_deg_p95\": %.4f, \"fail_pct\": %.1f, "
                  "\"ms\": %.3f}",
                  first ? "" : ", ", names[m], pert[k].first, pert[k].second * 180 / M_PI, v.size(),
                  et[v.size() / 2] * 100, et[v.size() * 95 / 100] * 100, er[v.size() / 2] * 180 / M_PI,
                  er[v.size() * 95 / 100] * 180 / M_PI, 100.0 * fail / v.size(), 1e3 * tsum / v.size());
      first = false;
    }
  std::printf("]}\n");
  return 0;
}
