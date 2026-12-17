// How well does a map support localization? (map quality measured by localization, not by wall thickness)
//
//   loc_eval <bench.bin from bench_prep.py --traj <est.tum> --all> [--every 10] [--restarts 8] [--pert 0.05 0.035]
//
// The map is every scan not flagged as a test (bench_prep --all: even scans) placed at the trajectory's poses (our voxel map, block covariances); the test scans
// are odd scans (never in the map). Each test scan is localized (rigid GICP, no prior) from the trajectory's pose and
// from `restarts` starts perturbed by up to `pert` (m, rad). Reported over the test scans:
//   sigma_weak   uncertainty of the localized pose along its weakest direction, from the match information
//                (Gauss-Newton Hessian at the solution; beams treated as independent, so absolute values are
//                optimistic: compare maps, not numbers)
//   spread       RMS distance of the converged restart poses from their mean: how ambiguous the minimum is
//   ambiguous    fraction of scans with a restart converging more than 1 cm / 0.1 deg away from the others' mean
//   offset       distance between the map-localized pose and the trajectory's own pose (map self-consistency)

#define main ct_frontend_main
#include "ct_frontend.cpp"
#undef main
#include <random>

namespace {

struct Scan {
  Pose p;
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
    double q[3];
    int32_t tm[2];
    if (std::fread(q, 8, 3, f) != 3 || std::fread(tm, 4, 2, f) != 2) break;
    s.p = {q[0], q[1], q[2]};
    s.test = tm[0] != 0;
    s.xy.resize(2 * (size_t)tm[1]);
    if (std::fread(s.xy.data(), 4, s.xy.size(), f) != s.xy.size()) break;
    v.push_back(std::move(s));
  }
  std::fclose(f);
  return v;
}

// rigid GICP against the voxel map; returns false if it lost the map; H = information at the solution (m, rad)
bool locate(VoxelMap& vm, const std::vector<float>& xy, Pose& T, double H3[3][3]) {
  double kappa = 0.05;
  std::vector<double> absr;
  for (int it = 0; it < 25; ++it) {
    vm.new_scan();
    double H[6][6] = {}, g[6] = {};
    absr.clear();
    int n = 0;
    const double c = std::cos(T.t), s = std::sin(T.t);
    for (size_t i = 0; i < xy.size(); i += 2) {
      const double X = T.x + c * xy[i] - s * xy[i + 1], Y = T.y + s * xy[i] + c * xy[i + 1];
      const Line& L = vm.line(X, Y);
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
      const double Jx[3] = {1, 0, -s * xy[i] - c * xy[i + 1]}, Jy[3] = {0, 1, c * xy[i] - s * xy[i + 1]};
      for (int a = 0; a < 3; ++a) {
        const double ox = o11 * Jx[a] + o12 * Jy[a], oy = o12 * Jx[a] + o22 * Jy[a];
        g[a] += w * (ox * rx + oy * ry);
        for (int b = 0; b < 3; ++b) H[a][b] += w * (ox * Jx[b] + oy * Jy[b]);
      }
      ++n;
    }
    if (n < 50) return false;
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b) H3[a][b] = H[a][b];
    for (int r = 3; r < 6; ++r) H[r][r] = 1;
    for (int r = 0; r < 3; ++r) H[r][r] += 1e-9;
    double st[6];
    for (double& v : g) v = -v;
    if (!solve6(H, g, st)) return false;
    T = {T.x + st[0], T.y + st[1], wrap(T.t + st[2])};
    std::nth_element(absr.begin(), absr.begin() + absr.size() / 2, absr.end());
    kappa = std::max(1.4826 * absr[absr.size() / 2], 0.005);
    if (std::max({std::fabs(st[0]), std::fabs(st[1]), std::fabs(st[2])}) < 1e-6) break;
  }
  return true;
}

double pct(std::vector<double> v, double q) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, (size_t)(q * v.size()))];
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s bench.bin [--every k] [--restarts r] [--pert m rad]\n", argv[0]);
    return 2;
  }
  int every = 10, restarts = 8;
  double pt = 0.05, pr = 0.035;
  std::string dump;
  for (int a = 2; a < argc; ++a) {
    const std::string s = argv[a];
    if (s == "--every") every = std::atoi(argv[++a]);
    else if (s == "--restarts") restarts = std::atoi(argv[++a]);
    else if (s == "--pert") pt = std::atof(argv[++a]), pr = std::atof(argv[++a]);
    else if (s == "--dump") dump = argv[++a];
  }
  const auto scans = load_bench(argv[1]);
  Params P;
  P.nmax = 100000;
  VoxelMap vm(P);
  for (size_t i = 0; i < scans.size(); ++i) {  // map: the scans not flagged as tests (never a test scan)
    const Scan& S = scans[i];
    if (S.test) continue;
    const double c = std::cos(S.p.t), s = std::sin(S.p.t);
    for (size_t k = 0; k < S.xy.size(); k += 2)
      vm.add(S.p.x + c * S.xy[k] - s * S.xy[k + 1], S.p.y + s * S.xy[k] + c * S.xy[k + 1]);
  }
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> U(-1, 1);
  std::vector<double> sweak, sth, spread, offset, offth;
  FILE* fdump = dump.empty() ? nullptr : std::fopen(dump.c_str(), "w");
  int tests = 0, lost = 0, amb = 0, idx = 0;
  for (size_t i = 0; i < scans.size(); ++i) {
    if (!scans[i].test || (idx++ % every)) continue;
    ++tests;
    Pose T = scans[i].p;
    double H[3][3];
    if (!locate(vm, scans[i].xy, T, H)) { ++lost; continue; }
    // covariance from the information (translation block and heading)
    const double a = H[0][0], b = H[0][1], c = H[1][1];
    const double det = a * H[1][1] * H[2][2] + 2 * H[0][1] * H[1][2] * H[0][2] - H[0][2] * H[0][2] * c -
                       H[1][2] * H[1][2] * a - H[0][1] * H[0][1] * H[2][2];
    // full 3x3 inverse (cofactors) for the marginal translation covariance
    const double C00 = (c * H[2][2] - H[1][2] * H[1][2]) / det, C01 = -(b * H[2][2] - H[0][2] * H[1][2]) / det,
                 C11 = (a * H[2][2] - H[0][2] * H[0][2]) / det, C22 = (a * c - b * b) / det;
    const double tr = C00 + C11, dsc = std::sqrt(std::max(0.25 * (C00 - C11) * (C00 - C11) + C01 * C01, 0.0));
    sweak.push_back(std::sqrt(std::max(0.5 * tr + dsc, 0.0)));
    sth.push_back(std::sqrt(std::max(C22, 0.0)));
    offset.push_back(std::hypot(T.x - scans[i].p.x, T.y - scans[i].p.y));
    offth.push_back(std::fabs(wrap(T.t - scans[i].p.t)));
    if (fdump) {  // x y yaw sigma_weak(m) weak-direction angle(rad) sigma_yaw(rad) offset(m)
      const double lw = 0.5 * tr + dsc;
      double vx = C01, vy = lw - C00;
      if (std::hypot(vx, vy) < 1e-15) vx = lw - C11, vy = C01;
      std::fprintf(fdump, "%.4f %.4f %.5f %.6g %.4f %.6g %.6g\n", scans[i].p.x, scans[i].p.y, scans[i].p.t,
                   std::sqrt(std::max(lw, 0.0)), std::atan2(vy, vx), std::sqrt(std::max(C22, 0.0)),
                   std::hypot(T.x - scans[i].p.x, T.y - scans[i].p.y));
    }
    // restarts
    std::vector<Pose> res;
    for (int k = 0; k < restarts; ++k) {
      Pose S{T.x + pt * U(rng), T.y + pt * U(rng), wrap(T.t + pr * U(rng))};
      double Hk[3][3];
      if (locate(vm, scans[i].xy, S, Hk)) res.push_back(S);
    }
    if (res.empty()) continue;
    double mx = 0, my = 0, mt = 0;
    for (auto& q : res) mx += q.x, my += q.y, mt += wrap(q.t - T.t);
    mx /= res.size(), my /= res.size(), mt /= res.size();
    double ss = 0;
    bool a1 = false;
    for (auto& q : res) {
      const double d = std::hypot(q.x - mx, q.y - my);
      ss += d * d;
      a1 |= d > 0.01 || std::fabs(wrap(q.t - T.t) - mt) > 0.00175;
    }
    spread.push_back(std::sqrt(ss / res.size()));
    amb += a1;
  }
  if (fdump) std::fclose(fdump);
  std::printf("{\"tests\": %d, \"lost\": %d, \"sigma_weak_mm_p50\": %.3f, \"sigma_weak_mm_p90\": %.3f, "
              "\"sigma_yaw_mdeg_p50\": %.3f, \"spread_mm_p50\": %.3f, \"spread_mm_p90\": %.3f, \"ambiguous_pct\": %.1f, "
              "\"offset_mm_p50\": %.2f, \"offset_mm_p90\": %.2f, \"offset_yaw_mdeg_p50\": %.2f}\n",
              tests, lost, pct(sweak, 0.5) * 1e3, pct(sweak, 0.9) * 1e3, pct(sth, 0.5) * 180e3 / M_PI,
              pct(spread, 0.5) * 1e3, pct(spread, 0.9) * 1e3, 100.0 * amb / std::max(tests - lost, 1),
              pct(offset, 0.5) * 1e3, pct(offset, 0.9) * 1e3, pct(offth, 0.5) * 180e3 / M_PI);
  return 0;
}
