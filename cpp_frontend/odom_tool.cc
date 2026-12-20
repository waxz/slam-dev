// The shared odometry module on a scan file: its checks and the per-scan odometry with covariance.
//
//   odom_tool <scans.bin> [--out per_scan.bin] [--tau S] [--no-gyro] [--inflate F] [--causal]
//
// Prints the module's report (JSON: rates, gaps, frozen, catch-ups, slip, gyro gain / sign / bias). With --out writes,
// per scan: int32 n; then n x (f64 t, f64 x, f64 y, f64 th, f64 C[9], u32 flags): the odometry pose at the scan stamp
// + tau (the increments chained from the first scan: with the gyro, its heading), the covariance of the increment
// from the previous scan (body frame at the previous scan: along, sideways, heading) and the flags it spans.
// Offline by default (every message known); --causal queries each increment with only what has arrived by its end.
// Needs the scan file's ODS1 block (the odometry stream); without one the per-scan poses are used as the stream.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "odometry.hpp"
#include "scan_file.hpp"

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s scans.bin [--out f] [--tau s] [--no-gyro] [--inflate f] [--causal]\n", argv[0]);
    return 2;
  }
  std::string out;
  double tau = 0;
  bool causal = false;
  odom::Model M;
  for (int a = 2; a < argc; ++a) {
    const std::string s = argv[a];
    if (s == "--out" && a + 1 < argc) out = argv[++a];
    else if (s == "--tau" && a + 1 < argc) tau = std::atof(argv[++a]);
    else if (s == "--no-gyro") M.use_gyro = false;
    else if (s == "--inflate" && a + 1 < argc) M.flag_inflate = std::atof(argv[++a]);
    else if (s == "--causal") causal = true;
    else { std::fprintf(stderr, "unknown option %s\n", s.c_str()); return 2; }
  }
  Data d;
  if (!load(argv[1], d)) { std::fprintf(stderr, "cannot read %s\n", argv[1]); return 1; }
  odom::Stream os;
  os.m = M;
  if (d.os_t.size() >= 2) os.set(d.os_t, d.os_p, d.os_cov);
  else os.set(d.t, d.odom);  // no stream: the per-scan poses
  size_t gy = 0;
  if (!causal) {
    os.set_gyro(d.gy_t, d.gy_z);
    gy = d.gy_t.size();
  }
  FILE* fo = out.empty() ? nullptr : std::fopen(out.c_str(), "wb");
  if (!out.empty() && !fo) { std::fprintf(stderr, "cannot write %s\n", out.c_str()); return 1; }
  const int32_t n = d.n;
  if (fo) std::fwrite(&n, 4, 1, fo);
  odom::Pose pose;
  int n_gyro = 0;
  for (int i = 0; i < n; ++i) {
    double C[9] = {0};
    uint32_t fl = 0;
    if (i > 0) {
      const double avail = causal ? d.t[i] + tau : 1e300;
      while (causal && gy < d.gy_t.size() && d.gy_t[gy] <= avail + 0.05) os.append_gyro(d.gy_t[gy], d.gy_z[gy]), ++gy;
      const auto A = os.at(d.t[i - 1] + tau, avail), B = os.at(d.t[i] + tau, avail);
      odom::Pose du;
      n_gyro += os.increment(A, B, du, C, &fl);
      pose = odom::comp(pose, du);
    }
    if (fo) {
      const double rec[4] = {d.t[i], pose.x, pose.y, pose.t};
      std::fwrite(rec, 8, 4, fo), std::fwrite(C, 8, 9, fo), std::fwrite(&fl, 4, 1, fo);
    }
  }
  if (fo) std::fclose(fo);
  if (causal) os.recheck();
  std::printf("%s\n", os.report_json().c_str());
  std::fprintf(stderr, "%d scans, %d increments with the gyro heading\n", n, n_gyro);
  return 0;
}
