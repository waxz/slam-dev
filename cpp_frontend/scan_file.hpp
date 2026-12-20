#pragma once
// The SLAM input file (scans_odom_imu_bt.bin; cpp_frontend/run_cpp.py export): stamps, beam angles and times, ranges,
// the per-scan odometry, and optional blocks: ODS1 (the odometry stream with its own stamps) and IMU1 (the gyro's yaw
// rate with its stamps, as the mounting rotation gives it; odometry.hpp checks its sign). Read by ct_frontend,
// odom_tool and data_loader (which replays it over fastmq topics).
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

struct Data {
  int n = 0, N = 0;
  double dt = 0;
  std::vector<double> t, ang, beam_time, odom;
  std::vector<float> scans;
  // optional ODS1 block: the odometry stream (laser pose in the odometry frame at each message's own stamp) and,
  // if given, each message's covariance of the motion since the previous message (body frame, xx xy xt yy yt tt)
  std::vector<double> os_t, os_p, os_cov;
  // optional IMU1 block: gyro stamps and yaw rates (rad/s)
  std::vector<double> gy_t, gy_z;
};

inline bool load(const char* path, Data& d) {
  FILE* f = std::fopen(path, "rb");
  if (!f) return false;
  int32_t hdr[2];
  bool ok = std::fread(hdr, 4, 2, f) == 2;
  d.n = hdr[0]; d.N = hdr[1];
  ok = ok && std::fread(&d.dt, 8, 1, f) == 1;
  d.t.resize(d.n); d.ang.resize(d.N); d.beam_time.resize(d.N); d.scans.resize(static_cast<size_t>(d.n) * d.N);
  d.odom.resize(3 * static_cast<size_t>(d.n));
  ok = ok && std::fread(d.t.data(), 8, d.n, f) == static_cast<size_t>(d.n);
  ok = ok && std::fread(d.ang.data(), 8, d.N, f) == static_cast<size_t>(d.N);
  ok = ok && std::fread(d.beam_time.data(), 8, d.N, f) == static_cast<size_t>(d.N);
  ok = ok && std::fread(d.scans.data(), 4, d.scans.size(), f) == d.scans.size();
  ok = ok && std::fread(d.odom.data(), 8, d.odom.size(), f) == d.odom.size();
  // optional blocks, each at most once: ODS1, IMU1; nothing else may follow (the old format carried a start pose)
  bool seen_os = false, seen_imu = false;
  while (ok) {
    char magic[4];
    const size_t got = std::fread(magic, 1, 4, f);
    if (got == 0) break;
    int32_t h2[2];
    if (got == 4 && !seen_os && std::memcmp(magic, "ODS1", 4) == 0) {
      seen_os = true;
      ok = std::fread(h2, 4, 2, f) == 2 && h2[0] >= 0;
      if (ok) {
        const size_t m = static_cast<size_t>(h2[0]);
        d.os_t.resize(m), d.os_p.resize(3 * m);
        ok = std::fread(d.os_t.data(), 8, m, f) == m && std::fread(d.os_p.data(), 8, 3 * m, f) == 3 * m;
        if (ok && h2[1]) d.os_cov.resize(6 * m), ok = std::fread(d.os_cov.data(), 8, 6 * m, f) == 6 * m;
      }
    } else if (got == 4 && !seen_imu && std::memcmp(magic, "IMU1", 4) == 0) {
      seen_imu = true;
      ok = std::fread(h2, 4, 2, f) == 2 && h2[0] >= 0;
      if (ok) {
        const size_t m = static_cast<size_t>(h2[0]);
        d.gy_t.resize(m), d.gy_z.resize(m);
        ok = std::fread(d.gy_t.data(), 8, m, f) == m && std::fread(d.gy_z.data(), 8, m, f) == m;
      }
    } else {
      ok = false;
    }
  }
  std::fclose(f);
  return ok;
}

