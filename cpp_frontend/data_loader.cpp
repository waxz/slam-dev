// data_loader: replays a SLAM input file (scans_odom_imu_bt.bin) as a live sensor over fastmq topics
// (sensor_topics.hpp, docs/process_split.md):
//
//     data_loader in.bin [--prefix sensor] [--speed 1] [--scan-cap 64]
//
// Scans and odometry messages are published in stamp order, each at its stamp: wall time = start + (stamp - first
// stamp) / speed (--speed 0: as fast as the subscriber takes them). The topics are queue topics: when SLAM has not
// taken the messages the loader waits (back-pressure), so nothing is dropped and the sensor clock follows SLAM.
// Old segments of the same topics are removed at the start (a queue topic keeps its read position in the segment).
#include "scan_file.hpp"
#include "sensor_topics.hpp"

#include <sys/mman.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <time.h>
#include <vector>

namespace st = sensor_topics;

static uint64_t mono_ns() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

// publish with back-pressure: retry while the ring is full (the subscriber has not taken the messages yet)
template <class Pub, class Msg>
static void publish(Pub& pub, const Msg& m, long& waits) {
  while (!pub.publish(m, std::chrono::milliseconds(50))) ++waits;
}

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s in.bin [--prefix sensor] [--speed 1] [--scan-cap 64]\n", argv[0]);
    return 2;
  }
  std::string prefix = "sensor";
  double speed = 1.0;
  for (int a = 2; a < argc; ++a) {
    const std::string s = argv[a];
    if (s == "--prefix" && a + 1 < argc) prefix = argv[++a];
    else if (s == "--speed" && a + 1 < argc) speed = std::atof(argv[++a]);
    else { std::fprintf(stderr, "unknown option %s\n", s.c_str()); return 2; }
  }
  Data d;
  if (!load(argv[1], d)) { std::fprintf(stderr, "cannot read %s\n", argv[1]); return 1; }
  if ((size_t)d.N > st::max_beams()) { std::fprintf(stderr, "%d beams: at most %zu\n", d.N, st::max_beams()); return 1; }

  const std::string t_meta = st::topic(prefix, "meta"), t_scan = st::topic(prefix, "scan"), t_odom = st::topic(prefix, "odom");
  for (const std::string& t : {t_meta, t_scan, t_odom}) shm_unlink(t.c_str());  // a fresh run: fresh segments
  fastmq::InlinePublisher<st::MetaBlob, st::kMetaCap> meta(t_meta);
  fastmq::InlinePublisher<st::ScanBlob, st::kScanCap> scan(t_scan);
  fastmq::InlinePublisher<st::OdomBlob, st::kOdomCap> odom(t_odom);

  // META
  const bool stream = d.os_t.size() >= 2;
  std::vector<double> dts;
  for (int k = 1; k < d.n; ++k)
    if (d.t[k] > d.t[k - 1]) dts.push_back(d.t[k] - d.t[k - 1]);
  double med = 0.1;
  if (!dts.empty()) {
    std::nth_element(dts.begin(), dts.begin() + dts.size() / 2, dts.end());
    med = dts[dts.size() / 2];
  }
  long waits = 0;
  {
    auto* b = new st::MetaBlob{};
    st::MetaHead h{(uint32_t)d.n, (uint32_t)d.N, d.dt, med, d.t.front(), d.t.back(), (uint32_t)stream,
                   (uint32_t)!d.os_cov.empty(), speed};
    std::memcpy(b->data, &h, sizeof h);
    std::memcpy(b->data + sizeof h, d.ang.data(), 8 * (size_t)d.N);
    std::memcpy(b->data + sizeof h + 8 * (size_t)d.N, d.beam_time.data(), 8 * (size_t)d.N);
    b->size = (uint32_t)(sizeof h + 16 * (size_t)d.N), b->type = st::META, b->timestamp_ns = mono_ns();
    publish(meta, *b, waits);
    delete b;
  }

  // scans and odometry merged by stamp (an odometry message before a scan with the same stamp)
  const size_t m = stream ? d.os_t.size() : 0;
  size_t i = 0, k = 0;
  const double t0 = std::min(d.t.front(), m ? d.os_t.front() : d.t.front());
  const auto wall0 = std::chrono::steady_clock::now();
  auto* sb = new st::ScanBlob{};
  st::OdomBlob ob{};
  long n_scan = 0, n_odom = 0;
  while (i < (size_t)d.n || k < m) {
    const bool take_odom = k < m && (i >= (size_t)d.n || d.os_t[k] <= d.t[i]);
    const double stamp = take_odom ? d.os_t[k] : d.t[i];
    if (speed > 0) std::this_thread::sleep_until(wall0 + std::chrono::duration<double>((stamp - t0) / speed));
    if (take_odom) {
      st::OdomMsg o{d.os_t[k], d.os_p[3 * k], d.os_p[3 * k + 1], d.os_p[3 * k + 2], 0, 0, {}};
      if (!d.os_cov.empty()) { o.has_cov = 1; std::memcpy(o.cov, &d.os_cov[6 * k], sizeof o.cov); }
      std::memcpy(ob.data, &o, sizeof o);
      ob.size = sizeof o, ob.type = st::ODOM, ob.timestamp_ns = mono_ns();
      publish(odom, ob, waits);
      ++k, ++n_odom;
    } else {
      st::ScanHead h{(int32_t)i, (uint32_t)d.N, d.t[i], {d.odom[3 * i], d.odom[3 * i + 1], d.odom[3 * i + 2]}};
      std::memcpy(sb->data, &h, sizeof h);
      std::memcpy(sb->data + sizeof h, &d.scans[i * (size_t)d.N], 4 * (size_t)d.N);
      sb->size = (uint32_t)(sizeof h + 4 * (size_t)d.N), sb->type = st::SCAN, sb->timestamp_ns = mono_ns();
      publish(scan, *sb, waits);
      ++i, ++n_scan;
    }
  }
  sb->size = 0, sb->type = st::END, sb->timestamp_ns = mono_ns();
  publish(scan, *sb, waits);
  ob.size = 0, ob.type = st::END, ob.timestamp_ns = mono_ns();
  publish(odom, ob, waits);
  delete sb;
  const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
  std::fprintf(stderr, "data_loader: %ld scans, %ld odometry messages in %.1f s (log %.1f s, speed %.2fx), %ld waits\n",
               n_scan, n_odom, el, d.t.back() - t0, el > 0 ? (d.t.back() - t0) / el : 0.0, waits);
  // stay until SLAM has taken everything: a publisher that exits early would look like a crash to the subscriber
  std::this_thread::sleep_for(std::chrono::seconds(2));
  return 0;
}
