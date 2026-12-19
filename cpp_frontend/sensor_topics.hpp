#pragma once
// Sensor topics over fastmq (docs/process_split.md): what a data loader or a driver publishes and ct_frontend reads
// with `fastmq:PREFIX` as its input. Queue mode (one subscriber, back-pressure): the publisher waits while SLAM has not
// taken the messages, so nothing is lost and the sensor clock follows SLAM when SLAM is slower.
//
//   PREFIX.meta   once, first: scan count, beams, period, stamps of the first and last scan, beam angles and times
//   PREFIX.scan   per scan: index, stamp, the per-scan odometry pose, ranges; then one END message
//   PREFIX.odom   the odometry stream, stamped (optional covariance); then one END message
//
// Messages are fastmq::Blob<N> (a 16-byte header: size, type, timestamp; then the payload), the Python binding's type,
// so a Python driver or viewer can use the same topics. The payloads below are standard-layout structs followed by
// arrays; every number is little-endian (x86_64, arm64).
#include <fastmq/fastmq.hpp>
#include <fastmq/fastmq_blob.hpp>

#include <cstdint>
#include <cstring>
#include <string>

namespace sensor_topics {

enum MsgType : uint32_t { META = 1, SCAN = 2, ODOM = 3, END = 4 };

constexpr size_t kMetaBytes = 65536, kScanBytes = 16384, kOdomBytes = 256;
constexpr size_t kMetaCap = 4, kScanCap = 64, kOdomCap = 1024;
using MetaBlob = fastmq::Blob<kMetaBytes>;
using ScanBlob = fastmq::Blob<kScanBytes>;
using OdomBlob = fastmq::Blob<kOdomBytes>;

// META payload: MetaHead, then double angles[beams], then double beam_time[beams]
struct MetaHead {
  uint32_t n_scans, beams;
  double scan_period;    // the file's nominal period (Data::dt)
  double period_median;  // the median interval between scans (ct_frontend's budget)
  double t_first, t_last;
  uint32_t has_stream;   // an odometry stream follows on PREFIX.odom
  uint32_t has_cov;      // its messages carry covariances
  double speed;          // the replay speed (0: as fast as SLAM takes it)
};
// SCAN payload: ScanHead, then float ranges[beams]
struct ScanHead {
  int32_t index;
  uint32_t beams;
  double stamp;
  double odom[3];  // the per-scan odometry (the laser pose by odometry at the scan, as in the file)
};
// ODOM payload
struct OdomMsg {
  double stamp, x, y, th;
  uint32_t has_cov, pad;
  double cov[6];  // motion since the previous message, body frame: xx xy xt yy yt tt
};

inline std::string topic(const std::string& prefix, const char* name) { return prefix + "." + name; }

constexpr size_t max_beams() { return (kScanBytes - sizeof(ScanHead)) / sizeof(float); }

}  // namespace sensor_topics
