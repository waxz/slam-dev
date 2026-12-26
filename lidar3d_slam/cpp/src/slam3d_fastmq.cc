// slam3d_fastmq: the 3-D SLAM of slam3d, live on the lio topics (slam-dev lio/include/lio_msgs.hpp), as lio_ref and
// glim_ref run in the web UI.
//
//   slam3d_fastmq --config FILE [--set key=value ...] [--prefix lio] [--out DIR] [--pub OUT] [--odometry-only] [--newest]
//
//   inputs   PREFIX.meta (T_imu_lidar), PREFIX.lidar, PREFIX.imu. The records are merged by stamp and go through the
//            reader slam3d uses, so the poses are the same as slam3d's on the recording. A sweep is processed when the
//            next one has arrived (its IMU samples reach to there): one sweep period of latency.
//   OUT/     traj.tum (the front end, every sweep), dump/traj_imu.txt (after the pose graph), a JSON summary on stdout
//   --newest one sweep waits at most, the newest: when the program is too slow, older ones are left out (and counted), their
//            IMU samples are kept. Without it every sweep is worked off, however late, as in a replay that must be exact.
//   --pub    OUT.odom, OUT.scan, OUT.diag, never blocking (a message nobody took is dropped and counted)
//
// Poses are the IMU's, in the world frame of the IMU at the start, stamped at the time in the sweep they belong to
// (desk.ref). LioDiag: res_mean is the rms point-to-plane residual; sigma_* come from the match's information alone (no
// filter); v is the difference of consecutive poses; no accelerometer bias, gravity or map size is estimated (0).
// SIGINT / SIGTERM: stop reading, solve the pose graph, write the outputs.
#include <signal.h>
#include <sys/mman.h>

#include <Eigen/Geometry>
#include <atomic>
#include <deque>
#include <filesystem>
#include <thread>

#include <fastmq/fastmq.hpp>
#include <fastmq/fastmq_blob.hpp>

#include "l3d/io.hpp"
#include "l3d/pipeline.hpp"
#include "lio_msgs.hpp"

namespace lm = lio_msgs;
namespace fs = std::filesystem;
using namespace l3d;
using MetaBlob = fastmq::Blob<lm::kMetaBytes>;
using SmallBlob = fastmq::Blob<lm::kSmallBytes>;
using DiagBlob = fastmq::Blob<lm::kDiagBytes>;
using Clock = std::chrono::steady_clock;

namespace {
std::atomic<bool> g_stop{false};

// The two topics as one stream of records in stamp order, as a recording holds them.
class TopicSource : public RecordSource {
public:
  long n_lidar = 0, n_imu = 0, n_bad = 0, n_skipped = 0;
  bool newest = false;
  ImuRotation imu_rot;
  explicit TopicSource(const std::string &prefix)
      : RecordSource(0), lidar_(lm::topic(prefix, "lidar"), options()), imu_(lm::topic(prefix, "imu"), options()) {}
  static fastmq::NodeOptions options() {
    fastmq::NodeOptions o;
    o.connect_timeout = std::chrono::milliseconds(30000);
    return o;
  }

protected:
  bool record(Record &r) override {
    for (;;) {
      bool got = false;
      while (!imu_end_ && imus_.size() < 4096 && imu_.try_receive(blob_)) {
        got = true;
        if (blob_.type == lm::END) {
          imu_end_ = true;
          break;
        }
        lm::ImuMsg m;
        std::memcpy(&m, blob_.data, sizeof m);
        ImuSample s{m.stamp, Vec3(m.gyro[0], m.gyro[1], m.gyro[2]), Vec3(m.acc[0], m.acc[1], m.acc[2])};
        imu_rot.apply(s);
        imus_.push_back(s);
        ++n_imu;
      }
      // newest: a later sweep takes the place of the one that waits
      for (bool more = true; more && !lidar_end_ && (!have_sweep_ || newest);) {
        more = false;
        lidar_.receive_zero_copy(
            [&](const fastmq::FrameDescriptor &d, const uint8_t *p) {
              got = more = true;
              if (d.payload_type == lm::END) {
                lidar_end_ = true;
                return;
              }
              Frame f;
              if (!parse_lidar((const char *)p, d.byte_length, f)) {
                ++n_bad;
                return;
              }
              n_skipped += have_sweep_;
              sweep_ = std::move(f), have_sweep_ = true, ++n_lidar;
            },
            std::chrono::milliseconds(0));
        more &= newest;
      }
      // the earlier of the two; an IMU sample waits until a sweep (or the end) says it is the earlier one, and back
      if (!imus_.empty() && (lidar_end_ || have_sweep_) && (!have_sweep_ || imus_.front().t <= sweep_.stamp)) {
        r.kind = 2, r.stamp = imus_.front().t, r.imu = imus_.front();
        imus_.pop_front();
        return true;
      }
      if (have_sweep_ && (!imus_.empty() || imu_end_)) {
        r.kind = 1, r.stamp = sweep_.stamp, r.sweep = std::move(sweep_);
        sweep_ = Frame();
        have_sweep_ = false;
        return true;
      }
      if ((lidar_end_ && imu_end_ && imus_.empty() && !have_sweep_) || g_stop)
        return false;
      if (!got)
        std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
  }

private:
  fastmq::ArenaSubscriber<lm::kArenaCap, lm::kArenaBytes> lidar_;
  fastmq::InlineSubscriber<SmallBlob, lm::kSmallCap> imu_;
  SmallBlob blob_{};
  std::deque<ImuSample> imus_;
  Frame sweep_;
  bool have_sweep_ = false, lidar_end_ = false, imu_end_ = false;
};

void write_tum(const fs::path &path, const std::vector<double> &t, const std::vector<Mat4> &T) {
  std::ofstream f(path);
  for (size_t i = 0; i < T.size(); ++i) {
    const Eigen::Quaterniond q(rot(T[i]));
    char b[256];
    std::snprintf(b, sizeof b, "%.9f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n", t[i], T[i](0, 3), T[i](1, 3), T[i](2, 3), q.x(),
                  q.y(), q.z(), q.w());
    f << b;
  }
}

struct Output {
  fastmq::InlinePublisher<SmallBlob, lm::kSmallCap> odom;
  fastmq::InlinePublisher<DiagBlob, lm::kDiagCap> diag;
  fastmq::ArenaPublisher<lm::kArenaCap, lm::kArenaBytes> scan;
  long odom_drop = 0, scan_drop = 0, diag_drop = 0;
  explicit Output(const std::string &p) : odom(lm::topic(p, "odom")), diag(lm::topic(p, "diag")), scan(lm::topic(p, "scan")) {}

  template <class Pub, class Msg> static bool send(Pub &pub, const Msg &m) {
    static_assert(sizeof(Msg) <= lm::kDiagBytes);
    typename std::conditional<sizeof(Msg) == sizeof(lm::LioDiag), DiagBlob, SmallBlob>::type b;
    b.size = sizeof m, b.type = lm::DATA, b.timestamp_ns = 0;
    std::memcpy(b.data, &m, sizeof m);
    return pub.publish(b, std::chrono::milliseconds(0));
  }
  void cloud(uint32_t seq, double stamp, const Cloud &world, const Mat4 &T) {
    fastmq::ArenaPublisher<lm::kArenaCap, lm::kArenaBytes>::ClaimedFrame fr{};
    const uint32_t n = (uint32_t)world.size();
    if (n == 0)
      return;
    if (!scan.try_claim(sizeof(lm::LidarHead) + n * sizeof(lm::Point), fr)) {
      ++scan_drop;
      return;
    }
    const lm::LidarHead h{lm::kVersion, seq, n, 0, stamp, 0.0};
    std::memcpy(fr.payload_ptr, &h, sizeof h);
    for (uint32_t i = 0; i < n; ++i) {
      const Vec3 q = apply(T, world[i]);
      const lm::Point p{(float)q.x(), (float)q.y(), (float)q.z(), 0.f, 0, 0};
      std::memcpy(fr.payload_ptr + sizeof h + i * sizeof p, &p, sizeof p);
    }
    scan.publish(fr, lm::DATA, n, 0, 0);
  }
};
} // namespace

int main(int argc, char **argv) {
  std::string prefix = "lio", out = ".", pub, config;
  bool newest = false;
  Params p;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      auto next = [&]() -> std::string {
        if (i + 1 >= argc)
          throw std::runtime_error("missing value for " + a);
        return argv[++i];
      };
      if (a == "--config")
        p.load(config = next());
      else if (a == "--set")
        p.set(next());
      else if (a == "--prefix")
        prefix = next();
      else if (a == "--out")
        out = next();
      else if (a == "--pub")
        pub = next();
      else if (a == "--newest")
        newest = true;
      else if (a == "--odometry-only")
        p.num["backend"] = 0;
      else
        throw std::runtime_error("unknown option " + a);
    }
    if (config.empty())
      throw std::runtime_error("--config is required");
  } catch (const std::exception &e) {
    std::fprintf(stderr, "error: %s\nusage: %s --config FILE [--set key=value ...] [--prefix lio] [--out DIR] [--pub OUT] "
                         "[--odometry-only] [--newest]\n", e.what(), argv[0]);
    return 2;
  }
  struct sigaction sa{};
  sa.sa_handler = [](int) { g_stop = true; };
  sigaction(SIGINT, &sa, nullptr), sigaction(SIGTERM, &sa, nullptr);
  try {
    SlamPipeline pipe(p);
    std::fprintf(stderr, "waiting for %s.* ...\n", prefix.c_str());
    fastmq::InlineSubscriber<MetaBlob, lm::kMetaCap> meta_sub(lm::topic(prefix, "meta"), TopicSource::options());
    TopicSource src(prefix);
    src.newest = newest;
    std::unique_ptr<Output> o;
    if (!pub.empty()) {
      for (const char *t : {"odom", "scan", "diag"})
        shm_unlink(lm::topic(pub, t).c_str());
      o = std::make_unique<Output>(pub);
      std::fprintf(stderr, "publishing on %s.{odom,scan,diag}\n", pub.c_str()); // readers attach after this line
    }
    Mat4 T_il = Mat4::Identity(); // IMU <- lidar
    {
      auto m = std::make_unique<MetaBlob>();
      if (!meta_sub.receive(*m, std::chrono::milliseconds(30000)) ||
          !meta_T_imu_lidar(std::string((const char *)m->data, m->size), T_il))
        std::fprintf(stderr, "no T_imu_lidar in the metadata: the IMU and the lidar are taken as one frame\n");
    }
    src.imu_rot.set(T_il);
    const Mat4 T_li = inv(T_il);
    fs::create_directories(out);

    std::vector<double> stamps;
    std::vector<Mat4> traj;
    const double ref = p.get("desk.ref", 0.0);
    double last_start = 0, last_imu = 0, sum_ms = 0;
    const auto w0 = Clock::now();
    std::vector<double> ready; // wall clock minus the sweep's end when its pose is ready: only differences mean anything
    for (Frame f; !g_stop && src.next(f);) {
      const Mat4 Tw = pipe.process(f);
      const SweepInfo &s = pipe.info.back();
      ready.push_back(std::chrono::duration<double>(Clock::now() - w0).count() - f.stamp - f.span);
      sum_ms += s.ms;
      const Mat4 T = T_il * Tw * T_li;
      const double stamp = f.stamp + ref * f.span, dt = traj.empty() ? 0.0 : stamp - stamps.back();
      const Vec3 v = dt > 0 ? Vec3((trans(T) - trans(traj.back())) / dt) : Vec3(Vec3::Zero());
      const uint32_t seq = (uint32_t)traj.size();
      if (o) {
        const Eigen::Quaterniond q(rot(T));
        lm::OdomMsg om{};
        om.stamp = stamp, om.seq = seq;
        for (int k = 0; k < 3; ++k)
          om.p[k] = T(k, 3), om.v[k] = v(k);
        om.q[0] = q.x(), om.q[1] = q.y(), om.q[2] = q.z(), om.q[3] = q.w();
        o->odom_drop += !Output::send(o->odom, om);
        o->cloud(seq, stamp, pipe.last_world, T_il);

        lm::LioDiag d{};
        d.version = lm::kDiagVersion, d.seq = seq, d.stamp = stamp;
        d.ms[0] = (float)s.ms_pre, d.ms[2] = (float)s.ms_match, d.ms[3] = (float)s.ms_map, d.ms[4] = (float)s.ms;
        d.points_in = (uint32_t)f.points.size(), d.points_down = (uint32_t)s.points, d.effective = (uint32_t)s.n;
        d.imu_samples = f.imu.size() > 2 ? (uint32_t)f.imu.size() - 2 : 0; // without the grid's two ends
        for (size_t k = 1; k + 1 < f.imu.size(); ++k) { // measured samples only, from the previous sweep's last one on
          const double ts = f.stamp + f.imu[k].t;
          if (last_imu > 0)
            d.imu_gap_max = std::max(d.imu_gap_max, (float)(ts - last_imu));
          last_imu = ts;
        }
        d.res_mean = (float)s.rms;
        if (s.n > 0) {
          const Eigen::Vector3d er = Eigen::SelfAdjointEigenSolver<Mat3>(s.H.topLeftCorner<3, 3>()).eigenvalues(),
                                et = Eigen::SelfAdjointEigenSolver<Mat3>(s.H.bottomRightCorner<3, 3>()).eigenvalues();
          const Mat6 C = (s.H + 1e-6 * Mat6::Identity()).inverse() * s.rms * s.rms;
          for (int k = 0; k < 3; ++k) {
            d.info_r[k] = (float)er(k), d.info_t[k] = (float)et(k);
            d.sigma_r[k] = (float)std::sqrt(std::max(0.0, C(k, k)));
            d.sigma_p[k] = (float)std::sqrt(std::max(0.0, C(3 + k, 3 + k)));
          }
          if (et(0) < 0.02 * et(2))
            d.flags |= lm::DEGENERATE;
        }
        const Mat3 R = rot(T);
        d.rpy[0] = std::atan2(R(2, 1), R(2, 2)), d.rpy[1] = -std::asin(std::max(-1.0, std::min(1.0, R(2, 0))));
        d.rpy[2] = std::atan2(R(1, 0), R(0, 0));
        if (const auto *im = dynamic_cast<const ImuOdometry *>(&pipe.odometry()))
          for (int k = 0; k < 3; ++k)
            d.bg[k] = (rot(T_il) * im->bias)(k);
        for (int k = 0; k < 3; ++k)
          d.p[k] = T(k, 3), d.v[k] = v(k);
        d.period_s = traj.empty() ? 0.f : (float)(f.stamp - last_start);
        if (seq > 0 && s.n < 50)
          d.flags |= lm::FEW_MATCHES;
        if (d.imu_gap_max > 0.05f)
          d.flags |= lm::IMU_GAP;
        if (v.norm() > 30)
          d.flags |= lm::DIVERGING;
        if (d.period_s > 0 && s.ms > 1e3 * d.period_s)
          d.flags |= lm::SLOW;
        if (s.points == 0)
          d.flags |= lm::NO_POINTS;
        if (s.lost)
          d.flags |= lm::LOST;
        o->diag_drop += !Output::send(o->diag, d);
      }
      last_start = f.stamp;
      stamps.push_back(stamp), traj.push_back(T);
    }
    write_tum(fs::path(out) / "traj.tum", stamps, traj);
    const auto f0 = Clock::now();
    pipe.finalize();
    const double final_s = std::chrono::duration<double>(Clock::now() - f0).count();
    size_t loops = 0, kfs = 0;
    if (pipe.backend) {
      std::vector<Mat4> opt;
      for (const Mat4 &T : pipe.poses_opt)
        opt.push_back(T_il * T * T_li);
      fs::create_directories(fs::path(out) / "dump");
      write_tum(fs::path(out) / "dump" / "traj_imu.txt", stamps, opt);
      loops = pipe.backend->loops.size(), kfs = pipe.backend->kfs.size();
    }
    // how late a pose is, against the quickest one of the run (which still had to be computed)
    std::sort(ready.begin(), ready.end());
    const auto late = [&](double q) { return ready.empty() ? 0.0 : 1e3 * (ready[std::min(ready.size() - 1, (size_t)(q * ready.size()))] - ready[0]); };
    std::printf("{\"skipped\": %ld, \"late_ms\": [%.1f, %.1f, %.1f], ", src.n_skipped, late(0.5), late(0.95), late(1));
    std::printf("\"scans_processed\": %zu, \"imu\": %ld, \"lidar_rejected\": %ld, \"mean_ms\": %.3f, \"wall_s\": %.2f, "
                "\"lost\": %d, \"keyframes\": %zu, \"loops\": %zu, \"final_solve_s\": %.3f, \"odom_dropped\": %ld, "
                "\"scan_dropped\": %ld, \"diag_dropped\": %ld}\n",
                traj.size(), src.n_imu, src.n_bad, traj.empty() ? 0.0 : sum_ms / traj.size(),
                std::chrono::duration<double>(Clock::now() - w0).count(), pipe.rejected - pipe.rescued, kfs, loops, final_s,
                o ? o->odom_drop : 0, o ? o->scan_drop : 0, o ? o->diag_drop : 0);
  } catch (const std::exception &e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
  return 0;
}
