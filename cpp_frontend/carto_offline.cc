// Cartographer 2D without ROS: feeds a sim_generate.py sequence to cartographer::mapping::MapBuilder
// the same way cartographer_ros fed the bag written by cartographer/export_bag.py, so the numbers
// match the earlier ROS runs (cartographer/run_offline.sh + diag.lua).
//
//   scan   LaserScan stamped at t_i, beams swept over the period (time_increment = dt / N):
//          cloud time = time of the last beam, beam j at (j - (N-1)) dt / N (<= 0)
//   imu    each step's gyro repeated up to ~100 Hz over (t_i - dt, t_i], minus IMU_BIAS,
//          acceleration (ax, ay, 9.81)
//   odom   odometry pose at t_i (only if use_odometry)
//
// CARTO_EVENTS=<file>: also a live event stream for the SLAM viewer (slam_viewer/README.md, the same format as
// ct_frontend --events): progress with the live scan, submap clouds (the scans inserted into each submap, in the
// submap's frame), submap and node poses after each optimisation, and the loop closures (inter-submap constraints).
//
// CARTO_MIN_DT=<s>: scans fed at least this far apart (t'_i = max(t_i, t'_{i-1} + min_dt)); output times are mapped
// back to the log's stamps. Some logs (intel) have bursts of scans stamped microseconds apart, and Cartographer's
// pose extrapolator divides by that interval (spinning heading, NaN in the grids). Unset: the stamps as they are.
//
// Outputs: <out>_local.tum (local SLAM pose of every scan, from the callback) and
// <out>_global.tum (optimised node poses after the final optimisation, as pbstream_nodes.py).
// Times are written at the cloud time, as before.
//
// usage: carto_offline <in.bin> <out_prefix> <config_dir> <config.lua>
// input binary: int32 n, int32 N, float64 dt, float64 t[n], float64 ang[N], float64 beam_time[N], float32 scans[n*N],
//               float64 odom[n*3], float64 imu[n*3] (gyro_z, acc_x, acc_y)

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "cartographer/common/configuration_file_resolver.h"
#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/common/time.h"
#include "cartographer/mapping/map_builder.h"
#include "cartographer/mapping/map_builder_interface.h"
#include "cartographer/sensor/imu_data.h"
#include "cartographer/sensor/odometry_data.h"
#include "cartographer/sensor/timed_point_cloud_data.h"
#include "cartographer/transform/rigid_transform.h"
#include "cartographer/transform/transform.h"
#include <unordered_set>
#include <atomic>
#include <thread>

namespace carto = ::cartographer;
using SensorId = carto::mapping::TrajectoryBuilderInterface::SensorId;

namespace {

struct Data {
  int n = 0, N = 0;
  double dt = 0;
  std::vector<double> t, ang, beam_time, odom, imu;
  std::vector<float> scans;
};

bool load(const char* path, Data& d) {
  FILE* f = std::fopen(path, "rb");
  if (!f) return false;
  int32_t hdr[2];
  bool ok = std::fread(hdr, 4, 2, f) == 2;
  d.n = hdr[0];
  d.N = hdr[1];
  ok = ok && std::fread(&d.dt, 8, 1, f) == 1;
  d.t.resize(d.n);
  d.ang.resize(d.N);
  d.beam_time.resize(d.N);
  d.scans.resize(static_cast<size_t>(d.n) * d.N);
  d.odom.resize(3 * static_cast<size_t>(d.n));
  d.imu.resize(3 * static_cast<size_t>(d.n));
  ok = ok && std::fread(d.t.data(), 8, d.n, f) == static_cast<size_t>(d.n);
  ok = ok && std::fread(d.ang.data(), 8, d.N, f) == static_cast<size_t>(d.N);
  ok = ok && std::fread(d.beam_time.data(), 8, d.N, f) == static_cast<size_t>(d.N);
  ok = ok && std::fread(d.scans.data(), 4, d.scans.size(), f) == d.scans.size();
  ok = ok && std::fread(d.odom.data(), 8, d.odom.size(), f) == d.odom.size();
  ok = ok && std::fread(d.imu.data(), 8, d.imu.size(), f) == d.imu.size();
  std::fclose(f);
  return ok;
}

const double kShift = 1.0;  // as export_bag.py: avoid stamp 0
carto::common::Time T(double s) {
  return carto::common::FromUniversal(0) + carto::common::FromSeconds(s + kShift);
}
double S(carto::common::Time t) {
  return carto::common::ToSeconds(t - carto::common::FromUniversal(0)) - kShift;
}

double yaw(const Eigen::Quaterniond& q) {
  return std::atan2(2 * (q.w() * q.z() + q.x() * q.y()), 1 - 2 * (q.y() * q.y() + q.z() * q.z()));
}

void write_tum(const std::string& path, const std::vector<std::pair<double, carto::transform::Rigid3d>>& v) {
  FILE* f = std::fopen(path.c_str(), "w");
  for (const auto& [t, p] : v) {
    const double th = yaw(p.rotation());
    std::fprintf(f, "%.6f %.9f %.9f 0 0 0 %.12f %.12f\n", t, p.translation().x(), p.translation().y(),
                 std::sin(th / 2), std::cos(th / 2));
  }
  std::fclose(f);
}

}  // namespace

// ---------- the viewer's event stream (CARTO_EVENTS) ----------
struct Events {
  FILE* f = nullptr;
  int tid = 0;
  double t0 = 0, last_prog = -1, last_poses = -1;
  std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
  // per submap (index = submap_index): its points in its own frame (cm, a 5 cm grid), and whether it changed
  struct Sm {
    std::vector<int> pts;
    std::unordered_set<int64_t> cells;
    bool dirty = false, finished = false;
  };
  std::map<const carto::mapping::Submap*, int> index;
  std::vector<Sm> sms;
  std::set<std::pair<int, int>> loops_seen;  // (submap, node) of the inter-submap constraints already sent
  int loops = 0;
  // the newest local SLAM result (set by the callback, written by the main loop)
  bool fresh = false;
  int scan = 0;
  double t = 0;
  carto::transform::Rigid3d local;
  std::vector<Eigen::Vector3f> pts_local;

  double el() const { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(); }
  void insert(const carto::transform::Rigid3d& pose, const carto::sensor::RangeData& rd,
              const std::vector<std::shared_ptr<const carto::mapping::Submap>>& subs) {
    pts_local.clear();
    for (const auto& q : rd.returns) pts_local.push_back(q.position);
    for (const auto& s : subs) {
      auto it = index.find(s.get());
      if (it == index.end()) {
        it = index.emplace(s.get(), (int)sms.size()).first;
        sms.emplace_back();
        for (auto& o : index)  // the submaps no longer receiving scans are finished
          if (o.second < it->second - 1) sms[o.second].finished = true;
      }
      Sm& m = sms[it->second];
      const auto inv = s->local_pose().inverse();
      for (size_t k = 0; k < pts_local.size(); k += 2) {
        const Eigen::Vector3d p = inv * pts_local[k].cast<double>();
        const int x = (int)std::lround(p.x() * 100), y = (int)std::lround(p.y() * 100);
        const int64_t c = ((int64_t)((x + 1000000) / 5) << 32) | (uint32_t)((y + 1000000) / 5);
        if (!m.cells.insert(c).second) continue;
        m.pts.push_back(x), m.pts.push_back(y);
        m.dirty = true;
      }
    }
    (void)pose;
  }
  void sm_event(int id) {
    Sm& m = sms[id];
    std::string o = "{\"e\":\"sm\",\"id\":" + std::to_string(id) + ",\"pts\":[";
    for (size_t k = 0; k < m.pts.size(); ++k) o += (k ? "," : "") + std::to_string(m.pts[k]);
    o += "]}\n";
    std::fputs(o.c_str(), f);
    m.dirty = false;
  }
  void tick(carto::mapping::MapBuilderInterface& b, bool force) {
    if (!f) return;
    const double now = el();
    auto* pg = b.pose_graph();
    if (fresh && (force || now - last_prog >= 0.25)) {
      const auto g = pg->GetLocalToGlobalTransform(tid) * local;
      std::string o;
      char buf[200];
      std::snprintf(buf, sizeof(buf), "{\"e\":\"prog\",\"i\":%d,\"t\":%.3f,\"el\":%.2f,\"x\":%.3f,\"y\":%.3f,\"th\":%.4f,\"scan\":[",
                    scan, t, now, g.translation().x(), g.translation().y(), carto::transform::GetYaw(g));
      o = buf;
      const auto L2G = pg->GetLocalToGlobalTransform(tid);
      for (size_t k = 0; k < pts_local.size(); ++k) {
        const Eigen::Vector3d p = L2G * pts_local[k].cast<double>();
        o += (k ? "," : "") + std::to_string((int)std::lround(p.x() * 100)) + "," + std::to_string((int)std::lround(p.y() * 100));
      }
      o += "]}\n";
      std::fputs(o.c_str(), f);
      last_prog = now;
      fresh = false;
    }
    if (!(force || now - last_poses >= 1.0)) return;
    last_poses = now;
    for (size_t id = 0; id < sms.size(); ++id)  // finished submaps once; the open ones each second
      if (sms[id].dirty) sm_event((int)id);
    // poses: every submap (index order) and every 4th node
    const auto sp = pg->GetAllSubmapPoses();
    std::vector<carto::transform::Rigid3d> spose(sms.size());
    for (auto& o : index) spose[o.second] = pg->GetLocalToGlobalTransform(tid) * o.first->local_pose();
    for (const auto& e : sp)
      if (e.id.trajectory_id == tid && e.id.submap_index < (int)spose.size()) spose[e.id.submap_index] = e.data.pose;
    std::string o = "{\"e\":\"poses\",\"sm\":[";
    char buf[96];
    for (size_t k = 0; k < spose.size(); ++k) {
      std::snprintf(buf, sizeof(buf), "%s%.3f,%.3f,%.5f", k ? "," : "", spose[k].translation().x(), spose[k].translation().y(),
                    carto::transform::GetYaw(spose[k]));
      o += buf;
    }
    o += "],\"from\":0,\"traj\":[";
    const auto nodes = pg->GetTrajectoryNodePoses();
    std::map<int, carto::transform::Rigid3d> node_pose;
    int k = 0;
    for (const auto& e : nodes) {
      if (e.id.trajectory_id != tid) continue;
      node_pose[e.id.node_index] = e.data.global_pose;
      if (e.id.node_index % 4) continue;
      std::snprintf(buf, sizeof(buf), "%s%.3f,%.3f", k++ ? "," : "", e.data.global_pose.translation().x(),
                    e.data.global_pose.translation().y());
      o += buf;
    }
    o += "]}\n";
    std::fputs(o.c_str(), f);
    // loop closures: the inter-submap constraints not sent yet. p: the node's pose now; q: where the constraint puts it
    for (const auto& c : pg->constraints()) {
      if (c.tag != carto::mapping::PoseGraphInterface::Constraint::INTER_SUBMAP || c.node_id.trajectory_id != tid) continue;
      if (!loops_seen.insert({c.submap_id.submap_index, c.node_id.node_index}).second) continue;
      auto np = node_pose.find(c.node_id.node_index);
      if (np == node_pose.end() || c.submap_id.submap_index >= (int)spose.size()) continue;
      const auto q = spose[c.submap_id.submap_index] * c.pose.zbar_ij;
      const auto& p = np->second;
      ++loops;
      std::snprintf(buf, sizeof(buf), "%d", c.node_id.node_index);
      std::fprintf(f, "{\"e\":\"loop\",\"k\":\"ok\",\"src\":\"carto\",\"i\":%d,\"t\":%.3f,\"p\":[%.3f,%.3f,%.4f],"
                      "\"q\":[%.3f,%.3f,%.4f],\"o\":[%.3f,%.3f],\"sm\":%d}\n",
                   c.node_id.node_index, t, p.translation().x(), p.translation().y(), carto::transform::GetYaw(p),
                   q.translation().x(), q.translation().y(), carto::transform::GetYaw(q), spose[c.submap_id.submap_index].translation().x(),
                   spose[c.submap_id.submap_index].translation().y(), c.submap_id.submap_index);
    }
    std::fprintf(f, "{\"e\":\"stats\",\"kf\":%d,\"submaps\":%zu,\"loops\":%d}\n", (int)nodes.size(), sms.size(), loops);
    std::fflush(f);
  }
};

// fed (spaced) time -> the log's time
std::vector<double> g_fed, g_orig;
double orig_time(double tf) {
  if (g_fed.empty()) return tf;
  auto it = std::lower_bound(g_fed.begin(), g_fed.end(), tf - 1e-4);
  if (it == g_fed.end()) --it;
  if (it != g_fed.begin() && std::fabs(*(it - 1) - tf) < std::fabs(*it - tf)) --it;
  return g_orig[it - g_fed.begin()] + (tf - *it);
}

int main(int argc, char** argv) {
  if (argc != 5) {
    std::fprintf(stderr, "usage: %s in.bin out_prefix config_dir config.lua\n", argv[0]);
    return 2;
  }
  Data d;
  if (!load(argv[1], d)) {
    std::fprintf(stderr, "cannot read %s\n", argv[1]);
    return 1;
  }
  if (const char* md = std::getenv("CARTO_MIN_DT")) {
    const double min_dt = std::atof(md);
    if (min_dt > 0) {
      g_orig = d.t;
      int moved = 0;
      for (int i = 1; i < d.n; ++i)
        if (d.t[i] < d.t[i - 1] + min_dt) d.t[i] = d.t[i - 1] + min_dt, ++moved;
      g_fed = d.t;
      std::fprintf(stderr, "CARTO_MIN_DT %.3f s: %d of %d stamps moved\n", min_dt, moved, d.n);
    }
  }
  const std::string out = argv[2];

  auto resolver = std::make_unique<carto::common::ConfigurationFileResolver>(
      std::vector<std::string>{argv[3], std::string(std::getenv("CONDA_PREFIX") ? std::getenv("CONDA_PREFIX") : "") +
                                            "/share/cartographer/configuration_files"});
  const std::string code = resolver->GetFileContentOrDie(argv[4]);
  carto::common::LuaParameterDictionary lua(code, std::move(resolver));
  const auto mb_opts = carto::mapping::CreateMapBuilderOptions(lua.GetDictionary("map_builder").get());
  const auto tb_opts =
      carto::mapping::CreateTrajectoryBuilderOptions(lua.GetDictionary("trajectory_builder").get());
  const bool use_odom = lua.GetBool("use_odometry");
  const bool use_imu = tb_opts.trajectory_builder_2d_options().use_imu_data();
  const double imu_bias = std::getenv("IMU_BIAS") ? std::atof(std::getenv("IMU_BIAS")) : 0.0;
  const double rmin = 0.1, rmax = std::getenv("SIM_LIDAR_RANGE") ? std::atof(std::getenv("SIM_LIDAR_RANGE")) : 20.0;

  auto builder = carto::mapping::CreateMapBuilder(mb_opts);
  const SensorId kScan{SensorId::SensorType::RANGE, "scan"};
  const SensorId kImu{SensorId::SensorType::IMU, "imu"};
  const SensorId kOdom{SensorId::SensorType::ODOMETRY, "odom"};
  std::set<SensorId> ids{kScan};
  if (use_imu) ids.insert(kImu);
  if (use_odom) ids.insert(kOdom);

  std::vector<std::pair<double, carto::transform::Rigid3d>> local;
  Events ev;
  if (const char* ef = std::getenv("CARTO_EVENTS")) ev.f = std::fopen(ef, "w");
  int cur_scan = 0;
  const int tid = builder->AddTrajectoryBuilder(
      ids, tb_opts,
      [&local, &ev, &cur_scan](int, carto::common::Time time, carto::transform::Rigid3d pose, carto::sensor::RangeData rd,
                               std::unique_ptr<const carto::mapping::TrajectoryBuilderInterface::InsertionResult> ins) {
        local.emplace_back(orig_time(S(time)), pose);
        if (ev.f) {
          ev.fresh = true, ev.scan = cur_scan, ev.t = orig_time(S(time)), ev.local = pose;
          if (ins) ev.insert(pose, rd, ins->insertion_submaps);
          else {
            ev.pts_local.clear();
            for (const auto& q : rd.returns) ev.pts_local.push_back(q.position);
          }
        }
      });
  ev.tid = tid;
  if (ev.f) {
    std::fprintf(ev.f, "{\"e\":\"start\",\"n\":%d,\"t0\":%.3f,\"t1\":%.3f,\"dim\":2,\"framework\":\"cartographer\",\"params\":{}}\n",
                 d.n, g_orig.empty() ? d.t.front() : g_orig.front(), g_orig.empty() ? d.t.back() : g_orig.back());
    std::fflush(ev.f);
  }
  auto* tb = builder->GetTrajectoryBuilder(tid);

  const int N = d.N;
  const int up = std::max(1, static_cast<int>(std::lround(d.dt * 100)));
  const auto t0 = std::chrono::steady_clock::now();
  double t_scan = 0;
  for (int i = 0; i < d.n; ++i) {
    const double ti = d.t[i];
    if (use_imu) {
      for (int k = 0; k < up; ++k) {
        const double tk = ti - (i > 0 || d.n > 1 ? d.dt : 0.0) * (1.0 - (k + 1.0) / up);
        tb->AddSensorData(kImu.id, carto::sensor::ImuData{
                                       T(tk), Eigen::Vector3d(d.imu[3 * i + 1], d.imu[3 * i + 2], 9.81),
                                       Eigen::Vector3d(0, 0, d.imu[3 * i] - imu_bias)});
      }
    }
    if (use_odom) {
      const double th = d.odom[3 * i + 2];
      tb->AddSensorData(kOdom.id, carto::sensor::OdometryData{
                                      T(ti), carto::transform::Rigid3d(
                                                 Eigen::Vector3d(d.odom[3 * i], d.odom[3 * i + 1], 0),
                                                 Eigen::Quaterniond(std::cos(th / 2), 0, 0, std::sin(th / 2)))});
    }
    // cartographer_ros LaserScan -> point cloud: beam j at j * time_increment after the stamp;
    // the cloud is stamped at the last beam (index N-1, kept or not) and times made relative to it
    carto::sensor::TimedPointCloudData pc;
    const double t_last = d.beam_time[N - 1];  // the cloud is stamped at the last beam
    pc.time = T(ti + t_last);
    pc.origin = Eigen::Vector3f::Zero();
    const float* r = &d.scans[static_cast<size_t>(i) * N];
    for (int j = 0; j < N; ++j) {
      const float rj = r[j];
      if (!std::isfinite(rj) || rj < rmin || rj > rmax) continue;
      const double a = d.ang[j];
      pc.ranges.push_back({Eigen::Vector3f(rj * std::cos(a), rj * std::sin(a), 0.f),
                           static_cast<float>(d.beam_time[j] - t_last)});
    }
    const auto a0 = std::chrono::steady_clock::now();
    cur_scan = i;
    tb->AddSensorData(kScan.id, pc);
    t_scan += std::chrono::duration<double>(std::chrono::steady_clock::now() - a0).count();
    ev.tick(*builder, false);
  }
  const double t_feed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  builder->FinishTrajectory(tid);
  const auto a1 = std::chrono::steady_clock::now();
  // CARTO_SKIP_FINAL=1: local SLAM tuning only needs the local poses
  const bool skip_final = std::getenv("CARTO_SKIP_FINAL") && std::string(std::getenv("CARTO_SKIP_FINAL")) == "1";
  if (!skip_final) {
    if (ev.f) {  // the backlog of loop-closure work and the final optimisation, with the viewer updated each second
      std::atomic<bool> done{false};
      std::thread th([&] { builder->pose_graph()->RunFinalOptimization(); done = true; });
      while (!done) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        if (!done) ev.tick(*builder, false);
      }
      th.join();
    } else {
      builder->pose_graph()->RunFinalOptimization();
    }
  }
  const double t_final = std::chrono::duration<double>(std::chrono::steady_clock::now() - a1).count();
  if (ev.f) {
    for (auto& m : ev.sms) m.finished = true;
    ev.tick(*builder, true);
    std::fprintf(ev.f, "{\"e\":\"end\",\"el\":%.2f}\n", ev.el());
    std::fclose(ev.f);
  }

  std::vector<std::pair<double, carto::transform::Rigid3d>> global;
  for (const auto& node : builder->pose_graph()->GetTrajectoryNodes()) {
    if (node.id.trajectory_id != tid || !node.data.constant_data) continue;
    global.emplace_back(orig_time(S(node.data.constant_data->time)), node.data.global_pose);
  }
  write_tum(out + "_local.tum", local);
  write_tum(out + "_global.tum", global);
  std::printf(
      "{\"scans\": %d, \"local_poses\": %zu, \"nodes\": %zu, \"scan_call_ms\": %.3f, \"feed_s\": %.2f, "
      "\"final_opt_s\": %.2f}\n",
      d.n, local.size(), global.size(), 1e3 * t_scan / d.n, t_feed, t_final);
  return 0;
}
