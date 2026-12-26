// slam3d: run the modular 3-D lidar SLAM on a recorded sequence and score it
// against ground truth.
//   slam3d REC   (a ROS 1 bag or its parts a.bag,b.bag, a LID1 .lid recording, an L3S .l3s file, or - for a LID1
//   stream on stdin: lid.py stream BAG | slam3d -)
//          [--gt gt.txt] [--out poses.txt] [--out-opt poses_opt.txt]
//   [--map map.xyz] [--loops loops.txt]
//          [--odom-poses file]   skip the front end: back end on these poses
//          (one row-major 4x4 per sweep)
//          [--config FILE]   key=value lines (config/lidar_imu.conf); --set after it overrides
//          [--set key=value ...]   module names and options, e.g. --set
//          odometry=constvel --set match.k=10
//          [--kitti dir [--stride n]]   a KITTI odometry velodyne folder
//          instead of a sequence file
//          [--n frames] [--no-backend] [--list]
#include <chrono>
#include <cstring>
#include <iostream>

#include <l3d/bag.hpp>
#include <l3d/level.hpp>
#include "l3d/evaluate.hpp"
#include "l3d/io.hpp"
#include "l3d/pipeline.hpp"

using namespace l3d;

int main(int argc, char **argv) {
  std::string seq, gt, out, out_opt, map_out, kitti, loops_out, odom_poses,
      info_out, stamps_out, frames_out, level, level_rig;
  int stride = 1;
  Params p;
  int nmax = 0;
  BagOptions bag_opt;
  bool read_only = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc)
        throw std::runtime_error("missing value for " + a);
      return argv[++i];
    };
    if (a == "--gt")
      gt = next();
    else if (a == "--kitti")
      kitti = next();
    else if (a == "--loops")
      loops_out = next();
    else if (a == "--imu")
      bag_opt.imu = next();
    else if (a == "--lidar")
      bag_opt.lidar = next();
    else if (a == "--level") // an IMU topic of the bag, or a .cam recording
      level = next();
    else if (a == "--level-rig")
      level_rig = next();
    else if (a == "--bag-threads")
      bag_opt.threads = std::stoi(next());
    else if (a == "--read-only")
      read_only = true;
    else if (a == "--stamps")
      stamps_out = next();
    else if (a == "--map-odom")
      frames_out = next();
    else if (a == "--info")
      info_out = next();
    else if (a == "--odom-poses")
      odom_poses = next();
    else if (a == "--stride")
      stride = std::stoi(next());
    else if (a == "--out")
      out = next();
    else if (a == "--out-opt")
      out_opt = next();
    else if (a == "--map")
      map_out = next();
    else if (a == "--config")
      p.load(next());
    else if (a == "--set")
      p.set(next());
    else if (a == "--n")
      nmax = std::stoi(next());
    else if (a == "--no-backend")
      p.num["backend"] = 0;
    else if (a == "--list") {
      auto show = [](const char *k, std::vector<std::string> v) {
        std::cout << k << ":";
        for (auto &s : v)
          std::cout << " " << s;
        std::cout << "\n";
      };
      show("preprocessor", Registry<IPreprocessor>::get().names());
      show("odometry", Registry<IOdometry>::get().names());
      show("deskewer", Registry<IDeskewer>::get().names());
      show("matcher", Registry<IScanMatcher>::get().names());
      show("local_map", Registry<ILocalMap>::get().names());
      show("keyframe_policy", Registry<IKeyframePolicy>::get().names());
      show("detector", Registry<IDetector>::get().names());
      show("verifier", Registry<IVerifier>::get().names());
      show("optimizer", Registry<IOptimizer>::get().names());
      return 0;
    } else
      seq = a;
  }
  if (seq.empty() && kitti.empty()) {
    std::cerr << "usage: slam3d REC.bag[,REC2.bag]|REC.lid|seq.l3s|- [--imu TOPIC] [--lidar TOPIC] [--bag-threads 8] [--level IMU_TOPIC|REC.cam --level-rig REC.json] [--read-only] [--gt gt.txt] [--out poses.txt] [--map-odom FILE] [--config FILE] [--set "
                 "key=value]... [--list]\n";
    return 2;
  }
  try {
    SlamPipeline pipe(p);
    const auto op = odom_poses.empty() ? std::vector<Mat4>()
                                       : load_poses(odom_poses);
    size_t n_frames = 0;
    std::ofstream frames;
    if (!frames_out.empty())
      frames.open(frames_out), frames.precision(17);
    Mat4 last_frame = Mat4::Identity();
    std::vector<double> stamps;
    std::vector<ImuSample> level_imu;
    auto feed = [&](const Frame &f) {
      if (!odom_poses.empty()) // back end only, on an external odometry
        pipe.track_external(f, op.at(f.index));
      else
        pipe.process(f);
      if (frames.is_open()) { // stamp and row-major T(map <- odometry): at the start, and whenever the back end has corrected
        const Mat4 F = pipe.map_odom();
        if (n_frames == 0 || F != last_frame) {
          frames << f.stamp;
          for (int i = 0; i < 16; ++i)
            frames << ' ' << F(i / 4, i % 4);
          frames << '\n';
          last_frame = F;
        }
      }
      ++n_frames;
      stamps.push_back(f.stamp);
    };
    if (kitti.empty()) { // one sweep in memory at a time
      if (!level.empty() && (level.size() < 4 || level.substr(level.size() - 4) != ".cam"))
        bag_opt.level = level;
      const auto reader = open_recording(seq, nmax, bag_opt);
      if (const auto *b = dynamic_cast<const BagReader *>(reader.get()))
        std::cout << "bag topics: " << b->lidar_topic << ", " << b->imu_topic << "\n";
      if (read_only) { // the loader alone
        size_t n = 0, np = 0;
        const auto t0 = std::chrono::steady_clock::now();
        for (Frame f; reader->next(f); ++n)
          np += f.points.size();
        const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::cout << "read " << n << " sweeps, " << np << " points in " << s << " s: " << 1e3 * s / std::max<size_t>(n, 1) << " ms/sweep\n";
        return 0;
      }
      for (Frame f; reader->next(f);)
        feed(f);
      if (!bag_opt.level.empty()) {
        const auto *b = dynamic_cast<const BagReader *>(reader.get());
        if (!b)
          throw std::runtime_error("--level TOPIC needs a bag; for a .lid give a .cam");
        level_imu = b->level;
      } else if (!level.empty())
        level_imu = load_cam_imu(level);
    } else {
      for (const auto &f : load_kitti(kitti, stride, nmax))
        feed(f);
    }
    pipe.finalize();
    if (!level.empty()) { // the front end's path, levelled by a good accelerometer
      LevelOptions lo;
      lo.place = p.get("level.place", lo.place), lo.acc = p.get("level.acc", lo.acc);
      lo.down = p.get("level.down", lo.down), lo.bias = p.get("level.bias", lo.bias), lo.lag = p.get("level.lag", lo.lag);
      Leveler lev(lo);
      const double ref = p.get("desk.ref", 0.0) * 0.1; // the poses' moment in their sweep
      double clock = 0;
      if (!level_rig.empty()) {
        const auto q = json_numbers(level_rig, "T_imu_lidar", 16);
        for (int i = 0; i < 16; ++i)
          lev.T_imu_lidar(i / 4, i % 4) = q[i];
        clock = json_numbers(level_rig, "t_imu_minus_cam", 1)[0];
      }
      for (ImuSample &q : level_imu)
        q.t -= clock;
      lev.imu = std::move(level_imu);
      std::vector<double> t = stamps;
      for (double &x : t)
        x += ref;
      pipe.poses_opt = lev.run(t, pipe.poses);
      if (lev.gravity.empty())
        throw std::runtime_error("the IMU for --level does not cover the recording");
      const Vec3 a = lev.gravity.front().normalized(), b = lev.gravity.back().normalized();
      std::cout << "levelled: the map's down turned by " << std::acos(std::min(1.0, a.dot(b))) * 180 / M_PI << " degrees from start to end; accelerometer bias "
                << lev.bias.transpose() << " m/s2; innovations " << lev.nis << " (1: as assumed)\n";
    }
    if (!stamps_out.empty()) { // the sweeps' stamps, one per line
      std::ofstream fo(stamps_out);
      fo.precision(17);
      for (double t : stamps)
        fo << t << '\n';
    }
    double ms = 0;
    for (auto &s : pipe.info)
      ms += s.ms;
    if (!info_out.empty()) { // per sweep: front-end ms, rms, matched points,
                             // iterations
      std::ofstream fo(info_out);
      for (auto &s : pipe.info)
        fo << s.ms << ' ' << s.rms << ' ' << s.n << ' ' << s.iters << ' '
           << s.med << ' ' << s.lost << ' ' << s.mapped << ' '
           << s.points << ' ' << s.res << '\n';
    }
    double it = 0, qs = 0, nn = 0;
    for (auto &s : pipe.info)
      it += s.iters, qs += s.queries, nn += s.n;
    std::cout << "per sweep: " << it / n_frames << " ICP iterations, "
              << qs / n_frames << " neighbour searches, "
              << nn / n_frames << " matched points\n";
    double pr = 0, th = 0, pl = 0;
    for (auto &s : pipe.info)
      pr += s.patch_r, th += s.thick, pl += s.planar;
    std::cout << "plane fits: patch radius " << pr / n_frames
              << " m, thickness " << th / n_frames << " m, usable "
              << pl / n_frames << "; map points refused by full cells "
              << pipe.map_refused() << "\n";
    std::cout << n_frames << " sweeps, " << ms / n_frames
              << " ms/sweep (front end), " << pipe.rejected
              << " rejected matches (" << pipe.rescued << " recovered by the re-seed)\n";
    if (!out.empty())
      save_poses(out, pipe.poses);
    if (!out_opt.empty())
      save_poses(out_opt, pipe.poses_opt);
    if (!map_out.empty()) {
      std::ofstream m(map_out);
      for (const Vec3 &q : pipe.map_points(true, 0.15))
        m << q.x() << " " << q.y() << " " << q.z() << "\n";
    }
    if (pipe.backend) { // what the verifier decided on every candidate it was
                        // given
      if (auto *v = dynamic_cast<ICPVerifier *>(pipe.backend->verifier.get())) {
        std::map<std::string, int> h;
        for (auto &r : v->log)
          ++h[r.ok ? "accepted by the verifier" : r.why];
        std::cout << "verifier decisions on " << v->log.size()
                  << " candidates:";
        for (auto &kv : h)
          std::cout << "  " << kv.first << " " << kv.second;
        std::cout << "\n";
      }
    }
    if (!loops_out.empty() &&
        pipe.backend) { // one line per edge: accepted|dropped frame_i frame_j T
                        // (row-major 4x4)
      std::ofstream lo(loops_out);
      lo.precision(12);
      auto dump = [&](const char *tag, const std::vector<EdgePtr> &v) {
        for (auto &e : v) {
          lo << tag << " " << pipe.backend->kfs[e->i].frame_index << " "
             << pipe.backend->kfs[e->j].frame_index;
          for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
              lo << " " << e->T(r, c);
          lo << "\n";
        }
      };
      dump("accepted", pipe.backend->loops);
      dump("dropped", pipe.backend->dropped);
    }
    if (!gt.empty()) {
      auto g = load_poses(gt);
      const Ate a = evaluate(pipe.poses, g);
      std::printf("front end   : ATE first-pose %.1f cm, rigid %.1f cm, end "
                  "drift %.1f cm\n",
                  a.first * 100, a.rigid * 100, a.end * 100);
      if (pipe.backend) {
        const Ate b = evaluate(pipe.poses_opt, g);
        std::printf(
            "with backend: ATE first-pose %.1f cm, rigid %.1f cm, end drift "
            "%.1f cm, %zu keyframes, %zu loop edges (%zu dropped: %d by the "
            "odometry-chain test, %d by the residual test)\n",
            b.first * 100, b.rigid * 100, b.end * 100, pipe.backend->kfs.size(),
            pipe.backend->loops.size(), pipe.backend->dropped.size(),
            pipe.backend->n_dropped_chain, pipe.backend->n_dropped_chi);
      }
    }
  } catch (const std::exception &e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
