// slam3d: run the modular 3-D lidar SLAM on a recorded sequence and score it
// against ground truth.
//   slam3d seq.l3s [--gt gt.txt] [--out poses.txt] [--out-opt poses_opt.txt]
//   [--map map.xyz] [--loops loops.txt]
//          [--odom-poses file]   skip the front end: back end on these poses
//          (one row-major 4x4 per sweep)
//          [--set key=value ...]   module names and options, e.g. --set
//          odometry=constvel --set match.k=10
//          [--kitti dir [--stride n]]   a KITTI odometry velodyne folder
//          instead of a sequence file
//          [--n frames] [--no-backend] [--list]
#include <cstring>
#include <iostream>

#include "l3d/evaluate.hpp"
#include "l3d/io.hpp"
#include "l3d/pipeline.hpp"

using namespace l3d;

int main(int argc, char **argv) {
  std::string seq, gt, out, out_opt, map_out, kitti, loops_out, odom_poses,
      info_out;
  int stride = 1;
  Params p;
  int nmax = 0;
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
    std::cerr << "usage: slam3d seq.l3s [--gt gt.txt] [--out poses.txt] [--set "
                 "key=value]... [--list]\n";
    return 2;
  }
  try {
    const auto frames = kitti.empty() ? load_sequence(seq, nmax)
                                      : load_kitti(kitti, stride, nmax);
    SlamPipeline pipe(p);
    if (!odom_poses.empty()) { // back end only, on an external odometry
      const auto op = load_poses(odom_poses);
      for (const auto &f : frames)
        pipe.track_external(f, op.at(f.index));
    } else {
      for (const auto &f : frames)
        pipe.process(f);
    }
    pipe.finalize();
    double ms = 0;
    for (auto &s : pipe.info)
      ms += s.ms;
    if (!info_out.empty()) { // per sweep: front-end ms, rms, matched points,
                             // iterations
      std::ofstream fo(info_out);
      for (auto &s : pipe.info)
        fo << s.ms << ' ' << s.rms << ' ' << s.n << ' ' << s.iters << ' '
           << s.med << '\n';
    }
    double it = 0, qs = 0, nn = 0;
    for (auto &s : pipe.info)
      it += s.iters, qs += s.queries, nn += s.n;
    std::cout << "per sweep: " << it / frames.size() << " ICP iterations, "
              << qs / frames.size() << " neighbour searches, "
              << nn / frames.size() << " matched points\n";
    std::cout << frames.size() << " sweeps, " << ms / frames.size()
              << " ms/sweep (front end), " << pipe.rejected
              << " rejected matches\n";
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
