// vslam REC.cam [--out PREFIX] [--speed X] [--stream] [--seconds S] [--set name=value]... [--fault KIND:FROM:LENGTH]...    (../../README.md)
#include <chrono>
#include <opencv2/core/ocl.hpp>
#include "vs/faults.hpp"
#include "vs/follow.hpp"
#include "vs/odometry.hpp"
using namespace vs;
int main(int c, char **v) {
  cv::setNumThreads(4), cv::ocl::setUseOpenCL(false);
  if (c < 2) return std::cerr << "usage: vslam REC.cam|REC.bag[,REC2.bag] [--json FILE] [--out PREFIX] [--speed X (0: as fast as it can)] [--stream] [--seconds S] [--set name=value]\n", 2;
  const std::string rec = v[1];
  std::string json = rec.substr(0, rec.find(','));
  json = json.substr(0, json.rfind('.')) + ".json";
  bool read_only = false;
  BagTopics topics;
  std::string prefix;
  double seconds = 1e18;
  int laps = 1;  // the recording forwards, backwards, forwards ...: a long walk for tests
  bool stream = false, all = false;  // all: at a pace too, every image, however late
  std::map<std::string, double> set;
  Clock clock;
  std::vector<Fault> faults;
  double delay = 0.05, fade = 0.1;  // of the smooth path: results come so late; steps fade out in about three times this
  std::vector<Imu> late;  // samples of a pair that was lost
  for (int i = 2; i < c; ++i) {
    const std::string a = v[i];
    const auto val = [&] { return i + 1 < c ? std::string(v[++i]) : throw std::runtime_error(a + " needs a value"); };
    if (a == "--out") prefix = val();
    else if (a == "--speed") clock.speed = std::stod(val());
    else if (a == "--seconds") seconds = std::stod(val());
    else if (a == "--stream") stream = true;
    else if (a == "--json") json = val();
    else if (a == "--delay") delay = 1e-3 * std::stod(val());
    else if (a == "--fade") fade = std::stod(val());
    else if (a == "--all") all = true;
    else if (a == "--laps") laps = std::stoi(val());
    else if (a == "--read-only") read_only = true;
    else if (a == "--threads") topics.threads = std::stoi(val());
    else if (a == "--cam0") topics.cam[0] = val();
    else if (a == "--cam1") topics.cam[1] = val();
    else if (a == "--imu") topics.imu = val();
    else if (a == "--fault") faults.push_back(Fault::parse(val()));
    else if (a == "--set") { const std::string s = val(); const size_t e = s.find('='); set[s.substr(0, e)] = std::stod(s.substr(e + 1)); }
    else return std::cerr << "unknown: " << a << "\n", 2;
  }
  try {
    Stream out;
    if (stream) out.open(), std::thread([&] { clock.listen(); }).detach();
    const Rig rig = load_rig(json);
    StereoOdometry vo(rig);
    const Pose start = rig.T0i.inverse();  // the world: the IMU at the first image
    auto pick = [&](const char *n, auto &x) { if (set.count(n)) x = set[n], set.erase(n); };
    pick("max_points", vo.opt.max_points), pick("cell", vo.opt.cell), pick("per_cell", vo.opt.per_cell), pick("window", vo.opt.window), pick("old_keyframes", vo.opt.old_keyframes);
    pick("sigma", vo.opt.sigma), pick("zncc", vo.opt.zncc), pick("imu", vo.opt.imu), pick("tie", vo.map.tie), pick("global", vo.opt.global), pick("loops", vo.opt.loops), pick("loop_votes", vo.opt.loop_votes), pick("loop_inliers", vo.opt.loop_inliers), pick("loop_gap", vo.opt.loop_gap), pick("corner", vo.opt.corner), pick("slant", vo.opt.slant), pick("blind", vo.opt.blind), pick("start", vo.opt.start), pick("kf_pause", vo.opt.kf_pause), pick("keep", vo.map.keep), pick("keep_b", vo.map.keep_b), pick("keep_g", vo.map.keep_g), pick("g_walk", vo.map.g_walk), pick("n_gyro", vo.map.noise.gyro), pick("n_acc", vo.map.noise.acc), pick("w_gyro", vo.map.noise.gyro_walk), pick("w_acc", vo.map.noise.acc_walk), pick("iterations", vo.opt.iterations), pick("budget", vo.opt.budget), pick("most", vo.opt.most), pick("roomy", vo.opt.roomy), pick("rest", vo.opt.rest), pick("near_p", vo.opt.near_p), pick("near_r", vo.opt.near_r), pick("odom_ref", vo.opt.odom_ref), pick("odom_jump", vo.opt.odom_jump), pick("odom_level", vo.opt.odom_level), pick("max_warp", vo.opt.max_warp), pick("stereo_s", vo.map.stereo_s), pick("soft_p", vo.map.soft_p), pick("soft_r", vo.map.soft_r), pick("soft_max", vo.map.soft_max);
    if (!set.empty()) return std::cerr << "no option " << set.begin()->first << "\n", 2;
    out.json(10, "{\"label\": \"vslam stereo + IMU, loops (ours)\", \"cam\": 0, \"gravity\": false}");
    CamReader in(rec, topics);
    if (laps > 1) in.repeat(laps, rig.t_imu_minus_cam, Vec3::Zero());
    Record r;
    if (read_only) {
      const auto a = std::chrono::steady_clock::now();
      size_t k = 0, s = 0;
      while (in.next(r) && r.t < 1e300) ++k, s += r.imu.size();
      std::cout << k << " pairs, " << s << " IMU samples, " << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count() / k << " ms per pair\n";
      return 0;
    }
    std::ofstream live, info, odom, steps, frames;
    if (!prefix.empty()) live.open(prefix + ".live.txt"), info.open(prefix + ".info.txt"), live.precision(17), info.precision(17);
    if (!prefix.empty())
      for (auto [f, n] : {std::pair<std::ofstream *, const char *>(&odom, ".odom.txt"), std::pair<std::ofstream *, const char *>(&steps, ".steps.txt"), std::pair<std::ofstream *, const char *>(&frames, ".map_odom.txt")}) f->open(prefix + n), f->precision(17);
    std::ofstream mem;
    if (!prefix.empty()) mem.open(prefix + ".memory.txt"), mem.precision(17);
    Follower follow;
    follow.fade = fade;
    struct Due { double at, t; Nav x; Vec3 g; double jump; };
    std::deque<Due> due;  // results on their way
    Pose F;               // map <- odometry, as last seen
    double follow_us = 0, follow_worst = 0;
    size_t follow_n = 0;
    std::vector<std::array<double, 4>> stepped;
    std::vector<double> age;  // s, of each pose when it is ready (played at a pace only)
    std::ofstream times;
    if (!prefix.empty() && clock.speed > 0) times.open(prefix + ".times.txt"), times.precision(17);
    int globals = 0;
    size_t n = 0, lost = 0, blind = 0;
    double sum = 0, worst = 0, t0 = -1;
    std::vector<double> ms;
    size_t skipped = 0;
    in.lazy = vo.opt.live = clock.speed > 0 && !all;
    Record ahead;
    bool have = false;
    // Played at a pace, one image waits at most: the newest that has arrived. Of the others only the IMU samples are kept.
    auto take = [&](Record &r) {
      if (have) r = std::move(ahead), have = false;
      else if (!in.next(r)) return false;
      while (clock.speed > 0 && !all && in.next(ahead)) {
        have = true;
        if (clock.now() < ahead.t) break;
        ahead.imu.insert(ahead.imu.begin(), r.imu.begin(), r.imu.end());
        r = std::move(ahead), have = false, ++skipped;
      }
      while (in.lazy && !r.unpack()) {  // a damaged pair
        Record q;
        if (have) q = std::move(ahead), have = false;
        else if (!in.next(q)) return false;
        q.imu.insert(q.imu.begin(), r.imu.begin(), r.imu.end()), r = std::move(q);
      }
      return true;
    };
    while (take(r)) {
      if (t0 < 0) t0 = r.t;
      if (r.t - t0 > seconds || !clock.wait(r.t)) break;
      r.imu.insert(r.imu.begin(), late.begin(), late.end()), late.clear();
      bool there = true;
      for (const Fault &q : faults) there &= q.hurt(r, t0);
      if (!there) {
        late = r.imu;
        continue;
      }
      if (odom.is_open()) {  // the smooth path: samples as they come, results when they are ready
        auto serve = [&](double t, const Imu *s) {
          const auto a = std::chrono::steady_clock::now();
          for (; !due.empty() && due.front().at <= t; due.pop_front()) {
            if (!s) follow.at(due.front().at);
            if (follow.result(due.front().t, due.front().x, due.front().g)) stepped.push_back({due.front().at, follow.step, follow.turn, due.front().jump});
          }
          const Follower::Out o = s ? follow.imu(*s) : follow.at(t);
          const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - a).count();
          follow_us += us, follow_worst = std::max(follow_worst, us), ++follow_n;
          for (auto &q : stepped) steps << q[0] << ' ' << q[1] << ' ' << q[2] << ' ' << q[3] << '\n';
          stepped.clear();
          if (!o.ok) return;
          const Eigen::Quaterniond q(start.R * o.T.R);
          odom << o.t << ' ' << (start * o.T.p).transpose() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << ' ' << (start.R * o.v).transpose() << ' ' << o.age << '\n';
        };
        for (const Imu &s : r.imu) serve(s.t, &s);
        if (r.imu.empty()) serve(r.t + rig.t_imu_minus_cam, nullptr);  // a silent IMU
      }
      const auto a = std::chrono::steady_clock::now();
      const double begun = clock.now() - r.t;
      const FrameResult f = vo.process(r);
      if (clock.speed > 0) {
        age.push_back(clock.now() - r.t);
        if (times.is_open()) times << r.t << ' ' << begun << ' ' << age.back() << ' ' << f.keyframe << ' ' << f.loop << '\n';
      }
      const double m = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
      if (mem.is_open() && n % 300 == 0) {  // every ten seconds
        std::ifstream st("/proc/self/status");
        long kb = 0;
        for (std::string l; std::getline(st, l);)
          if (l.rfind("RssAnon:", 0) == 0) kb = std::stol(l.substr(8));
        size_t seen = 0;
        for (const Point &p : vo.map.pts) seen += p.seen.size();
        mem << r.t << ' ' << kb / 1024 << ' ' << vo.map.active() << ' ' << vo.map.pts.size() - vo.map.spare.size() << ' ' << seen << ' ' << vo.loops.size() << ' ' << vo.global_ms << '\n' << std::flush;
      }
      ms.push_back(m), sum += m, worst = std::max(worst, m), ++n, lost += !f.ok, blind += f.blind;
      const Vec3 here = vo.odom_body().p;
      const double jump = (vo.map_odom * here - F * here).norm();  // by how much corrections of the map have moved the live pose
      F = vo.map_odom;
      if (vo.map.inertial && f.ok) due.push_back({r.t + rig.t_imu_minus_cam + delay, r.t + rig.t_imu_minus_cam, vo.odom_nav(), vo.odom_gravity(), jump});
      if (frames.is_open() && (n == 1 || jump > 0)) {
        const Pose W = start * F * start.inverse();
        const Eigen::Quaterniond q(W.R);
        frames << r.t + rig.t_imu_minus_cam << ' ' << W.p.transpose() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
      }
      const Pose B = start * vo.body();
      if (live.is_open()) {
        const Eigen::Quaterniond q(B.R);
        live << r.t + rig.t_imu_minus_cam << ' ' << B.p.transpose() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
        info << r.t << ' ' << f.ok << ' ' << f.keyframe << ' ' << f.candidates << ' ' << f.matched << ' ' << f.inliers << ' ' << f.old << ' ' << f.rms << ' ' << m << ' ' << f.blind << ' ' << vo.nav.v.transpose() << ' ' << vo.nav.bg.transpose() << ' ' << vo.nav.ba.transpose() << ' ' << vo.map.gravity().transpose() << ' ' << std::sqrt(vo.P.block<3, 3>(3, 3).trace()) << '\n';
      }
      if (out.f) {
        out.frame(r.t, B, f.ok, m, vo.eye == 0 ? f.tracks : std::vector<std::array<float, 3>>());  // the UI shows camera 0
        const bool moved = f.loop || vo.globals != globals;  // the whole map has moved: all of it again
        globals = vo.globals;
        if (f.keyframe || moved) {  // else the points of the last keyframes: the bundle adjustment has moved them
          struct Pt { float x[3]; uint32_t id; };
          std::vector<Pt> p;
          for (int k = moved ? 0 : std::max(0, (int)vo.map.kfs.size() - 3); k < (int)vo.map.kfs.size(); ++k)
            for (const Obs &o : vo.map.kfs[k].obs)
              if (o.pt >= 0 && !vo.map.pts[o.pt].bad && vo.map.pts[o.pt].rho > 0.02) {
                const Vec3 X = start * vo.map.world(vo.map.pts[o.pt]);
                p.push_back({{(float)X.x(), (float)X.y(), (float)X.z()}, (uint32_t)o.pt});
              }
          out.send(12, r.t, p.data(), p.size() * sizeof(Pt));
        }
      }
    }
    vo.finish_map();
    std::vector<double> rows;
    std::ofstream fin;
    if (!prefix.empty()) fin.open(prefix + ".final.txt"), fin.precision(17);
    for (const auto &seen : vo.trail) {
      if (!seen.ok) continue;
      struct { double t; Pose T; } k{seen.t, vo.corrected(seen)};
      const Pose B = start * k.T;
      const Eigen::Quaterniond q(B.R);
      rows.insert(rows.end(), {k.t + rig.t_imu_minus_cam, B.p.x(), B.p.y(), B.p.z(), q.x(), q.y(), q.z(), q.w()});
      if (fin.is_open()) fin << rows[rows.size() - 8] << ' ' << B.p.transpose() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
    }
    if (!rows.empty()) out.send(13, r.t, rows.data(), rows.size() * 8);
    if (!prefix.empty()) {
      std::ofstream l(prefix + ".loops.txt");
      l << "# time, old keyframe, new, seconds apart, corners alike, patches that fit, place corrected by m, heading by degrees\n";
      for (auto &q : vo.loops) l << std::fixed << q.t << ' ' << q.old << ' ' << q.now << ' ' << q.seconds_apart << ' ' << q.alike << ' ' << q.inliers << ' ' << q.moved << ' ' << 57.2958 * q.turned << '\n';
    }
    std::sort(ms.begin(), ms.end());
    std::sort(age.begin(), age.end());
    std::ostringstream j;
    j << "{\"frames\": " << n << ", \"lost\": " << lost << ", \"blind\": " << blind << ", \"keyframes\": " << vo.map.kfs.size() << ", \"active\": " << vo.map.active() << ", \"loops\": " << vo.loops.size() << ", \"loops_second_try\": " << vo.stubborn << ", \"whole_map\": " << vo.globals << ", \"whole_map_ms\": " << vo.global_ms << ", \"places_tried\": " << vo.tried << ", \"points\": " << vo.map.pts.size() << ", \"ms_mean\": " << sum / std::max<size_t>(n, 1)
      << (clock.speed > 0 ? ", \"skipped\": " + std::to_string(skipped) + ", \"keyframes_by_level\": [" + std::to_string(vo.ladder.at[0]) + ", " + std::to_string(vo.ladder.at[1]) + ", " + std::to_string(vo.ladder.at[2]) + "], \"put_off\": " + std::to_string(vo.put_off) : "") << (age.empty() ? "" : ", \"age_ms\": [" + std::to_string(1e3 * age[age.size() / 2]) + ", " + std::to_string(1e3 * age[age.size() * 95 / 100]) + ", " + std::to_string(1e3 * age.back()) + "]")
      << ", \"imu_rate_us\": " << follow_us / std::max<size_t>(follow_n, 1) << ", \"imu_rate_us_max\": " << follow_worst
      << ", \"ms_95\": " << (ms.empty() ? 0 : ms[ms.size() * 95 / 100]) << ", \"ms_max\": " << worst << ", \"stopped\": " << (clock.stopped ? "true" : "false") << "}";
    out.json(14, j.str());
    std::cout << j.str() << std::endl;
  } catch (const std::exception &e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  std::cout.flush();  // (the stream is flushed record by record; flushing everything would wait for the standard input)
  std::_Exit(0);  // not a return: the thread that waits for commands would hold up the end of the program
}
