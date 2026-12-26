// Finding old places, the pose graph, and both together after a stretch in the dark.
#include <cstdio>
#include "room.hpp"
#include "vs/faults.hpp"

static void test_graph() {
  const Vec3 up = Vec3(0.05, -1, 0.1).normalized();
  std::mt19937 g(3);
  std::normal_distribution<double> N;
  const int K = 200;
  std::vector<Pose> truth, T;
  for (int k = 0; k < K; ++k) {
    const double a = 4 * M_PI * k / K;  // two rounds
    truth.emplace_back(Exp(a * up) * Exp(Vec3(0.05 * std::sin(k), 0, 0.03 * std::cos(k))), Vec3(8 * std::cos(a), 0.3 * std::sin(a), 8 * std::sin(a)));
  }
  std::vector<Edge> e;
  T.push_back(truth[0]);
  for (int k = 1; k < K; ++k) {
    Pose Z = truth[k - 1].inverse() * truth[k];
    Z.p += Vec3(0.004, 0, 0.002) + 0.003 * Vec3(N(g), N(g), N(g));
    const Mat3 R = Exp((0.002 + 0.001 * N(g)) * up) * (T.back().R * Z.R);  // the heading drifts, one way
    Z.R = T.back().R.transpose() * R;
    T.push_back(Pose(R, T.back() * Z.p));
    e.push_back({k - 1, k, Z, 0.006, 0.0025, false});
  }
  auto worst = [&](const std::vector<Pose> &X) {
    double w = 0;
    for (int k = 0; k < K; ++k) w = std::max(w, (X[k].p - truth[k].p).norm());
    return w;
  };
  std::vector<Pose> same = T;
  CHECK(relax(same, e, up).after < 1e-12 && std::abs(worst(same) - worst(T)) < 1e-9);  // nothing to correct
  for (int k = 100; k < K; k += 10) e.push_back({k - 100, k, truth[k - 100].inverse() * truth[k], 0.02, 0.002, true});
  std::vector<Pose> A = T;
  const GraphReport r = relax(A, e, up, 20);
  Pose wrong = truth[20].inverse() * truth[160];
  wrong.p += Vec3(3, 0, 2);
  e.push_back({20, 160, wrong, 0.02, 0.002, true});
  std::vector<Pose> B = T;
  relax(B, e, up, 40);
  std::printf("pose graph: drift %.2f m, with loops %.2f m, with a false one among them %.2f m\n", worst(T), worst(A), worst(B));
  CHECK(worst(T) > 1 && worst(A) < 0.25 * worst(T) && worst(B) < 0.3 * worst(T) && r.after < 0.3 * r.before);
  for (int k = 0; k < K; ++k) CHECK(std::abs((A[k].R.transpose() * up).dot(T[k].R.transpose() * up) - 1) < 1e-9);  // roll and pitch stay
}

static void test_places() {
  const Rig r = rig();
  Places P;
  std::vector<Looks> L;
  auto view = [&](double t, double roll) {
    Pose T = path(t);
    T.R = T.R * Exp(Vec3(0, 0, roll));
    return look(see(r.cam[0], T), r.cam[0], T.R.transpose() * Vec3::UnitY());
  };
  for (int k = 0; k < 24; ++k) P.add(view(0.5 * k, 0));
  int right = 0;
  for (int k = 0; k < 24; k += 3) {
    const auto f = P.find(view(0.5 * k + 0.08, 0.4), 24);  // a little further on, the head tilted by 23 degrees
    right += !f.empty() && std::abs(f[0].second - k) <= 1 && f[0].first >= 12;
  }
  std::printf("places: %d of 8 found, with a tilted camera\n", right);
  CHECK(right >= 7);
}

static void test_dark_walk() {
  const Rig r = rig();
  const double dt = 1 / 15.0;
  double err[4];
  for (const int with : {0, 1, 2, 3}) {  // 2: live, the loop search comes back when it is ready, and the computer is too slow; 3: and it comes back seconds later
    StereoOdometry vo(r);
    vo.opt.imu = false;  // without accelerometer the dark costs metres
    vo.opt.loops = with, vo.opt.loop_gap = 5;
    if (with > 1) vo.opt.live = true, vo.opt.budget = 1e-4, vo.opt.search_pause = with == 3 ? 0.4 : 0;
    for (int k = 0; k < 245; ++k) {  // a round takes 12.6 s
      Record q = shot(r, k < 205 ? k : k + 25, dt);  // in the dark the camera is moved on by 1.7 s
      q.t = k * dt;
      for (Imu &i : q.imu) i.t += k * dt - (k < 205 ? k : k + 25) * dt;
      if (k >= 205 && k < 228)
        for (cv::Mat &m : q.im) m = cv::Mat(m.size(), m.type(), cv::Scalar(5));
      vo.process(q);
    }
    err[with] = ((path(0).inverse() * path((244 + 25) * dt)).inverse() * vo.T).p.norm();
    if (with < 2) CHECK(with ? !vo.loops.empty() : vo.loops.empty());
    if (with > 1) {
      const size_t before = vo.loops.size(), pending = vo.pending();
      const double early = err[with];
      vo.finish_map();  // played faster than any computer could follow, the last searches may still be running
      err[with] = ((path(0).inverse() * path((244 + 25) * dt)).inverse() * vo.T).p.norm();
      CHECK(!vo.loops.empty() && (early < 0.1 || (pending > 0 && vo.loops.size() > before)) && (with == 2 || pending > 0));
      std::printf("before the end: %.3f m off, %zu loops, %zu searches running\n", early, before, pending);
      CHECK(vo.ladder.level == 2 && vo.ladder.at[0] >= 5 && vo.ladder.at[2] > vo.ladder.at[0]);
      std::printf("the same live, giving way: %.3f m off with %zu loops; keyframes by level %zu, %zu, %zu\n", err[with], vo.loops.size(), vo.ladder.at[0], vo.ladder.at[1], vo.ladder.at[2]);
    }
    if (with == 1) {
      double w = 0;
      for (auto &s : vo.trail)
        if (s.ok) w = std::max(w, ((path(0).inverse() * path(s.t < 204.5 * dt ? s.t : s.t + 25 * dt)).inverse() * vo.corrected(s) * r.T0i.inverse()).p.norm());
      std::printf("carried away in the dark: %.2f m off without loops, %.3f m with %zu; corrected path at most %.3f m off\n", err[0], err[1], vo.loops.size(), w);
      CHECK(w < 0.15);
    }
  }
  CHECK(err[0] > 0.2 && err[1] < 0.08 && err[2] < 0.2 && err[3] < 0.2);  // 3: without the second look at the graph, and the loops applied again after a merge: 2.5 m
}
// Every fault for 1.5 s, one camera dead to the end, and the whole map adjusted with keyframes of both cameras in it.
static void test_faults() {
  const Rig r = rig();
  const double dt = 1 / 15.0;
  std::vector<Record> film;
  for (int k = 0; k < 230; ++k) film.push_back(shot(r, k, dt));
  struct { const char *fault; double during, after; } cases[] = {{"none:0:0", 0.08, 0.08}, {"drop:6:1.5", 0.25, 0.1}, {"dark:6:1.5", 0.25, 0.1}, {"freeze:6:1.5", 0.25, 0.1}, {"imu:6:1.5", 0.15, 0.1},
                                                                 {"blur:6:1.5", 0.15, 0.1}, {"noise:6:1.5", 0.15, 0.1}, {"hand:6:1.5", 0.15, 0.1}, {"right:6:4", 0.15, 0.1}, {"left:6:4", 0.15, 0.1}, {"right:6:99", 0.25, 0.25}, {"left:6:99", 0.25, 0.25}};
  for (auto &c : cases) {
    const Fault f = Fault::parse(c.fault);
    StereoOdometry vo(r);
    vo.opt.loop_gap = 8;
    double during = 0, after = 0, whole = 0;
    std::vector<Imu> late;
    bool ones = false;
    double odom_step = 0, tilted = 0;  // the odometry's frame: no jump by a loop, down stays down
    Vec3 o0 = Vec3::Zero();
    for (int k = 0; k < (int)film.size(); ++k) {
      Record q = film[k];
      q.im[0] = q.im[0].clone(), q.im[1] = q.im[1].clone();
      q.imu.insert(q.imu.begin(), late.begin(), late.end()), late.clear();
      if (!f.hurt(q, 0)) {
        late = q.imu;
        continue;
      }
      vo.process(q);
      const Pose o = vo.odom_body();
      CHECK(((vo.map_odom * o).inverse() * vo.body()).p.norm() < 1e-9);
      if (k > 25) odom_step = std::max(odom_step, (o.p - o0).norm()), tilted = std::max(tilted, std::acos(std::min(1.0, vo.odom_gravity().normalized().dot((path(0).R.transpose() * G).normalized()))));
      o0 = o.p;
      const double e = ((path(0).inverse() * path(q.t) * r.T0i).inverse() * vo.body()).p.norm();
      (q.t >= f.from && q.t < f.from + f.len + 0.5 ? during : after) = std::max(q.t >= f.from && q.t < f.from + f.len + 0.5 ? during : after, e);
      ones |= vo.eye == 1;
    }
    vo.finish_map(true);
    for (auto &s : vo.trail) whole = std::max(whole, ((path(0).inverse() * path(s.t) * r.T0i).inverse() * vo.corrected(s)).p.norm());
    std::printf("%-14s at most %.3f m off meanwhile, %.3f otherwise, corrected path %.3f; %zu loops\n", c.fault, during, after, whole, vo.loops.size());
    CHECK(during < c.during && after < c.after && whole < c.during);
    if (f.kind == "none") {
      std::printf("               odometry: at most %.3f m from image to image, its down %.2f deg off\n", odom_step, 57.3 * tilted);
      CHECK(odom_step < 0.12 && tilted < 0.03);  // the walk: up to 0.07 m per image
    }
    CHECK(ones == (f.kind == "right"));
  }
}
// Round after round in one room: the map must stop growing, stay whole, and stay right.
static void test_retire() {
  const Rig r = rig();
  const double dt = 1 / 15.0;
  size_t active[2], points[2];
  double err[2] = {0, 0};
  for (const int with : {0, 1}) {
    StereoOdometry vo(r);
    vo.opt.loop_gap = 5, vo.opt.most = with ? 3 : 0, vo.opt.roomy = 20;
    for (int k = 0; k < 760; ++k) {  // four rounds
      const Record q = shot(r, k, dt);
      vo.process(q);
      if (k > 380) err[with] = std::max(err[with], ((path(0).inverse() * path(q.t) * r.T0i).inverse() * vo.body()).p.norm());
    }
    vo.finish_map(true);
    const Map &m = vo.map;
    active[with] = m.active(), points[with] = m.pts.size() - m.spare.size();
    for (const Keyframe &K : m.kfs) {
      if (K.retired) {
        CHECK(K.obs.empty() && K.im.empty() && K.ref >= 0 && !m.kfs[K.ref].retired);
        CHECK(((m.kfs[K.ref].T * K.rel).inverse() * K.T).p.norm() < 1e-9);
      }
      for (int i = 0; i < (int)K.obs.size(); ++i)
        if (const int id = K.obs[i].pt; id >= 0) CHECK(std::count(m.pts[id].seen.begin(), m.pts[id].seen.end(), std::make_pair(K.id, i)) == 1);
    }
    for (const Point &p : m.pts)
      for (auto &q : p.seen) CHECK(!m.kfs[q.first].retired && m.kfs[q.first].obs[q.second].pt == p.id);
    for (const Point &p : m.pts)
      if (!p.bad && !p.seen.empty()) CHECK(!m.kfs[p.kf].retired && p.rho > 0);
    double path_err = 0;
    for (auto &q : vo.trail) path_err = std::max(path_err, ((path(0).inverse() * path(q.t) * r.T0i).inverse() * vo.corrected(q)).p.norm());
    std::printf("four rounds, %s: %zu of %zu keyframes left, %zu points; at most %.3f m off from the second round on, corrected path %.3f\n", with ? "retiring" : "keeping all", active[with], m.kfs.size(), points[with], err[with], path_err);
    CHECK(path_err < 0.08);
  }
  CHECK(active[1] < 0.6 * active[0] && points[1] < points[0] && err[1] < err[0] + 0.02);
}

int main() {
  test_graph();
  test_retire();
  test_places();
  test_dark_walk();
  test_faults();
  std::printf(failures ? "FAILED\n" : "all tests passed\n");
  return failures != 0;
}
