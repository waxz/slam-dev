// Unit tests (no framework: each check prints and the process exits non-zero on
// failure).
#include <iostream>
#include <random>

#include <l3d/bag.hpp>
#include <l3d/level.hpp>
#include "l3d/evaluate.hpp"
#include "l3d/pipeline.hpp"

using namespace l3d;
static int failures = 0;
#define CHECK(c)                                                               \
  do {                                                                         \
    if (!(c)) {                                                                \
      std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << " " #c "\n";      \
      ++failures;                                                              \
    }                                                                          \
  } while (0)

static Cloud room(std::mt19937 &g, int n = 6000) {
  std::uniform_real_distribution<double> u(0, 1);
  Cloud c;
  const double lo[3] = {-5, -4, -1}, hi[3] = {5, 4, 2};
  const std::pair<int, double> walls[] = {{0, -5}, {0, 5},  {1, -4},
                                          {1, 4},  {2, -1}, {2, 2}};
  for (auto &[ax, v] : walls)
    for (int i = 0; i < n; ++i) {
      Vec3 p;
      for (int d = 0; d < 3; ++d)
        p[d] = lo[d] + u(g) * (hi[d] - lo[d]);
      p[ax] = v;
      c.push_back(p);
    }
  for (int i = 0; i < n;
       ++i) { // an off-axis pillar so no direction is degenerate
    Vec3 p(1 + 0.5 * u(g), 1 + 0.5 * u(g), -1 + 3 * u(g));
    if (i < n / 2)
      p.x() = 1.0;
    c.push_back(p);
  }
  return c;
}

static void test_se3() {
  std::mt19937 g(0);
  std::normal_distribution<double> nd;
  for (int i = 0; i < 20; ++i) {
    const Mat4 T =
        makeT(expSO3(Vec3(nd(g), nd(g), nd(g))), Vec3(nd(g), nd(g), nd(g)));
    CHECK((T * inv(T) - Mat4::Identity()).norm() < 1e-12);
    CHECK((expSO3(logSO3(rot(T))) - rot(T)).norm() < 1e-9);
  }
  const Vec3 a = toRpy(rpyMat(0.1, -0.2, 0.3));
  CHECK((a - Vec3(0.1, -0.2, 0.3)).norm() < 1e-12);
}

static void test_kdtree() {
  std::mt19937 g(1);
  Cloud c = room(g, 500);
  KdTree kd;
  kd.build(&c);
  std::uniform_real_distribution<double> u(-5, 5);
  for (int t = 0; t < 50; ++t) {
    const Vec3 q(u(g), u(g), u(g));
    int idx[5];
    double d2[5];
    const int n = kd.knn(q, 5, 1e9, idx, d2);
    std::vector<double> all;
    for (auto &p : c)
      all.push_back((p - q).squaredNorm());
    std::sort(all.begin(), all.end());
    CHECK(n == 5);
    for (int i = 0; i < n; ++i)
      CHECK(std::abs(d2[i] - all[i]) < 1e-12);
  }
}

static void test_plane_eigen() {
  std::mt19937 g(7);
  std::normal_distribution<double> nd;
  for (int t = 0; t < 200; ++t) {
    Mat3 A = Mat3::Zero();
    for (int i = 0; i < 12; ++i) {
      const Vec3 v(nd(g), 0.3 * nd(g), 0.01 * nd(g) * (1 + t % 5));
      A += v * v.transpose();
    }
    const Mat3 Rr = expSO3(Vec3(nd(g), nd(g), nd(g)));
    const Mat3 C = Rr * A * Rr.transpose();
    Eigen::SelfAdjointEigenSolver<Mat3> es(C);
    double l0, l1;
    Vec3 v;
    CHECK(smallest_plane(C(0, 0), C(0, 1), C(0, 2), C(1, 1), C(1, 2), C(2, 2),
                         l0, l1, v));
    CHECK(std::abs(l0 - es.eigenvalues()(0)) <
          1e-9 * (1 + es.eigenvalues()(2)));
    CHECK(std::abs(l1 - es.eigenvalues()(1)) <
          1e-9 * (1 + es.eigenvalues()(2)));
    CHECK(std::abs(std::abs(v.dot(es.eigenvectors().col(0))) - 1) < 1e-6);
  }
}

static void test_icp() {
  std::mt19937 g(2);
  const Cloud world = voxel_centroid(room(g), 0.15);
  WindowMap lm(Params{});
  Params wp;
  wp.num["voxel"] = 0.15;
  WindowMap map(wp);
  map.insert(world, Mat4::Identity());
  const Mat4 Tt = makeT(rpyMat(0.01, -0.01, 0.05), Vec3(0.12, -0.08, 0.03));
  Cloud scan;
  std::uniform_int_distribution<size_t> pick(0, world.size() - 1);
  for (int i = 0; i < 1500; ++i)
    scan.push_back(apply(inv(Tt), world[pick(g)]));
  PointToPlaneICP icp(Params{});
  const MatchOut o = icp.match(scan, Mat4::Identity(), map);
  CHECK(o.ok);
  const Mat4 e = inv(Tt) * o.T;
  CHECK(trans(e).norm() < 0.01);
  CHECK(logSO3(rot(e)).norm() < 0.003);
}

static void test_ivox() {
  std::mt19937 g(3);
  const Cloud world = voxel_centroid(room(g), 0.15);
  Params wp;
  wp.num["voxel"] = 0.5;
  wp.num["res"] =
      0.0; // keep every point so the k nearest can be compared with brute force
  wp.num["max_pts"] = 64;
  wp.num["nearby"] =
      27; // every point within one voxel size is in a searched voxel
  IVoxMap map(wp);
  map.insert(world, Mat4::Identity());
  CHECK(map.size() == world.size());
  std::uniform_real_distribution<double> u(-4, 4);
  int tested = 0;
  for (int t = 0; t < 100; ++t) {
    const Vec3 q =
        world[std::uniform_int_distribution<size_t>(0, world.size() - 1)(g)] +
        Vec3(u(g), u(g), u(g)) * 0.02;
    Vec3 nb[5];
    double d2[5];
    const int n = map.knn(
        q, 5, 0.16, nb, d2); // within 0.4 m: always inside the searched voxels
    std::sort(d2, d2 + n);   // the map returns the k nearest in no order
    std::vector<double> all;
    for (auto &p : world)
      all.push_back((p - q).squaredNorm());
    std::sort(all.begin(), all.end());
    int within = 0;
    for (double d : all)
      within += d < 0.16;
    CHECK(n == std::min(5, within));
    for (int i = 0; i < n; ++i)
      CHECK(std::abs(d2[i] - all[i]) < 1e-4);
    ++tested;
  }
  CHECK(tested == 100);
  // far voxels are dropped
  Cloud far{Vec3(500, 0, 0)};
  for (int i = 0; i < 4; ++i)
    map.insert(far, makeT(Mat3::Identity(),
                          Vec3(500 + i, 0, 0))); // prunes every 4th insertion
  CHECK(map.used == 1); // only the cell of the far point is left (res = 0 keeps
                        // its duplicates)
}

static void test_optimizer() {
  const int n = 8;
  const Mat4 Z = makeT(rpyMat(0, 0, M_PI / 4), Vec3(1, 0, 0)),
             B = makeT(rpyMat(0, 0, M_PI / 4 + 0.02), Vec3(1, 0, 0));
  std::vector<Mat4> truth{Mat4::Identity()}, init{Mat4::Identity()};
  for (int i = 1; i < n; ++i) {
    truth.push_back(truth.back() * Z);
    init.push_back(init.back() * B);
  }
  Vec6 sg;
  sg << 0.05, 0.05, 0.05, 0.1, 0.1, 0.1;
  std::vector<EdgePtr> E;
  for (int i = 0; i + 1 < n; ++i)
    E.push_back(std::make_shared<Edge>(Edge{i, i + 1, B, sg, false}));
  E.push_back(std::make_shared<Edge>(
      Edge{0, n - 1, inv(truth[0]) * truth[n - 1], sg * 0.5, true}));
  Params p;
  const auto out = SparseLM(p).solve(init, E, {});
  const double e0 = (trans(init.back()) - trans(truth.back())).norm(),
               e1 = (trans(out.back()) - trans(truth.back())).norm();
  CHECK(e1 < 0.2 * e0);
}

static void test_registry() {
  auto has = [](std::vector<std::string> v, const char *s) {
    return std::find(v.begin(), v.end(), s) != v.end();
  };
  CHECK(has(Registry<IOdometry>::get().names(), "wheel") &&
        has(Registry<IOdometry>::get().names(), "constvel"));
  CHECK(has(Registry<IDeskewer>::get().names(), "motion"));
  CHECK(has(Registry<IDetector>::get().names(), "combined") &&
        has(Registry<IDetector>::get().names(), "scancontext"));
  bool threw = false;
  try {
    Registry<IScanMatcher>::get().build("nope");
  } catch (const std::exception &) {
    threw = true;
  }
  CHECK(threw);
}

static void test_deskew() {
  const Mat4 D = makeT(expSO3(Vec3(0, 0, 0.1)), Vec3(0.3, 0, 0));
  MotionDeskew d(Params{});
  Cloud p{Vec3(5, 0, 0), Vec3(5, 0, 0)};
  const Cloud q = d.run(p, {0.0, 1.0}, D);
  CHECK((q[0] - p[0]).norm() < 1e-12); // fired at the sweep start: untouched
  CHECK((q[1] - apply(D, p[1])).norm() <
        1e-9); // fired at the end: moved by the whole motion
  const Cloud s = d.run(p, {0.5, 0.5}, Mat4::Identity());
  CHECK((s[0] - p[0]).norm() == 0); // static sweep skips deskew
}

static void test_backend_drops_contradicting_loop() {
  Params p;
  p.str["detector"] = "radius";
  PoseGraphBackend b(p);
  const Mat4 Z = makeT(rpyMat(0, 0, 0.2), Vec3(1, 0, 0));
  Mat4 T = Mat4::Identity();
  Vec6 sg;
  sg << 0.02, 0.02, 0.02, 0.05, 0.05, 0.05;
  const int n = 12;
  for (int k = 0; k < n; ++k) {
    Keyframe kf;
    kf.id = k;
    kf.frame_index = k;
    kf.T_odom = kf.T_opt = T;
    b.kfs.push_back(kf);
    if (k)
      b.edges.push_back(std::make_shared<Edge>(Edge{k - 1, k, Z, sg, false}));
    T = T * Z;
  }
  Vec6 sl;
  sl << 0.01, 0.01, 0.01, 0.03, 0.03, 0.03;
  auto good = std::make_shared<Edge>(
      Edge{0, n - 1, inv(b.kfs[0].T_odom) * b.kfs[n - 1].T_odom, sl, true});
  auto bad = std::make_shared<Edge>(
      Edge{2, 9, makeT(rpyMat(0, 0, 1.0), Vec3(5, 5, 0)), sl, true});
  b.loops = {good, bad};
  b.optimize();
  CHECK(std::find(b.dropped.begin(), b.dropped.end(), bad) != b.dropped.end());
  CHECK(std::find(b.loops.begin(), b.loops.end(), good) != b.loops.end());
}

static void test_scan_context_shift() {
  // a rotated copy of a cloud has distance ~0 at the shift that undoes the
  // rotation
  std::mt19937 g(3);
  Cloud c = room(g, 3000);
  Params p;
  ScanContext sc(p);
  Cloud r;
  const Mat3 R = rpyMat(0, 0, 6 * 2 * M_PI / sc.ns); // six sectors
  for (auto &q : c)
    r.push_back(R * q);
  Eigen::MatrixXd a, b;
  Eigen::VectorXd ka, kb;
  sc.compute(c, a, ka);
  sc.compute(r, b, kb);
  const auto [dist, shift] = sc.distance(a, b);
  CHECK(dist < 0.05);
  CHECK(shift == 54 || shift == 6); // the sense depends on the roll convention;
                                    // either is a pure rotation
  CHECK((ka - kb).norm() < 0.1 * ka.norm());
}

// IMU odometry: the gyro integral over the sweep is the rotation, the previous
// step's velocity is carried into the new body frame, and a constant gyro bias
// is learned from the matched rotation.
// The turn-aware gate: a start rotated well beyond the stock correspondence
// gate fails or ends off; the widened gate (gate_scale) finds the pose.
static void test_gate_scale() {
  std::mt19937 g(5);
  const Cloud world = voxel_centroid(room(g), 0.15);
  Params wp;
  wp.num["voxel"] = 0.15;
  WindowMap map(wp);
  map.insert(world, Mat4::Identity());
  const Mat4 Tt = makeT(rpyMat(0, 0, 0.14), Vec3(0.05, 0, 0)); // 8 deg of yaw
  Cloud scan;
  std::uniform_int_distribution<size_t> pick(0, world.size() - 1);
  for (int i = 0; i < 3000; ++i)
    scan.push_back(apply(inv(Tt), world[pick(g)]));
  PointToPlaneICP narrow(Params{}), wide(Params{});
  wide.gate_scale(3.0);
  const MatchOut a = narrow.match(scan, Mat4::Identity(), map);
  const MatchOut b = wide.match(scan, Mat4::Identity(), map);
  CHECK(b.ok);
  const Mat4 eb = inv(Tt) * b.T;
  CHECK(trans(eb).norm() < 0.02 && logSO3(rot(eb)).norm() < 0.005);
  // never worse than the narrow gate
  const double ea = a.ok ? (inv(Tt) * a.T).block<3, 1>(0, 3).norm() : 1e9;
  CHECK(trans(eb).norm() <= ea + 1e-9);
  wide.gate_scale(0.2); // clamped to 1: never narrower than the schedule
  CHECK(wide.gscale == 1.0);
}

static void test_imu_odometry() {
  ImuOdometry odo(Params{});
  const Vec3 w(0.0, 0.0, 0.5), b(0.0, 0.0, 0.03); // true rate; gyro bias
  auto frame = [&](int idx) {
    Frame f;
    f.index = idx;
    for (int i = 0; i <= 10; ++i) {
      ImuSample s;
      s.t = 0.01 * i;
      s.gyro = w + b;
      f.imu.push_back(s);
    }
    return f;
  };
  const Mat4 d0 = odo.delta(frame(0));
  CHECK((logSO3(rot(d0)) - 0.53 * 0.1 * Vec3::UnitZ()).norm() < 1e-9);
  // the matched step has the true rotation 0.5 * 0.1 and a forward velocity
  const Mat4 step = makeT(expSO3(w * 0.1), Vec3(0.1, 0, 0));
  for (int k = 1; k < 200; ++k) {
    odo.delta(frame(k)); // cached for feedback, as the pipeline does
    odo.delta(frame(k + 1));
    odo.feedback(frame(k + 1), step);
  }
  CHECK(std::abs(odo.bias(2) - 0.03) < 2e-3); // the bias is found
  const Mat4 d = odo.delta(frame(300));
  CHECK((trans(d) - rot(step).transpose() * Vec3(0.1, 0, 0)).norm() < 1e-9);
  CHECK((logSO3(rot(d)) - w * 0.1).norm() < 1e-3);
  // no samples: constant velocity
  Frame bare;
  bare.index = 400;
  CHECK((odo.delta(bare) - step).norm() < 1e-12);
}

template <class F> static bool throws(F f) {
  try {
    f();
  } catch (const std::runtime_error &) {
    return true;
  }
  return false;
}
// LZ4: a literal run, an overlapping match, damaged input that must not write outside.
static void test_lz4() {
  const std::vector<uint8_t> b = {0x35, 'a', 'b', 'c', 3, 0, 0x20, 'x', 'y'};
  std::vector<uint8_t> o(64);
  const size_t n = bag::lz4_block(b.data(), b.size(), o.data(), 0, o.size());
  CHECK(std::string(o.begin(), o.begin() + n) == "abcabcabcabcxy");
  CHECK(throws([&] { bag::lz4_block(b.data(), b.size(), o.data(), 0, 10); }));
  for (size_t cut : {1u, 3u, 5u, 6u, 8u})
    CHECK(throws([&] { bag::lz4_block(b.data(), cut, o.data(), 0, 64); }));
  std::vector<uint8_t> far = b;
  far[4] = 4; // before the start
  CHECK(throws([&] { bag::lz4_block(far.data(), far.size(), o.data(), 0, 64); }));
  srand(1);
  for (int k = 0; k < 20000; ++k) { // random bytes: an error or a result, never a crash
    std::vector<uint8_t> r(1 + rand() % 40), q(48);
    for (auto &x : r)
      x = (uint8_t)rand();
    throws([&] { CHECK(bag::lz4_block(r.data(), r.size(), q.data(), 0, q.size()) <= q.size()); });
  }
}
static void test_adaptive_voxel() {
  auto kept = [](double size, double target) {
    Frame f;
    for (int i = 0; i < 100; ++i)
      for (int j = 0; j < 100; ++j)
        f.points.push_back(Vec3(2, size * i / 100, size * j / 100)),
            f.frac.push_back(0);
    Params p;
    p.num["voxel"] = 0.3, p.num["target_n"] = target;
    Cloud c;
    std::vector<double> fr;
    VoxelPreprocessor(p).run(f, c, fr);
    return c.size();
  };
  CHECK(kept(2, 400) > 1.7 * kept(2, 0)); // small scene: refined
  CHECK(kept(12, 400) == kept(12, 0));  // large scene: unchanged
  // The map's scale follows the voxel in use, not the ratio to the start value:
  // two start values that end at about the same voxel give the same map.
  auto scale = [](double size, double voxel, double ref) {
    Frame f;
    for (int i = 0; i < 100; ++i)
      for (int j = 0; j < 100; ++j)
        f.points.push_back(Vec3(2, size * i / 100, size * j / 100)),
            f.frac.push_back(0);
    Params p;
    p.num["voxel"] = voxel, p.num["target_n"] = 400;
    if (ref > 0)
      p.num["scale_ref"] = ref;
    Cloud c;
    std::vector<double> fr;
    VoxelPreprocessor pre(p);
    pre.run(f, c, fr);
    return pre.scale();
  };
  CHECK(scale(12, 0.5, 0.3) == 1 && scale(12, 0.3, 0) == 1); // open: as configured
  const double tied = scale(2, 0.5, 0.3), loose = scale(2, 0.5, 0);
  CHECK(tied < 1 && std::abs(tied * 0.3 - loose * 0.5) < 1e-12); // the same voxel in use, measured from 0.3
  CHECK(scale(2, 0.3, 0) == scale(2, 0.3, 0.3));       // default: unchanged
}
// A turn whose rate changes: the prediction between mid-sweep poses and the
// deskewed cloud must follow the samples, not the previous sweep.
static void test_gyro_timing() {
  auto ang = [](double t) { return 4.0 * t * t; }; // yaw (rad), rate 8 t
  auto frame = [&](int k) {
    Frame f;
    f.index = k, f.stamp = 0.1 * k;
    for (int i = 0; i <= 100; ++i) {
      ImuSample s;
      s.t = 0.001 * i;
      s.gyro = Vec3(0, 0, 8.0 * (f.stamp + s.t + 0.0005));
      s.acc = Vec3::Zero();
      f.imu.push_back(s);
    }
    return f;
  };
  ImuOdometry o{Params()};
  const Frame a = frame(1), b = frame(2);
  const double want = ang(0.25) - ang(0.15);
  const double got = logSO3(rot(o.predict(a, b, 0.5))).z();
  const double late = logSO3(rot(o.delta(a))).z();
  CHECK(std::abs(got - want) < 1e-6);
  CHECK(std::abs(late - want) > 0.03); // what the start-to-start window gives
  Params dp;
  dp.num["ref"] = 0.5;
  MotionDeskew d(dp);
  std::vector<double> t;
  std::vector<Mat3> R;
  CHECK(o.rotation_curve(b, t, R));
  Cloud pts;
  std::vector<double> fr;
  const Vec3 w(10, 3, 1); // one fixed point seen during the whole sweep
  for (int i = 0; i <= 10; ++i) {
    fr.push_back(0.1 * i);
    pts.push_back(expSO3(Vec3(0, 0, -ang(0.2 + 0.01 * i))) * w);
  }
  const Vec3 ref = expSO3(Vec3(0, 0, -ang(0.25))) * w;
  for (const Vec3 &q : d.run_curve(pts, fr, Mat4::Identity(), t, R))
    CHECK((q - ref).norm() < 1e-4);
}

// Sweeps are missing after a frame: the prediction covers the whole gap, the
// frame's own points keep their times, and the learned velocity stays that of
// one sweep.
static void test_gap_prediction() {
  const Vec3 w(0, 0, 0.8), v(1.5, 0.2, 0); // body rates and velocity
  auto pose = [&](double t) { // integrates both over fine steps
    Mat4 T = Mat4::Identity();
    for (int i = 0; i < (int)std::lround(t * 1000); ++i)
      T = T * makeT(expSO3(w * 0.001), v * 0.001);
    return T;
  };
  auto frame = [&](int k, double next) {
    Frame f;
    f.index = k, f.stamp = 0.1 * k, f.span = 0.1;
    for (int i = 0; i <= (int)std::lround(next * 100); ++i)
      f.imu.push_back({0.01 * i, w, Vec3::Zero()});
    return f;
  };
  ImuOdometry o{Params()};
  const double ref = 0.5;
  const Frame a = frame(0, 0.1), b = frame(1, 0.5), c = frame(6, 0.1); // 2..5 missing
  o.predict(a, b, ref);
  o.feedback(b, inv(pose(0.05)) * pose(0.15));
  const Mat4 want = inv(pose(0.15)) * pose(0.65), got = o.predict(b, c, ref);
  CHECK(rotAngle(inv(want) * got) < 1e-3);
  CHECK((trans(got) - trans(want)).norm() < 0.2); // 0.75 m of motion; one sweep of it is 0.6 m off
  std::vector<double> t;
  std::vector<Mat3> R;
  CHECK(o.rotation_curve(b, t, R) && std::abs(t.back() - 0.1) < 1e-9);
  const double before = trans(o.last).norm();
  o.feedback(c, want);
  CHECK(std::abs(trans(o.last).norm() - before) < 0.02);
  Frame d = frame(7, 0.1); // no points, no span: not a gap
  d.span = 1e-6;
  o.predict(c, d, ref);
  o.feedback(d, inv(pose(0.65)) * pose(0.75));
  CHECK(trans(o.predict(d, frame(8, 0.1), ref)).norm() < 0.2);
  CHECK(o.rotation_curve(d, t, R) && std::abs(t.back() - 0.1) < 1e-9);
}

// A sweep without a match stays out of the map and is no keyframe; when the
// loss lasts one is inserted; the correction afterwards is not a velocity.
static void test_lost_sweeps() {
  std::mt19937 g(7);
  const Cloud world = voxel_centroid(room(g), 0.1);
  auto run = [&](int skip, int n_lost, double rmax, std::vector<SweepInfo> &info, int &reseeded, size_t &kfs) {
    Params p;
    for (const char *q : {"odometry=constvel", "lost=coast", "lost_spread=1", "pre.voxel=0.1", "map.voxel=0.5",
                          "kf.dist=0.01", "be.detector=radius"})
      p.set(q);
    p.num["lost_skip"] = skip, p.num["pre.rmax"] = rmax;
    SlamPipeline pipe(p);
    Mat4 last = Mat4::Identity();
    for (int k = 0; k < 12 + n_lost; ++k) {
      const Mat4 T = makeT(Mat3::Identity(), Vec3(0.02 * k, 0, 0));
      Frame f;
      f.index = k, f.stamp = 0.1 * k, f.span = 0.1;
      const bool bad = k >= 6 && k < 6 + n_lost;
      for (const Vec3 &q : world) // bad: far outside the room
        f.points.push_back(apply(inv(T), q) + (bad ? Vec3(30, 5.0 * (k % 7), 0) : Vec3(Vec3::Zero()))), f.frac.push_back(0.5);
      last = inv(T) * pipe.process(f);
    }
    info = pipe.info, reseeded = pipe.reseeded, kfs = pipe.backend->kfs.size();
    return trans(last).norm();
  };
  std::vector<SweepInfo> i;
  int seeds;
  size_t kf_all, kf_skip;
  run(0, 3, 100, i, seeds, kf_all);
  CHECK(i[6].lost && i[6].mapped);
  const double e = run(20, 3, 100, i, seeds, kf_skip);
  for (int k = 6; k < 9; ++k)
    CHECK(i[k].lost && !i[k].mapped);
  CHECK(!i[9].lost && i[9].mapped && seeds == 0 && e < 0.04);
  CHECK(kf_skip + 3 <= kf_all);
  run(4, 6, 100, i, seeds, kf_skip);
  CHECK(!i[9].mapped && i[10].mapped && seeds == 1);
  run(2, 6, 20, i, seeds, kf_skip); // out of range: empty sweeps start no map
  CHECK(seeds == 0 && !i[12].lost);
}

// A sweep of random points among the walls can converge. Its residual is far
// above the usual level: refused with fit_ratio, taken without it.
static void test_misfit() {
  std::mt19937 g(11);
  const Cloud world = voxel_centroid(room(g), 0.1);
  auto run = [&](double ratio, SweepInfo &bad, SweepInfo &after) {
    Params p;
    for (const char *q : {"odometry=constvel", "lost=coast", "pre.voxel=0.1", "map.voxel=0.5", "match.planarity=0.5", "backend=0"})
      p.set(q);
    p.num["fit_ratio"] = ratio;
    SlamPipeline pipe(p);
    std::mt19937 h(3);
    std::normal_distribution<double> n(0, 0.01), wild(0, 0.25);
    for (int k = 0; k < 16; ++k) {
      Frame f;
      f.index = k, f.stamp = 0.1 * k, f.span = 0.1;
      auto &d = k == 14 ? wild : n;
      for (const Vec3 &q : world)
        f.points.push_back(q + Vec3(d(h), d(h), d(h))), f.frac.push_back(0.5);
      pipe.process(f);
    }
    bad = pipe.info[14], after = pipe.info[15];
    return pipe.misfits;
  };
  SweepInfo bad, after;
  CHECK(run(0, bad, after) == 0 && !bad.lost);
  CHECK(run(2.4, bad, after) == 1 && bad.lost && !bad.mapped && !after.lost);
}

// A walk whose lidar map slowly tilts: the accelerometer must see it, and levelling must bring the path back.
static void test_level() {
  std::mt19937 g(5);
  std::normal_distribution<double> N;
  const double fs = 200, len = 150;
  auto pos = [](double t) { return Vec3(10 * std::sin(0.13 * t), 8 * std::sin(0.09 * t + 1), 0.03 * std::sin(11 * t)); };
  auto att = [](double t) { return rpyMat(0.05 * std::sin(4 * t), 0.05 * std::sin(5 * t), 0.3 * t + 0.5 * std::sin(0.2 * t)); };
  const Vec3 ba(0.05, -0.04, -0.2);
  Leveler lev;
  lev.T_imu_lidar = makeT(rpyMat(M_PI, 0, 0.1), Vec3(0.03, -0.01, 0.05));
  const Mat4 Tli = inv(lev.T_imu_lidar);
  for (double t = -0.5; t < len + 0.5; t += 1 / fs) {
    const double h = 1e-3;
    auto p = [&](double x) { return trans(Mat4(makeT(att(x), pos(x)) * Tli)); };
    const Mat3 R = att(t) * rot(Tli);
    ImuSample s;
    s.t = t, s.gyro = logSO3(rot(Tli).transpose() * att(t - h).transpose() * att(t + h) * rot(Tli)) / (2 * h);
    s.acc = R.transpose() * ((p(t + h) - 2 * p(t) + p(t - h)) / (h * h) + Vec3(0, 0, 9.807)) + ba + 0.02 * std::sqrt(fs) * Vec3(N(g), N(g), N(g));
    lev.imu.push_back(s);
  }
  std::vector<double> t;
  std::vector<Mat4> truth, T;
  Vec3 tilt = Vec3::Zero();
  for (int k = 0; k < 10 * len; ++k) {
    t.push_back(0.1 * k), truth.push_back(makeT(att(t.back()), pos(t.back())));
    const Mat3 D = expSO3(tilt);
    Mat4 M = truth.back();
    M.topLeftCorner<3, 3>() = D * rot(M);
    M.topRightCorner<3, 1>() = k ? Vec3(trans(T.back()) + D * (trans(truth[k]) - trans(truth[k - 1]))) : trans(truth[0]);
    T.push_back(M);
    tilt += 0.0015 / 9.807 * std::sqrt(0.1) * Vec3(N(g), N(g), 0) + Vec3(4e-6, 0, 0); // a walk, and a pull to one side
  }
  auto worst = [&](const std::vector<Mat4> &P) {
    double w = 0;
    for (size_t k = 0; k < P.size(); ++k)
      w = std::max(w, (trans(P[k]) - trans(truth[k])).norm());
    return w;
  };
  const auto L = lev.run(t, T);
  double e = 0;
  for (size_t k = 100; k < L.size(); ++k)
    e = std::max(e, std::acos(std::min(1.0, (rot(truth[k]).transpose() * Vec3::UnitZ()).dot(rot(L[k]).transpose() * Vec3::UnitZ()))));
  std::printf("level: tilt of the map %.2f deg at the end; after levelling at most %.2f; place off by %.3f m, before %.3f; bias %.3f m/s2 off\n", tilt.norm() * 180 / M_PI, e * 180 / M_PI, worst(L), worst(T), (lev.bias - ba).norm());
  CHECK(e * 180 / M_PI < 0.15 && worst(L) < 0.5 * worst(T) && (lev.bias - ba).norm() < 0.02);
  Leveler all = lev;
  all.opt.lag = 0;
  CHECK(worst(all.run(t, T)) < 0.5 * worst(T));
  Leveler begins = lev; // the IMU starts 0.7 s after the lidar
  while (begins.imu.front().t < 0.7)
    begins.imu.erase(begins.imu.begin());
  const auto Lb = begins.run(t, T);
  CHECK(begins.gravity.size() == T.size() && worst(Lb) < 0.6 * worst(T));
  Leveler none;
  CHECK(none.run(t, T).size() == T.size() && none.gravity.empty() && (none.run(t, T)[77] - T[77]).norm() == 0); // no IMU: untouched
}

int main() {
  test_level();
  test_misfit();
  test_gap_prediction();
  test_lost_sweeps();
  test_se3();
  test_kdtree();
  test_ivox();
  test_plane_eigen();
  test_icp();
  test_optimizer();
  test_registry();
  test_deskew();
  test_imu_odometry();
  test_gate_scale();
  test_gyro_timing();
  test_adaptive_voxel();
  test_lz4();
  test_backend_drops_contradicting_loop();
  test_scan_context_shift();
  std::cout << (failures ? "FAILED" : "all tests passed") << "\n";
  return failures ? 1 : 0;
}
