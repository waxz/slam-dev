// Front-end modules: preprocess, odometry, deskew, local map, point-to-plane
// ICP, keyframe policy.
#pragma once
#include <map>
#include <algorithm>
#include <array>
#include <cstdint>
#include <deque>
#include <fstream>
#include <functional>
#include <iostream>
#include <unordered_map>
#include <unordered_set>

#include "interfaces.hpp"

namespace l3d {

inline uint64_t voxel_key(const Vec3 &p, double size) {
  const int64_t off = 1 << 20;
  const auto k = [&](double v) {
    return (uint64_t)((int64_t)std::floor(v / size) + off) & 0x1FFFFF;
  };
  return (k(p.x()) << 42) | (k(p.y()) << 21) | k(p.z());
}
// One point per voxel (the first one), order preserved.
inline std::vector<int> voxel_first(const Cloud &pts, double size) {
  // open-addressing set of keys: no node allocation, the table is sized once
  size_t cap = 16;
  while (cap < 2 * pts.size())
    cap <<= 1;
  std::vector<uint64_t> table(cap, ~0ull);
  const size_t mask = cap - 1;
  std::vector<int> keep;
  keep.reserve(pts.size());
  for (int i = 0; i < (int)pts.size(); ++i) {
    const uint64_t key = voxel_key(pts[i], size);
    uint64_t h = key ^ (key >> 31);
    h *= 0x9E3779B97F4A7C15ull;
    h ^= h >> 29;
    size_t j = (size_t)h & mask;
    for (; table[j] != ~0ull; j = (j + 1) & mask)
      if (table[j] == key)
        break;
    if (table[j] == ~0ull) {
      table[j] = key;
      keep.push_back(i);
    }
  }
  return keep;
}
// Voxel centroids, ordered by key (deterministic).
inline Cloud voxel_centroid(const Cloud &pts, double size) {
  std::unordered_map<uint64_t, std::pair<Vec3, int>> m;
  m.reserve(pts.size());
  for (const auto &p : pts) {
    auto &e = m[voxel_key(p, size)];
    if (e.second == 0)
      e.first.setZero();
    e.first += p;
    ++e.second;
  }
  std::vector<std::pair<uint64_t, Vec3>> v;
  v.reserve(m.size());
  for (auto &kv : m)
    v.emplace_back(kv.first, kv.second.first / kv.second.second);
  std::sort(v.begin(), v.end(),
            [](auto &a, auto &b) { return a.first < b.first; });
  Cloud out;
  out.reserve(v.size());
  for (auto &kv : v)
    out.push_back(kv.second);
  return out;
}

struct VoxelPreprocessor : IPreprocessor {
  double voxel, rmin, rmax;
  // target_n > 0: where the sweep leaves fewer points than this (a narrow
  // stairwell), the voxel is refined in steps of 0.75, down to voxel_min.
  // Open scenes keep `voxel`.
  double voxel_min;
  // The voxel at which the map has its configured spacing (default: `voxel`);
  // below it the spacing shrinks along. Its own number, so that a coarser
  // `voxel` for open scenes does not make the map of narrow ones finer.
  double scale_ref;
  size_t target_n;
  mutable double last_scale = 1;
  double scale() const override { return last_scale; }
  explicit VoxelPreprocessor(const Params &p)
      : voxel(p.get("voxel", 0.3)), rmin(p.get("rmin", 0.8)),
        rmax(p.get("rmax", 25.0)), voxel_min(p.get("voxel_min", 0.1)),
        scale_ref(p.get("scale_ref", voxel)), target_n((size_t)p.get("target_n", 0)) {}
  void run(const Frame &f, Cloud &pts,
           std::vector<double> &frac) const override {
    Cloud c;
    std::vector<double> fr;
    c.reserve(f.points.size());
    fr.reserve(f.points.size());
    for (size_t i = 0; i < f.points.size(); ++i) {
      const double r = f.points[i].norm();
      if (r > rmin && r < rmax) {
        c.push_back(f.points[i]);
        fr.push_back(f.frac[i]);
      }
    }
    pts.clear();
    frac.clear();
    last_scale = std::min(1.0, voxel / scale_ref);
    auto keep = voxel_first(c, voxel);
    for (double v = 0.75 * voxel; keep.size() < target_n && v >= voxel_min;
         v *= 0.75)
      keep = voxel_first(c, v), last_scale = std::min(1.0, v / scale_ref);
    for (int i : keep) {
      pts.push_back(c[i]);
      frac.push_back(fr[i]);
    }
  }
};
L3D_REGISTER(IPreprocessor, "voxel", VoxelPreprocessor);

struct WheelOdometry : IOdometry {
  Mat4 last = Mat4::Identity();
  explicit WheelOdometry(const Params &) {}
  Mat4 delta(const Frame &f) override { return f.odom ? *f.odom : last; }
  void feedback(const Frame &, const Mat4 &s) override { last = s; }
};
L3D_REGISTER(IOdometry, "wheel", WheelOdometry);

struct ConstantVelocity : IOdometry { // no odometry: the previous interval's
                                      // estimated motion repeats
  Mat4 last = Mat4::Identity();
  explicit ConstantVelocity(const Params &) {}
  Mat4 delta(const Frame &) override { return last; }
  void feedback(const Frame &, const Mat4 &s) override { last = s; }
};
L3D_REGISTER(IOdometry, "constvel", ConstantVelocity);

// Inertial odometry without wheels: the sweep's rotation is the gyro integral
// (body rates, bias removed); the translation repeats the previous interval's
// velocity, carried into the new body frame by the rotation. The gyro bias is
// learned online from the disagreement between the integral and the matched
// rotation (a first-order filter: `bias_gain` per sweep, clamped to
// `bias_max` rad/s). Without samples in the frame it falls back to constant
// velocity. Options: bias_gain (0.05), bias_max (0.05), bias0x/y/z.
struct ImuOdometry : IOdometry {
  Mat4 last = Mat4::Identity();
  Vec3 bias = Vec3::Zero();
  double gain, bmax;
  struct Pred {
    Mat3 R = Mat3::Identity();
    double dt = 0;
    bool ok = false;
  };
  std::map<int, Pred> cache; // gyro integral per frame index, for feedback()
  explicit ImuOdometry(const Params &p)
      : gain(p.get("bias_gain", 0.05)), bmax(p.get("bias_max", 0.05)) {
    bias = Vec3(p.get("bias0x", 0.0), p.get("bias0y", 0.0), p.get("bias0z", 0.0));
  }
  Pred integrate(const Frame &f) const {
    Pred o;
    if (f.imu.size() < 2)
      return o;
    for (size_t i = 0; i + 1 < f.imu.size(); ++i) {
      const double dt = f.imu[i + 1].t - f.imu[i].t;
      if (dt <= 0 || dt > 0.1)
        continue;
      o.R = o.R * expSO3((f.imu[i].gyro - bias) * dt);
      o.dt += dt;
    }
    o.ok = o.dt > 0.02;
    return o;
  }
  Mat4 delta(const Frame &f) override {
    Pred pr = integrate(f);
    cache[f.index] = pr;
    if (cache.size() > 4)
      cache.erase(cache.begin());
    if (!pr.ok)
      return last;
    // rotate the previous body-frame displacement into the new body frame
    const Vec3 t = rot(last).transpose() * trans(last);
    return makeT(pr.R, t);
  }
  // A frame's samples run to the start of the next sweep that arrived. When
  // sweeps are missing in between, that is not the end of its own points. The
  // measure is the longest sweep seen: an empty or cut one has a short span.
  double sweep = 0;
  bool gap_after(const Frame &f) const {
    return sweep > 0 && !f.imu.empty() && f.imu.back().t > 1.5 * sweep;
  }
  double sweep_end(const Frame &f) const {
    return f.imu.empty() ? 0.0 : gap_after(f) ? sweep : f.imu.back().t;
  }
  // gyro integral of a frame from the time ta to tb after its stamp
  Pred part(const Frame &f, double ta, double tb) const {
    Pred o;
    if (f.imu.size() < 2)
      return o;
    for (size_t i = 0; i + 1 < f.imu.size(); ++i) {
      const double t0 = std::max(ta, f.imu[i].t),
                   t1 = std::min(tb, f.imu[i + 1].t);
      if (t1 <= t0)
        continue;
      o.R = o.R * expSO3((f.imu[i].gyro - bias) * (t1 - t0));
      o.dt += t1 - t0;
    }
    o.ok = true;
    return o;
  }
  Pred between; // of the last predict(), for feedback()
  double steps = 1; // sweeps that the last predict() covers
  Mat4 predict(const Frame &prev, const Frame &cur, double ref) override {
    sweep = std::max({sweep, prev.span, cur.span});
    const Pred a = part(prev, ref * sweep_end(prev),
                        prev.imu.empty() ? 0.0 : prev.imu.back().t),
               b = part(cur, 0.0, ref * sweep_end(cur));
    between = Pred();
    steps = 1;
    if (!a.ok || !b.ok)
      return last;
    between.R = a.R * b.R, between.dt = a.dt + b.dt;
    between.ok = between.dt > 0.02;
    if (gap_after(prev)) // the last velocity over the whole gap
      steps = between.dt / sweep;
    return makeT(between.R, steps * (rot(last).transpose() * trans(last)));
  }
  bool rotation_curve(const Frame &f, std::vector<double> &t,
                      std::vector<Mat3> &R) const override {
    if (f.imu.size() < 2)
      return false;
    t.assign(1, f.imu[0].t), R.assign(1, Mat3::Identity());
    for (size_t i = 0; i + 1 < f.imu.size(); ++i) {
      const double te = std::min(f.imu[i + 1].t, sweep_end(f)),
                   dt = te - f.imu[i].t;
      if (dt <= 0)
        continue;
      t.push_back(te);
      R.push_back(R.back() * expSO3((f.imu[i].gyro - bias) * dt));
    }
    return t.size() > 1;
  }
  void feedback(const Frame &, const Mat4 &s) override {
    last = s;
    if (between.ok) { // predict() is in use: the same interval as `s`
      if (steps != 1) // `last` is the motion of one sweep
        last = makeT(expSO3(logSO3(rot(s)) / steps), trans(s) / steps);
      const Vec3 e = logSO3(between.R.transpose() * rot(s));
      bias -= gain * e / between.dt;
      for (int k = 0; k < 3; ++k)
        bias(k) = std::max(-bmax, std::min(bmax, bias(k)));
      return;
    }
    // `s` is the matched motion over the previous frame's interval: that is
    // the frame whose gyro integral was cached just before
    int prev = -1;
    for (auto &kv : cache)
      if (kv.first < (int)(cache.rbegin()->first))
        prev = kv.first;
    auto it = cache.find(prev);
    if (it == cache.end() || !it->second.ok)
      return;
    const Vec3 err = logSO3(it->second.R.transpose() * rot(s)); // true - gyro
    bias -= gain * err / it->second.dt;
    for (int k = 0; k < 3; ++k)
      bias(k) = std::max(-bmax, std::min(bmax, bias(k)));
  }
};
L3D_REGISTER(IOdometry, "imu", ImuOdometry);

struct NoOdometry : IOdometry {
  explicit NoOdometry(const Params &) {}
  Mat4 delta(const Frame &) override { return Mat4::Identity(); }
};
L3D_REGISTER(IOdometry, "none", NoOdometry);

struct NoDeskew : IDeskewer {
  explicit NoDeskew(const Params &) {}
  Cloud run(const Cloud &pts, const std::vector<double> &,
            const Mat4 &) const override {
    return pts;
  }
};
L3D_REGISTER(IDeskewer, "none", NoDeskew);

// Each point is moved by the fraction of the sweep motion elapsed when it was
// fired; a static sweep is untouched.
struct MotionDeskew : IDeskewer {
  double st, sr, scale, ref; // scale: diagnostic (1 = the motion as predicted);
                             // ref: the sweep fraction the cloud is brought to
                             // (0 = start, 0.5 = middle: the pose then belongs
                             // to that time)
  explicit MotionDeskew(const Params &p)
      : st(p.get("static_trans", 1e-4)), sr(p.get("static_rot", 1e-5)),
        scale(p.get("scale", 1.0)), ref(p.get("ref", 0.0)) {}
  Cloud run(const Cloud &pts, const std::vector<double> &frac,
            const Mat4 &D) const override {
    const Vec3 w = scale * logSO3(rot(D));
    if (trans(D).norm() < st && w.norm() < sr)
      return pts;
    const Vec3 t = scale * trans(D);
    Cloud out(pts.size());
    for (size_t i = 0; i < pts.size(); ++i)
      out[i] = expSO3((frac[i] - ref) * w) * pts[i] + (frac[i] - ref) * t;
    return out;
  }
  Cloud run_curve(const Cloud &pts, const std::vector<double> &frac,
                  const Mat4 &D, const std::vector<double> &t,
                  const std::vector<Mat3> &R) const override {
    auto at = [&](double s) -> Mat3 {
      size_t k = std::upper_bound(t.begin(), t.end(), s) - t.begin();
      k = std::min(std::max<size_t>(k, 1), t.size() - 1);
      const double a = (s - t[k - 1]) / (t[k] - t[k - 1]);
      return R[k - 1] *
             expSO3(std::min(std::max(a, 0.0), 1.0) *
                    logSO3(R[k - 1].transpose() * R[k]));
    };
    const Mat3 R0t = at(ref * t.back()).transpose();
    Cloud out(pts.size());
    for (size_t i = 0; i < pts.size(); ++i)
      out[i] = R0t * (at(frac[i] * t.back()) * pts[i]) +
               (frac[i] - ref) * trans(D);
    return out;
  }
};
L3D_REGISTER(IDeskewer, "motion", MotionDeskew);

// The last n_scans inserted sweeps, voxel merged, with a k-d tree rebuilt on
// each insertion. A sweep is inserted only after the robot moved min_dist or
// turned min_angle since the previous insertion.
struct WindowMap : ILocalMap {
  size_t n;
  double voxel, min_dist, min_angle, radius;
  std::deque<Cloud> clouds;
  Cloud pts;
  KdTree kd;
  bool have_last = false, built = false;
  Mat4 last_T = Mat4::Identity();
  explicit WindowMap(const Params &p)
      : n((size_t)p.get("n_scans", 30)), voxel(p.get("voxel", 0.2)),
        min_dist(p.get("min_dist", 0.3)),
        min_angle(p.get("min_angle_deg", 5.0) * M_PI / 180.0),
        radius(p.get("radius", 35.0)) {}
  bool empty() const override { return !built; }
  const Cloud &points() const { return pts; }
  int knn(const Vec3 &q, int k, double maxd2, Vec3 *out_pts,
          double *out_d2) const override {
    int idx[64];
    const int n = kd.knn(q, std::min(k, 64), maxd2, idx, out_d2);
    for (int b = 0; b < n; ++b)
      out_pts[b] = pts[idx[b]];
    return n;
  }
  bool insert(const Cloud &world, const Mat4 &T) override {
    if (have_last && (trans(T) - trans(last_T)).norm() <= min_dist &&
        rotAngle(inv(last_T) * T) <= min_angle)
      return false;
    clouds.push_back(world);
    if (clouds.size() > n)
      clouds.pop_front();
    last_T = T;
    have_last = true;
    Cloud all;
    for (auto &c : clouds)
      for (auto &p : c)
        if ((p - trans(T)).norm() < radius)
          all.push_back(p);
    pts = voxel_centroid(all, voxel);
    kd.build(&pts);
    built = true;
    return true;
  }
};
L3D_REGISTER(ILocalMap, "window", WindowMap);
// WindowMap owns `pts`; kd holds a pointer to it, so it must not be copied or
// moved after construction.

// Incremental voxel-hash map (the iVox of Faster-LIO): points live in a hash of
// voxels, a sweep is inserted point by point (no rebuild), neighbours of a
// query come from its own voxel and the voxels around it, and voxels further
// than `radius` from the robot are dropped on insertion. The k nearest are
// exact among the points of the searched voxels; the neighbour search reaches
// about one `voxel` size around the query (nearby = 7, 19 or 27 voxels), so
// keep `voxel` at or above the correspondence gate you rely on.
struct IVoxMap : ILocalMap {
  struct Cell { // one slot of the open-addressing table
    uint64_t key = kEmpty;
    int slot = 0,
        n = 0; // points live in pool[slot * max_pts, slot * max_pts + n)
  };
  static constexpr uint64_t kEmpty = ~0ull;
  static constexpr int kMaxPts = 1024;
  double voxel, res2, min_dist, min_angle, radius;
  float res2f;
  size_t max_pts, base_pts, cap; // storage per cell; limit at scale 1; limit now
  double base_res2;
  // Finer scale: a smaller spacing, and as many more points per cell as a
  // surface then holds (1 / scale^2).
  void set_scale(double s) override {
    res2f = (float)(base_res2 * s * s);
    cap = std::min(max_pts, (size_t)std::lround(base_pts / (s * s)));
  }
  int prune_every, n_inserts = 0;
  std::vector<std::array<int, 3>> offs;
  std::vector<Cell> table;
  std::vector<float> pool; // per slot: x[max_pts], y[max_pts], z[max_pts]
                           // (float, SoA: the distance loop vectorises)
  std::vector<int> free_slots;
  size_t used = 0, n_slots = 0, n_new = 0, n_refused = 0;
  double refused() const override {
    return n_new ? (double)n_refused / n_new : 0;
  }
  bool have_last = false;
  Mat4 last_T = Mat4::Identity();
  explicit IVoxMap(const Params &p)
      : voxel(p.get("voxel", 0.5)), res2(std::pow(p.get("res", 0.2), 2)),
        min_dist(p.get("min_dist", 0.3)),
        min_angle(p.get("min_angle_deg", 5.0) * M_PI / 180.0),
        radius(p.get("radius", 60.0)),
        max_pts((size_t)std::min<double>(
            kMaxPts, std::ceil(p.get("max_pts", 20) /
                               std::pow(p.get("scale_min", 1.0), 2)))),
        base_pts((size_t)std::min<double>(kMaxPts, p.get("max_pts", 20))),
        cap(base_pts), base_res2(res2),
        prune_every((int)p.get("prune_every", 4)) {
    res2f = (float)res2;
    const int nearby = (int)p.get("nearby", 7);
    for (int m = 0; m <= 3; ++m) // own cell first, then faces, edges, corners
      for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
          for (int z = -1; z <= 1; ++z)
            if (std::abs(x) + std::abs(y) + std::abs(z) == m &&
                (nearby == 7    ? m <= 1
                 : nearby == 19 ? m <= 2
                                : true))
              offs.push_back({x, y, z});
    table.assign(1 << 14, Cell{});
  }
  bool empty() const override { return used == 0; }
  size_t size() const {
    size_t n = 0;
    for (auto &c : table)
      if (c.key != kEmpty)
        n += c.n;
    return n;
  }
  static int64_t cell(double v, double s) { return (int64_t)std::floor(v / s); }
  static uint64_t pack(int64_t x, int64_t y, int64_t z) {
    const int64_t off = 1 << 20;
    return (((uint64_t)(x + off) & 0x1FFFFF) << 42) |
           (((uint64_t)(y + off) & 0x1FFFFF) << 21) |
           ((uint64_t)(z + off) & 0x1FFFFF);
  }
  static size_t mix(uint64_t k) {
    k ^= k >> 31; // all of x, y, z must reach the low bits that index the table
    k *= 0x9E3779B97F4A7C15ull;
    k ^= k >> 29;
    return (size_t)k;
  }
  const Cell *find(uint64_t key) const {
    const size_t mask = table.size() - 1;
    for (size_t i = mix(key) & mask;; i = (i + 1) & mask) {
      if (table[i].key == key)
        return &table[i];
      if (table[i].key == kEmpty)
        return nullptr;
    }
  }
  Cell &find_or_add(uint64_t key) {
    if ((used + 1) * 2 > table.size())
      grow();
    const size_t mask = table.size() - 1;
    size_t i = mix(key) & mask;
    for (;; i = (i + 1) & mask) {
      if (table[i].key == key)
        return table[i];
      if (table[i].key == kEmpty)
        break;
    }
    table[i].key = key;
    if (!free_slots.empty()) {
      table[i].slot = free_slots.back();
      free_slots.pop_back();
    } else {
      table[i].slot = (int)n_slots++;
      if (pool.size() < n_slots * 3 * max_pts)
        pool.resize(std::max(pool.size() * 2, n_slots * 3 * max_pts));
    }
    table[i].n = 0;
    ++used;
    return table[i];
  }
  void grow() { // double the table
    std::vector<Cell> old;
    old.swap(table);
    table.assign(old.size() * 2, Cell{});
    const size_t mask = table.size() - 1;
    for (const Cell &c : old) {
      if (c.key == kEmpty)
        continue;
      size_t i = mix(c.key) & mask;
      while (table[i].key != kEmpty)
        i = (i + 1) & mask;
      table[i] = c;
    }
  }
  // Remove table[i] (linear probing: shift the following entries of the run
  // back), freeing its pool slot.
  void erase_at(size_t i) {
    const size_t mask = table.size() - 1;
    free_slots.push_back(table[i].slot);
    size_t j = i;
    for (;;) {
      j = (j + 1) & mask;
      if (table[j].key == kEmpty)
        break;
      const size_t home = mix(table[j].key) & mask;
      if (((j - home) & mask) >=
          ((j - i) &
           mask)) { // home is not in (i, j]: it can move into the hole
        table[i] = table[j];
        i = j;
      }
    }
    table[i] = Cell{};
    --used;
  }
  bool insert(const Cloud &world, const Mat4 &T) override {
    if (have_last && (trans(T) - trans(last_T)).norm() <= min_dist &&
        rotAngle(inv(last_T) * T) <= min_angle)
      return false;
    last_T = T;
    have_last = true;
    for (const Vec3 &p : world) {
      Cell &c = find_or_add(
          pack(cell(p.x(), voxel), cell(p.y(), voxel), cell(p.z(), voxel)));
      float *x = &pool[(size_t)c.slot * 3 * max_pts], *y = x + max_pts,
            *z = y + max_pts;
      const float px = (float)p.x(), py = (float)p.y(), pz = (float)p.z();
      bool near =
          false; // keep one point per `res` ball: the voxel filter of the map
      for (int i = 0; i < c.n; ++i) {
        const float dx = x[i] - px, dy = y[i] - py, dz = z[i] - pz;
        if (dx * dx + dy * dy + dz * dz < res2f) {
          near = true;
          break;
        }
      }
      if (!near) {
        ++n_new;
        if ((size_t)c.n < cap) {
          x[c.n] = px, y[c.n] = py, z[c.n] = pz;
          ++c.n;
        } else
          ++n_refused;
      }
    }
    if (++n_inserts % prune_every == 0) { // forget what is far behind
      const Vec3 c = trans(T);
      const double r2 = radius * radius;
      for (size_t i = 0; i < table.size();) {
        const Cell &cl = table[i];
        if (cl.key != kEmpty &&
            (cl.n == 0 || (first_point(cl) - c).squaredNorm() > r2))
          erase_at(i); // an entry may have moved into slot i: look again
        else
          ++i;
      }
    }
    return true;
  }
  Vec3 first_point(const Cell &c) const {
    const float *x = &pool[(size_t)c.slot * 3 * max_pts];
    return Vec3(x[0], x[max_pts], x[2 * max_pts]);
  }
  int knn(const Vec3 &q, int k, double maxd2, Vec3 *out_pts,
          double *out_d2) const override {
    const int64_t cx = cell(q.x(), voxel), cy = cell(q.y(), voxel),
                  cz = cell(q.z(), voxel);
    int n = 0, worst = 0;
    double lim = maxd2; // candidates must be closer than this
    const float qx = (float)q.x(), qy = (float)q.y(), qz = (float)q.z();
    // distance from q to the faces of its own cell, per axis: low side, high
    // side
    const double lo[3] = {q.x() - cx * voxel, q.y() - cy * voxel,
                          q.z() - cz * voxel};
    for (const auto &o : offs) { // offs[0] is the cell itself
      double bd2 = 0; // squared distance from q to the neighbouring cell's box
      for (int a = 0; a < 3; ++a)
        if (o[a] != 0) {
          const double d = o[a] < 0 ? lo[a] : voxel - lo[a];
          bd2 += d * d;
        }
      if (bd2 >= lim)
        continue; // nothing in that cell can be closer than what is already
                  // found
      const Cell *c = find(pack(cx + o[0], cy + o[1], cz + o[2]));
      if (!c)
        continue;
      const float *x = &pool[(size_t)c->slot * 3 * max_pts], *y = x + max_pts,
                  *z = y + max_pts;
      const int m = c->n;
      for (int i = 0; i < m; ++i) {
        const float dx = x[i] - qx, dy = y[i] - qy, dz = z[i] - qz;
        const double d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= lim)
          continue;
        if (n <
            k) { // unordered: the k best are kept, the worst one is replaced
          out_d2[n] = d2;
          out_pts[n++] = Vec3(x[i], y[i], z[i]);
          if (n < k)
            continue;
        } else {
          out_d2[worst] = d2;
          out_pts[worst] = Vec3(x[i], y[i], z[i]);
        }
        worst = 0;
        for (int b = 1; b < k; ++b)
          if (out_d2[b] > out_d2[worst])
            worst = b;
        lim = std::min(maxd2, out_d2[worst]);
      }
    }
    return n;
  }
};
L3D_REGISTER(ILocalMap, "ivox", IVoxMap);

// A fixed cloud with a k-d tree, as a map for one match (the back end's
// submaps). `pts` must outlive it.
struct CloudMap : ILocalMap {
  const Cloud &pts;
  KdTree kd;
  explicit CloudMap(const Cloud &c) : pts(c) { kd.build(&c); }
  bool empty() const override { return pts.empty(); }
  bool insert(const Cloud &, const Mat4 &) override { return false; }
  int knn(const Vec3 &q, int k, double maxd2, Vec3 *out_pts,
          double *out_d2) const override {
    int idx[64];
    const int n = kd.knn(q, std::min(k, 64), maxd2, idx, out_d2);
    for (int b = 0; b < n; ++b)
      out_pts[b] = pts[idx[b]];
    return n;
  }
};

struct DistAngle
    : IKeyframePolicy { // a keyframe every `dist` metres or `angle_deg` degrees
  double dist, angle;
  explicit DistAngle(const Params &p)
      : dist(p.get("dist", 1.0)),
        angle(p.get("angle_deg", 15.0) * M_PI / 180.0) {}
  bool want(const Mat4 &T, const Mat4 *last) const override {
    if (!last)
      return true;
    return (trans(T) - trans(*last)).norm() > dist ||
           rotAngle(inv(*last) * T) > angle;
  }
};
L3D_REGISTER(IKeyframePolicy, "dist_angle", DistAngle);

// Smallest and middle eigenvalue (l0 <= l1) of a symmetric 3x3
// [[a,b,c],[b,d,e],[c,e,f]] and the unit eigenvector of l0, in closed form
// (trigonometric solution of the characteristic cubic; the eigenvector is the
// cross product of two rows of C - l0 I). Returns false if the matrix is
// (numerically) a multiple of the identity or zero.
inline bool smallest_plane(double a, double b, double c, double d, double e,
                           double f, double &l0, double &l1, Vec3 &v) {
  const double p1 = b * b + c * c + e * e;
  const double q = (a + d + f) / 3.0;
  const double p2 =
      (a - q) * (a - q) + (d - q) * (d - q) + (f - q) * (f - q) + 2.0 * p1;
  if (p2 < 1e-24)
    return false;
  const double p = std::sqrt(p2 / 6.0), ip = 1.0 / p;
  const double B00 = (a - q) * ip, B11 = (d - q) * ip, B22 = (f - q) * ip,
               B01 = b * ip, B02 = c * ip, B12 = e * ip;
  const double detB = B00 * (B11 * B22 - B12 * B12) -
                      B01 * (B01 * B22 - B12 * B02) +
                      B02 * (B01 * B12 - B11 * B02);
  const double r = std::max(-1.0, std::min(1.0, detB / 2.0));
  const double phi = std::acos(r) / 3.0;
  const double e_max = q + 2.0 * p * std::cos(phi);
  l0 = q + 2.0 * p * std::cos(phi + 2.0 * M_PI / 3.0);
  l1 = 3.0 * q - e_max - l0;
  // eigenvector of l0: the best of the three row cross products of (C - l0 I)
  const Vec3 r0(a - l0, b, c), r1(b, d - l0, e), r2(c, e, f - l0);
  const Vec3 c01 = r0.cross(r1), c02 = r0.cross(r2), c12 = r1.cross(r2);
  const double n01 = c01.squaredNorm(), n02 = c02.squaredNorm(),
               n12 = c12.squaredNorm();
  if (n01 >= n02 && n01 >= n12)
    v = c01 / std::sqrt(n01);
  else if (n02 >= n12)
    v = c02 / std::sqrt(n02);
  else
    v = c12 / std::sqrt(n12);
  return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

// Point-to-plane ICP against the map: planes fitted on the k nearest map
// points, Gauss-Newton on SE(3) with a left perturbation (Jacobian row [p x n,
// n]) and Huber weights; the maximum correspondence distance shrinks over the
// iterations; with degen_remap the translation update is projected onto the
// observable directions.
struct PointToPlaneICP : IScanMatcher {
  int k, max_iter, min_matches;
  std::vector<double> schedule;
  double gscale = 1.0; // turn-aware widening of the gate, set per sweep
  void gate_scale(double s) override { gscale = std::max(1.0, s); }
  double planarity, huber, degen_ratio, neigh_radius;
  bool degen_remap;
  // center: solve for a rotation about the sensor instead of the world origin.
  // About the origin the trust region cuts the step of a far sensor (at 30 m a
  // 1 deg correction needs a 0.52 m translation, the limit is 0.5 m).
  bool center;
  // patch > 0: planes are fitted on all map points within `patch` metres of the
  // nearest one (at most 48), whatever the map's point spacing; 0: on the k
  // nearest, whose extent follows the spacing.
  double patch;
  // prior_r (rad), prior_t (m) > 0: the prediction is a measurement with these
  // sigmas in the solve. The scan counts as n_indep independent points of
  // sigma `sigma_pt` (neighbouring points share their map planes).
  double prior_r, prior_t, sigma_pt, n_indep;
  double reassoc_t, reassoc_r; // neighbours and planes are searched again after
                               // the pose moved this far (or a new stage)
  explicit PointToPlaneICP(const Params &p)
      : k((int)p.get("k", 8)), max_iter((int)p.get("max_iter", 15)),
        min_matches((int)p.get("min_matches", 40)),
        schedule({p.get("d0", 1.0), p.get("d1", 0.6), p.get("d2", 0.4)}),
        planarity(p.get("planarity", 0.1)), huber(p.get("huber", 0.1)),
        degen_ratio(p.get("degen_ratio", 0.02)),
        neigh_radius(p.get("neigh_radius", 1.0)),
        degen_remap(p.get("degen_remap", 1) != 0),
        center(p.get("center", 1) != 0), patch(p.get("patch", 0.0)),
        prior_r(p.get("prior_r", 0.0)), prior_t(p.get("prior_t", 0.0)),
        sigma_pt(p.get("sigma_pt", 0.04)), n_indep(p.get("n_indep", 100)),
        reassoc_t(p.get("reassoc_t", 0.03)),
        reassoc_r(p.get("reassoc_r", 0.005)) {
    if (prior_r > 0 || prior_t > 0)
      center = true; // the prior is written for the sensor-centred step
    if (p.num.count("d3"))
      schedule.push_back(p.get("d3", 0.5));
  }
  static bool weak(const Mat6 &H, double ratio) {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(
        H.bottomRightCorner<3, 3>());
    return es.eigenvalues()(0) < ratio * es.eigenvalues()(2);
  }
  MatchOut match(const Cloud &pts, const Mat4 &T0,
                 const ILocalMap &map) const override {
    MatchOut out;
    Mat4 T = T0;
    out.T = T0;
    Mat6 H = Mat6::Zero();
    std::vector<double> ar;
    double rms = 0, med = 0;
    int it = 0;
    const int np = (int)pts.size();
    std::vector<char> good(np, 0);
    std::vector<Vec3> pc(np),
        pn(np); // plane (centroid, normal) of each point's neighbours, kept
                // between iterations
    Mat4 T_assoc = T0;
    double prev_dmax = -1;
    for (; it < max_iter; ++it) {
      const size_t stage =
          std::min<size_t>(it * schedule.size() / max_iter, schedule.size() - 1);
      // the widening applies to the first stage only: the later ones must stay
      // tight, or distant wrong planes enter the fit
      const double dmax = (stage == 0 ? gscale : 1.0) * schedule[stage];
      const double reach2 = std::pow(std::max(dmax, neigh_radius), 2);
      // neighbours and plane fits depend on the pose only through which map
      // points are near: they are redone when the gate changes or the pose
      // moved by more than reassoc_*, otherwise the residuals use the kept
      // planes
      const Mat4 dT = inv(T_assoc) * T;
      const bool research = it == 0 || dmax != prev_dmax ||
                            trans(dT).norm() > reassoc_t ||
                            rotAngle(dT) > reassoc_r;
      if (research) {
        ++out.queries;
        T_assoc = T;
        prev_dmax = dmax;
        double sr = 0, st = 0;
        int nq = 0, ng = 0;
#pragma omp parallel reduction(+ : sr, st, nq, ng)
        {
          const int kk = patch > 0 ? 48 : k;
          std::vector<Vec3> nb(kk);
          std::vector<double> d2(kk);
#pragma omp for schedule(static)
          for (int a = 0; a < np; ++a) {
            good[a] = 0;
            const Vec3 pw = apply(T, pts[a]);
            int m = k;
            if (patch > 0) {
              if (map.knn(pw, 1, dmax * dmax, nb.data(), d2.data()) < 1)
                continue;
              ++nq;
              const Vec3 c0 = nb[0];
              m = map.knn(c0, kk, patch * patch, nb.data(), d2.data());
              if (m < 5)
                continue;
            } else {
              if (map.knn(pw, k, reach2, nb.data(), d2.data()) < k ||
                  *std::min_element(d2.begin(), d2.end()) >= dmax * dmax)
                continue;
              ++nq;
            }
            double mx = 0, my = 0, mz = 0;
            for (int b = 0; b < m; ++b)
              mx += nb[b].x(), my += nb[b].y(), mz += nb[b].z();
            const double ik = 1.0 / m;
            mx *= ik, my *= ik, mz *= ik;
            double sxx = 0, sxy = 0, sxz = 0, syy = 0, syz = 0, szz = 0;
            for (int b = 0; b < m; ++b) {
              const double dx = nb[b].x() - mx, dy = nb[b].y() - my,
                           dz = nb[b].z() - mz;
              sxx += dx * dx, sxy += dx * dy, sxz += dx * dz;
              syy += dy * dy, syz += dy * dz, szz += dz * dz;
            }
            sxx *= ik, sxy *= ik, sxz *= ik, syy *= ik, syz *= ik, szz *= ik;
            double l0, l1;
            Vec3 nrm;
            if (!smallest_plane(sxx, sxy, sxz, syy, syz, szz, l0, l1, nrm) ||
                !(l0 < planarity * l1))
              continue;
            const Vec3 c(mx, my, mz);
            pn[a] = nrm;
            pc[a] = c;
            good[a] = 1;
            double far2 = 0;
            for (int b = 0; b < m; ++b)
              far2 = std::max(far2, (nb[b] - c).squaredNorm());
            sr += std::sqrt(far2), st += std::sqrt(std::max(0.0, l0)), ++ng;
          }
        }
        if (ng)
          out.patch_r = sr / ng, out.thick = st / ng,
          out.planar = (double)ng / nq;
      }
      // residuals at the current pose, normal equations accumulated in one pass
      // (upper triangle of H)
      double h[21] = {0}, gg[6] = {0};
      double s2 = 0;
      ar.clear();
      {
        const Mat3 R = rot(T);
        const Vec3 t = trans(T);
        for (int a = 0; a < np; ++a) {
          if (!good[a])
            continue;
          const Vec3 pw = R * pts[a] + t;
          const Vec3 &nn = pn[a];
          const double r = nn.dot(pw - pc[a]), ra = std::abs(r);
          const double wt = ra < huber ? 1.0 : huber / std::max(ra, 1e-9);
          const Vec3 pxn = (center ? Vec3(pw - t) : pw).cross(nn);
          const double J[6] = {pxn.x(), pxn.y(), pxn.z(),
                               nn.x(),  nn.y(),  nn.z()};
          int q = 0;
          for (int i = 0; i < 6; ++i) {
            const double wj = wt * J[i];
            gg[i] += wj * r;
            for (int j = i; j < 6; ++j)
              h[q++] += wj * J[j];
          }
          s2 += r * r;
          ar.push_back(ra);
        }
      }
      if ((int)ar.size() < min_matches) {
        out.iters = it;
        return out;
      }
      Vec6 g;
      int q = 0;
      for (int i = 0; i < 6; ++i) {
        g(i) = gg[i];
        for (int j = i; j < 6; ++j)
          H(i, j) = H(j, i) = h[q++];
      }
      rms = std::sqrt(s2 / ar.size());
      std::nth_element(ar.begin(), ar.begin() + ar.size() / 2, ar.end());
      med = ar[ar.size() / 2];
      if (prior_r > 0 || prior_t > 0) {
        // the scan's information per point is scaled so that it counts as
        // n_indep points; everything is in units of that scale
        const double s = sigma_pt * sigma_pt * (double)ar.size() / n_indep;
        if (prior_r > 0) {
          const double l = s / (prior_r * prior_r);
          H.topLeftCorner<3, 3>() += l * Mat3::Identity();
          g.head<3>() += l * logSO3(rot(T) * rot(T0).transpose());
        }
        if (prior_t > 0) {
          const double l = s / (prior_t * prior_t);
          H.bottomRightCorner<3, 3>() += l * Mat3::Identity();
          g.tail<3>() += l * (trans(T) - trans(T0));
        }
      }
      Vec6 delta = -(H + 1e-6 * Mat6::Identity()).ldlt().solve(g);
      if (!delta.allFinite()) {
        out.iters = it;
        return out;
      }
      if (weak(H, degen_ratio) && degen_remap) {
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(
            H.bottomRightCorner<3, 3>());
        Vec3 keep = Vec3::Zero();
        for (int a = 0; a < 3; ++a)
          if (es.eigenvalues()(a) > degen_ratio * es.eigenvalues()(2))
            keep += es.eigenvectors().col(a) *
                    es.eigenvectors().col(a).dot(delta.tail<3>());
        delta.tail<3>() = keep;
      }
      delta.head<3>() =
          delta.head<3>().cwiseMax(-0.1).cwiseMin(0.1); // trust region
      delta.tail<3>() = delta.tail<3>().cwiseMax(-0.5).cwiseMin(0.5);
      T = center ? makeT(expSO3(delta.head<3>()) * rot(T),
                         trans(T) + delta.tail<3>())
                 : perturb(T, delta);
      if (delta.head<3>().norm() < 1e-5 && delta.tail<3>().norm() < 1e-4) {
        ++it;
        break;
      }
    }
    out.T = T;
    out.ok = true;
    out.rms = rms;
    out.med = med;
    out.n_eff = (int)ar.size();
    out.iters = it;
    out.H = H;
    out.degenerate = weak(H, degen_ratio);
    return out;
  }
};
L3D_REGISTER(IScanMatcher, "p2plane", PointToPlaneICP);

// Point-to-point ICP with an adaptive correspondence gate and a Geman-McClure
// kernel (the registration of KISS-ICP): nearest map point of every source
// point within `thresh`, residual x - q, Gauss-Newton on SE(3). The gate
// follows the size of the recent motion-model errors (prediction vs. result),
// starting wide. It needs no planes, so it works on the sparse maps and
// ground-dominated scans where the plane fit is poorly constrained.
struct PointToPointICP : IScanMatcher {
  int max_iter;
  double conv, thresh0, thresh_min, range, min_motion, prior_t, prior_r;
  double sum_dev2 = 0; // adaptive gate state (one matcher per pipeline)
  int n_dev = 0;
  explicit PointToPointICP(const Params &p)
      : max_iter((int)p.get("max_iter", 100)), conv(p.get("conv", 1e-4)),
        thresh0(p.get("thresh0", 2.0)), thresh_min(p.get("thresh_min", 0.1)),
        range(p.get("range", 100.0)), min_motion(p.get("min_motion", 0.1)),
        prior_t(p.get("prior_t", 0.0)), prior_r(p.get("prior_r", 0.0)) {}
  double threshold() const {
    return n_dev < 1 ? thresh0
                     : std::max(thresh_min, std::sqrt(sum_dev2 / n_dev));
  }
  MatchOut match(const Cloud &pts, const Mat4 &T0,
                 const ILocalMap &map) const override {
    MatchOut out;
    out.T = T0;
    const double th = threshold(), sigma = th / 3.0, s2 = sigma * sigma;
    static int calls = 0;
    if (const char *dn = std::getenv("L3D_DUMP"))
      if (++calls == std::atoi(dn)) { // debug: write the inputs of this call
                                      // (source, map, start pose, gate)
        if (auto *wm = dynamic_cast<const WindowMap *>(&map)) {
          std::ofstream fs(
              "/tmp/claude-0/s/840028564401/scratchpad/dump_src.txt"),
              fm("/tmp/claude-0/s/840028564401/scratchpad/dump_map.txt"),
              fp("/tmp/claude-0/s/840028564401/scratchpad/dump_pose.txt");
          fs.precision(10), fm.precision(10), fp.precision(12);
          for (const Vec3 &q : pts)
            fs << q.transpose() << "\n";
          for (const Vec3 &q : wm->points())
            fm << q.transpose() << "\n";
          fp << th << "\n" << T0 << "\n";
        }
      }
    Mat4 T = T0;
    const int np = (int)pts.size();
    int it = 0, nm = 0;
    double rms = 0;
    Mat6 H = Mat6::Zero();
    for (; it < max_iter; ++it) {
      H.setZero();
      Vec6 g = Vec6::Zero();
      double sq = 0;
      nm = 0;
      const Mat3 R = rot(T);
      const Vec3 t = trans(T);
      Vec3 nb;
      double d2;
      for (int a = 0; a < np; ++a) {
        const Vec3 x = R * pts[a] + t;
        if (map.knn(x, 1, th * th, &nb, &d2) < 1)
          continue;
        const Vec3 r = x - nb;
        const double r2 = r.squaredNorm(),
                     w = (s2 / (s2 + r2)) * (s2 / (s2 + r2));
        Eigen::Matrix<double, 3, 6> J;
        J << 0, x.z(), -x.y(), 1, 0, 0, //  d r / d (w, v) = [-[x]x, I]
            -x.z(), 0, x.x(), 0, 1, 0, x.y(), -x.x(), 0, 0, 0, 1;
        H += w * J.transpose() * J;
        g += w * J.transpose() * r;
        sq += r2;
        ++nm;
      }
      if (nm < 40) {
        out.iters = it;
        return out;
      }
      rms = std::sqrt(sq / nm);
      if (prior_t > 0) { // the motion model as a weak prior: directions the
                         // data does not fix stay at the prediction
        const Vec3 rr = logSO3(rot(T) * rot(T0).transpose());
        const Vec3 tt = trans(T), rt = tt - trans(T0);
        Eigen::Matrix<double, 3, 6> Jt;
        Jt << 0, tt.z(), -tt.y(), 1, 0, 0, -tt.z(), 0, tt.x(), 0, 1, 0, tt.y(),
            -tt.x(), 0, 0, 0, 1; // d(t)/d(w, v) = [-[t]x, I]
        H += prior_t * Jt.transpose() * Jt;
        g += prior_t * Jt.transpose() * rt;
        for (int a = 0; a < 3; ++a) {
          H(a, a) += prior_r;
          g(a) += prior_r * rr(a);
        }
      }
      const Vec6 d = -(H + 1e-9 * Mat6::Identity()).ldlt().solve(g);
      if (!d.allFinite()) {
        out.iters = it;
        return out;
      }
      if (std::getenv("L3D_DBG"))
        std::cerr << "  it " << it << " nm " << nm << " rms " << rms << " |dw| "
                  << d.head<3>().norm() << " |dv| " << d.tail<3>().norm()
                  << " dv " << d.tail<3>().transpose() << "\n";
      T = perturb(T, d);
      if (d.norm() < conv) {
        ++it;
        break;
      }
    }
    out.T = T;
    out.ok = true;
    out.rms = rms;
    out.med = rms;
    out.gate = th;
    out.n_eff = nm;
    out.iters = it;
    out.H = H;
    return out;
  }
  // adaptive gate: deviation of the result from the prediction (translation
  // plus the displacement of a point at `range` caused by the rotation); only
  // real model errors count, tiny ones would shrink the gate to nothing
  void accepted(const Mat4 &pred, const Mat4 &result) override {
    const Mat4 dT = inv(pred) * result;
    const double ang = rotAngle(dT), dev = trans(dT).norm();
    const double dd =
        std::sqrt(std::pow(2.0 * range * std::sin(ang / 2), 2) + dev * dev);
    if (dd > min_motion) {
      sum_dev2 += dd * dd;
      ++n_dev;
    }
  }
};
L3D_REGISTER(IScanMatcher, "p2point", PointToPointICP);

} // namespace l3d
