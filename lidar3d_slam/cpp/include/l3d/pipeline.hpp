// The SLAM pipeline: wires the front-end modules and the optional back end from
// a Params table.
//   preprocessor / odometry / deskewer / matcher / local_map / keyframe_policy
//   : module names (strings) pre.* odo.* desk.* match.* map.* kf.* : the
//   options of each module      be.* : back-end options (backend=1)
#pragma once
#include <chrono>

#include "backend.hpp"

namespace l3d {
struct SweepInfo {
  double ms = 0, rms = 0, med = 0;
  double res = 0; // median distance to the matched planes
  int n = 0, iters = 0, queries = 0;
  bool degenerate = false;
  double patch_r = 0, thick = 0, planar = 0;
  // parts of ms: preprocessing + deskew, matching, map insertion, back end
  double ms_pre = 0, ms_match = 0, ms_map = 0, ms_back = 0;
  int points = 0;       // after the voxel filter
  bool mapped = true;   // the sweep was inserted into the map
  bool lost = false;    // no acceptable match: the pose is the prediction (or the last pose)
  Mat6 H = Mat6::Zero(); // (rot, trans) information of the match, unscaled
};

class SlamPipeline {
public:
  std::vector<Mat4> poses, poses_opt; // front-end pose of every sweep (start of
                                      // sweep), and after the final solve
  std::vector<SweepInfo> info;
  const IOdometry &odometry() const { return *odom_; }
  Cloud last_world; // the last sweep, deskewed and filtered, in the world frame of `poses`
  double map_refused() const { return lmap_->refused(); }
  std::unique_ptr<PoseGraphBackend> backend;
  int misfits = 0;  // matches refused by fit_ratio
  int reseeded = 0; // lost sweeps that were inserted because the loss lasted
  int rejected = 0, rescued = 0; // rejected matches; rejected ones recovered by a re-seed

  explicit SlamPipeline(const Params &p) {
    pre_ = Registry<IPreprocessor>::get().build(p.gets("preprocessor", "voxel"),
                                                sub(p, "pre."));
    if (p.get("map_voxel", 0.0) >
        0) { // a finer cloud for the map than the one that is matched
      Params mp = sub(p, "pre.");
      mp.num["voxel"] = p.get("map_voxel", 0.0);
      map_pre_ = Registry<IPreprocessor>::get().build(
          p.gets("preprocessor", "voxel"), mp);
    }
    odom_ = Registry<IOdometry>::get().build(p.gets("odometry", "wheel"),
                                             sub(p, "odo."));
    desk_ = Registry<IDeskewer>::get().build(p.gets("deskewer", "motion"),
                                             sub(p, "desk."));
    matcher_ = Registry<IScanMatcher>::get().build(p.gets("matcher", "p2plane"),
                                                   sub(p, "match."));
    Params lp = sub(p, "map.");
    if (p.get("pre.target_n", 0) > 0) // room for the finest scale
      lp.num["scale_min"] = std::min(
          1.0, p.get("pre.voxel_min", 0.1) /
                   p.get("pre.scale_ref", p.get("pre.voxel", 0.3)));
    lmap_ = Registry<ILocalMap>::get().build(p.gets("local_map", "ivox"), lp);
    policy_ = Registry<IKeyframePolicy>::get().build(
        p.gets("keyframe_policy", "dist_angle"), sub(p, "kf."));
    if (p.get("backend", 1) != 0)
      backend = std::make_unique<PoseGraphBackend>(sub(p, "be."));
    // The poses belong to the fraction desk.ref of a sweep. gyro_mid: predict
    // from ref to ref (else the prediction is ref x sweep late); gyro_deskew:
    // move the points along the measured rotation instead of a constant rate.
    pose_ref_ = p.get("desk.ref", 0.0);
    gyro_mid_ = p.get("gyro_mid", 1) != 0;
    gyro_deskew_ = p.get("gyro_deskew", 1) != 0;
    passes_ = (int)p.get("passes", 1);
    max_t_ = p.get("max_corr_t", 1.0);
    max_r_ = p.get("max_corr_r", 0.35);
    init_max_ =
        p.get("init_speed_max", 0.0); // >0: the second sweep tries forward
                                      // steps 0..max (m), keeps the best fit
    // Turn-aware gate: the prediction's heading is uncertain by about
    // turn rate x timing jitter (2-D: --odom-tau); at range `turn_range` that
    // is a position error, which widens the correspondence gate and the
    // plausibility bounds. turn_tau = 0 switches it off.
    turn_tau_ = p.get("turn_tau", 0.0);
    turn_range_ = p.get("turn_range", 10.0);
    // Rescue: when a match fails or is implausible, the match is tried again
    // from yaw-rotated seeds (+-k * rescue_deg, k = 1..rescue_n) and from a
    // half step; the best fit (smallest median residual) that is plausible
    // against the widened gate is kept.
    rescue_deg_ = p.get("rescue_deg", 0.0);
    rescue_n_ = (int)p.get("rescue_n", 3);
    rescue_q_ = p.get("rescue_q", 0.0); // >0: also when the residual exceeds
                                        // this multiple of its running level
    rescue_t_ = p.get("rescue_t", 0.15); // translation seeds (m, body x and y)
    coast_ = p.gets("lost", "stop") ==
             "coast"; // when the match is lost: "stop" (at rest) or "coast"
                      // (keep the prediction)
    // A lost sweep has only a predicted pose. It stays out of the map and is no
    // keyframe; after lost_skip lost sweeps in a row one is inserted, or the
    // track could never continue in a place the map does not know.
    // 0: every sweep is inserted.
    lost_skip_ = (int)p.get("lost_skip", 30);
    // A match can converge on a sweep of nonsense. It fits badly then: the median
    // distance to the planes is several times its usual level. >0: a match above
    // this multiple of the running level is refused (the sweep is lost).
    fit_ratio_ = p.get("fit_ratio", 0.0);
    lost_spread_ = p.get("lost_spread", 1) != 0;
    reseed_pts_ = (int)p.get("reseed_pts", 200); // fewer points cannot start a map
  }

  Mat4 process(const Frame &f) {
    const auto t0 = std::chrono::steady_clock::now();
    Cloud pts;
    std::vector<double> frac;
    pre_->run(f, pts, frac);
    const bool first = poses.empty();
    Mat4 T;
    if (first) { // gravity-aligned start: world z is up, yaw 0
      const Eigen::Vector2d g =
          f.gravity ? *f.gravity : Eigen::Vector2d::Zero();
      T = makeT(rpyMat(g(0), g(1), 0.0), Vec3::Zero());
    } else {
      T = orthonormalized(
          T_ * (gyro_mid_ ? odom_->predict(prev_frame_, f, pose_ref_)
                          : odom_->delta(
                                prev_frame_))); // asked now, after the module's
                                                // feedback (velocity-based
                                                // modules)
    }
    const Mat4 T_start = T;
    Mat4 delta = odom_->delta(f);
    // predicted turn of this sweep -> how far the prediction may be off
    const double period = (have_stamp_ && f.stamp > prev_stamp_)
                              ? std::min(0.5, f.stamp - prev_stamp_)
                              : 0.1;
    turn_err_ = turn_tau_ > 0
                    ? turn_range_ * turn_tau_ * logSO3(rot(delta)).norm() /
                          period
                    : 0.0; // metres at turn_range
    gscale_ = 1.0 + turn_err_ / 0.5;
    prev_stamp_ = f.stamp, have_stamp_ = true;
    prev_frame_ = f;
    std::vector<double> ct;
    std::vector<Mat3> cR;
    const bool curve = gyro_deskew_ && odom_->rotation_curve(f, ct, cR);
    Cloud body = curve ? desk_->run_curve(pts, frac, delta, ct, cR)
                       : desk_->run(pts, frac, delta);
    MatchOut out;
    const auto t1 = std::chrono::steady_clock::now();
    bool matched = false, tried = false;
    if (!lmap_->empty()) {
      tried = true;
      if (init_max_ > 0 &&
          poses.size() == 1) { // no velocity yet: pick the best first step
        double best_med = 1e300, best_x = 0;
        for (double x = 0; x <= init_max_ + 1e-9; x += 0.2) {
          Mat4 Tx = T;
          Tx(0, 3) += rot(T)(0, 0) * x, Tx(1, 3) += rot(T)(1, 0) * x,
              Tx(2, 3) += rot(T)(2, 0) * x;
          const MatchOut o = matcher_->match(body, Tx, *lmap_);
          if (o.ok && o.med < best_med)
            best_med = o.med, best_x = x;
        }
        if (best_med < 1e300)
          T = T * makeT(Mat3::Identity(), Vec3(best_x, 0, 0));
      }
      const Mat4 T_pred = T;
      matcher_->gate_scale(gscale_);
      out = matcher_->match(body, T, *lmap_);
      const bool misfit = out.ok && !fits(out);
      misfits += misfit;
      const bool good = out.ok && !misfit && plausible(T_pred, out.T);
      const bool poor = good && rescue_q_ > 0 && rms_level_ > 0 &&
                        out.rms > rescue_q_ * rms_level_;
      if (good && !poor) {
        T = out.T;
        matched = true;
        matcher_->accepted(T_pred, out.T);
        rms_level_ = rms_level_ > 0 ? 0.95 * rms_level_ + 0.05 * out.rms
                                    : out.rms;
      } else {
        if (!good) {
          out.ok = false;
          ++rejected;
        }
        if (good && poor) { // keep the poor match as the fallback
          T = out.T;
          matched = true;
        }
        if (rescue_deg_ > 0) {
          MatchOut best;
          best.med = (good && poor) ? 0.8 * out.med : 1e300; // must be clearly
                                                             // better than
                                                             // the poor match
          std::vector<Mat4> seeds;
          for (int k = 1; k <= rescue_n_; ++k)
            for (int sgn = -1; sgn <= 1; sgn += 2) {
              const double a = sgn * k * rescue_deg_ * M_PI / 180.0;
              seeds.push_back(T_pred *
                              makeT(expSO3(Vec3(0, 0, a)), Vec3::Zero()));
            }
          // a half step: the prediction overshoots when the motion stops
          seeds.push_back(T_ * interpDelta(inv(T_) * T_pred, 0.5));
          seeds.push_back(T_); // stopped
          if (rescue_t_ > 0)
            for (const Vec3 &d : {Vec3(1, 0, 0), Vec3(-1, 0, 0), Vec3(0, 1, 0),
                                  Vec3(0, -1, 0)})
              seeds.push_back(T_pred * makeT(Mat3::Identity(), rescue_t_ * d));
          for (const Mat4 &Ts : seeds) {
            const MatchOut o = matcher_->match(body, Ts, *lmap_);
            if (o.ok && fits(o) && plausible(T_pred, o.T, 2.0) &&
                o.med < best.med)
              best = o;
          }
          if (best.ok && best.med < 1e299) {
            out = best;
            T = best.T;
            matched = true;
            ++rescued;
            matcher_->accepted(T_pred, best.T);
          }
        }
      }
      for (int pass = 1; pass < passes_ && matched;
           ++pass) { // re-deskew with the estimated motion, match again
        body = desk_->run(pts, frac, inv(T_) * T);
        MatchOut o2 = matcher_->match(body, T, *lmap_);
        if (o2.ok && fits(o2) && plausible(T_pred, o2.T)) {
          T = o2.T;
          out = o2;
        } else {
          matched = false;
          out.ok = false;
        }
      }
    }
    T = orthonormalized(T);
    Mat4 step = Mat4::Identity();
    if (!first)
      step = inv(T_) * T;
    if (tried && !out.ok && !coast_)
      step = Mat4::Identity(); // lost the map: assume stopped rather than
                               // extrapolate
    const bool lost = tried && !out.ok;
    // Found again after n lost sweeps: the correction has built up over n + 1
    // sweeps. As the motion of one it would be a jump of the velocity.
    if (lost_spread_ && matched && since_match_ > 0)
      step = inv(T_) * T_start *
             interpDelta(inv(T_start) * T, 1.0 / (since_match_ + 1));
    since_match_ = lost ? since_match_ + 1 : 0;
    odom_->feedback(f, step);
    T_ = T;
    const auto t2 = std::chrono::steady_clock::now();
    Cloud world;
    if (map_pre_) {
      Cloud mpts;
      std::vector<double> mfrac;
      map_pre_->run(f, mpts, mfrac);
      const Cloud mbody = desk_->run(mpts, mfrac, delta);
      world.reserve(mbody.size());
      for (const Vec3 &q : mbody)
        world.push_back(apply(T, q));
    } else {
      world.reserve(body.size());
      for (const Vec3 &q : body)
        world.push_back(apply(T, q));
    }
    if (!map_pre_)
      lmap_->set_scale(pre_->scale());
    lost_run_ = lost ? lost_run_ + 1 : 0;
    const bool reseed =
        lost && lost_run_ > lost_skip_ && (int)body.size() >= reseed_pts_;
    const bool use = !lost || lost_skip_ <= 0 || reseed;
    if (use)
      lmap_->insert(world, T);
    if (reseed) // a new piece of map: its own level
      lost_run_ = 0, ++reseeded, n_level_ = 0;
    if (matched && !lost && out.med > 0) { // the mean of the first 20, then a slow average
      n_level_ = std::min(n_level_ + 1, 20);
      fit_level_ += (out.med - fit_level_) / n_level_;
    }
    last_world = std::move(world);
    const auto t3 = std::chrono::steady_clock::now();
    if (use && backend && policy_->want(T, have_kf_ ? &last_kf_T_ : nullptr)) {
      backend->add_keyframe(f.index, f.stamp, T, voxel_centroid(body, 0.4),
                            f.gravity);
      last_kf_T_ = T;
      have_kf_ = true;
    }
    poses.push_back(T);
    SweepInfo si;
    si.ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0)
                .count();
    auto part = [](auto a, auto b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
    si.ms_pre = part(t0, t1), si.ms_match = part(t1, t2), si.ms_map = part(t2, t3);
    si.ms_back = si.ms - part(t0, t3);
    si.points = (int)pts.size();
    si.lost = lost, si.mapped = use;
    si.H = out.H;
    si.rms = out.rms;
    si.med = out.gate, si.res = out.med;
    si.n = out.n_eff;
    si.iters = out.iters;
    si.queries = out.queries;
    si.degenerate = out.degenerate;
    si.patch_r = out.patch_r, si.thick = out.thick, si.planar = out.planar;
    info.push_back(si);
    return T;
  }

  // Back-end-only mode: the pose of the sweep comes from outside (e.g. an
  // odometry with known drift); the front end's matcher and map are not used,
  // the sweep only feeds the keyframes.
  Mat4 track_external(const Frame &f, const Mat4 &T) {
    Cloud pts;
    std::vector<double> frac;
    pre_->run(f, pts, frac);
    if (backend && policy_->want(T, have_kf_ ? &last_kf_T_ : nullptr)) {
      backend->add_keyframe(f.index, f.stamp, T, voxel_centroid(pts, 0.4),
                            f.gravity);
      last_kf_T_ = T;
      have_kf_ = true;
    }
    poses.push_back(T);
    info.emplace_back();
    return T;
  }

  // What the back end has corrected so far: map <- odometry. `poses`, and what
  // process() returns, are the odometry's and never jump with a loop.
  Mat4 map_odom() const { return backend ? backend->correction : Mat4(Mat4::Identity()); }
  // The back end's final solve; every sweep's pose is re-expressed through its
  // preceding keyframe's correction.
  void finalize() {
    poses_opt = poses;
    if (!backend || backend->kfs.empty())
      return;
    backend->finalize();
    const auto &kfs = backend->kfs;
    for (size_t n = 0; n < poses.size(); ++n) {
      int k = 0;
      for (int a = 0; a < (int)kfs.size(); ++a)
        if (kfs[a].frame_index <= (int)n)
          k = a;
      poses_opt[n] = kfs[k].T_opt * inv(kfs[k].T_odom) * poses[n];
    }
  }
  Cloud map_points(bool optimized = true, double voxel = 0.2) const {
    Cloud all;
    if (!backend)
      return all;
    for (auto &k : backend->kfs)
      for (const Vec3 &p : k.cloud)
        all.push_back(apply(optimized ? k.T_opt : k.T_odom, p));
    return voxel_centroid(all, voxel);
  }

private:
  bool fits(const MatchOut &o) const {
    return fit_ratio_ <= 0 || n_level_ < 10 || o.med <= fit_ratio_ * fit_level_;
  }
  bool plausible(const Mat4 &Tp, const Mat4 &T, double widen = 1.0) const {
    const Mat4 d = inv(Tp) * T;
    const double g = widen * gscale_;
    return trans(d).norm() < max_t_ * g && logSO3(rot(d)).norm() < max_r_ * g;
  }
  std::unique_ptr<IPreprocessor> pre_, map_pre_;
  std::unique_ptr<IOdometry> odom_;
  std::unique_ptr<IDeskewer> desk_;
  std::unique_ptr<IScanMatcher> matcher_;
  std::unique_ptr<ILocalMap> lmap_;
  std::unique_ptr<IKeyframePolicy> policy_;
  Frame prev_frame_;
  Mat4 T_ = Mat4::Identity(), last_kf_T_ = Mat4::Identity();
  bool have_kf_ = false, coast_ = false;
  int lost_skip_ = 0, reseed_pts_ = 200, lost_run_ = 0, since_match_ = 0;
  bool lost_spread_ = false;
  double fit_ratio_ = 0, fit_level_ = 0;
  int n_level_ = 0; // matches in fit_level_, at most 20
  int passes_ = 1;
  double pose_ref_ = 0;
  bool gyro_mid_ = false, gyro_deskew_ = false;
  double turn_tau_ = 0, turn_range_ = 10, turn_err_ = 0, gscale_ = 1,
         rescue_deg_ = 0, prev_stamp_ = 0;
  int rescue_n_ = 3;
  double rescue_q_ = 0, rescue_t_ = 0.15, rms_level_ = 0;
  bool have_stamp_ = false;
  double max_t_ = 1.0, max_r_ = 0.35, init_max_ = 0.0;
};
} // namespace l3d
