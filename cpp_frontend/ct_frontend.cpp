// Continuous-time 2-D lidar front end (local mapping + pose estimation), no dependencies.
//
// Per scan i (beams j = 0..N-1 measured at s_j = j/N of the sweep between t_i and t_{i+1}):
//   state      begin pose b_i and end pose e_i; beam j sits at b + s_j (e - b)      (CT-ICP style)
//   residual   point-to-line distance to the local surface of a voxel-hash map,       (FAST-LIO2 / iG-LIO style
//              surface = mean and covariance of the points in the 3x3 voxel block     surface statistics)
//   kernel     Geman-McClure, scale from the median residual of the last iteration    (KISS-ICP style adaptive)
//   priors     continuity b_i = e_{i-1}; odometry delta inv(b) e = odom delta with    (Kinematic-ICP style
//              a tight lateral sigma (differential drive cannot slide sideways)        wheeled-robot prior)
//   map        voxel hash, each voxel keeps running sums (n, sum p, sum p p^T), capped
//              at nmax points, cropped to a radius around the robot (no submaps)
// Output: TUM file with b_i (pose at the start of scan i, the convention of sim_generate.py).
// The trajectory starts at the zero pose: no ground truth is read (it is used only in evaluation).
//
// Input binary (written by run_cpp.py), little endian:
//   int32 n, int32 N, float64 dt, float64 t[n], float64 ang[N], float64 beam_time[N] (s after the stamp),
//   float32 scans[n*N],
//   float64 odom[n*3] (odometry relative to its first reading)

#include <sys/stat.h>
#include <algorithm>
#include <array>
#include <deque>
#include <future>
#include <memory>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <queue>
#include <random>
#include <string>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <thread>
#include <vector>
#include <functional>
#include <atomic>
#include <list>
#include <tuple>
#include <mutex>
#include "scan_file.hpp"
#ifdef CT_WITH_FASTMQ
#include "sensor_topics.hpp"
#endif
#include <condition_variable>
#include <cstdarg>
#ifdef CT_WITH_CERES
#include <ceres/ceres.h>
#endif

namespace {

struct Pose {
  double x = 0, y = 0, t = 0;
};

double wrap(double a) { return std::remainder(a, 2.0 * M_PI); }

Pose comp(const Pose& a, const Pose& b) {
  const double c = std::cos(a.t), s = std::sin(a.t);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.t + b.t)};
}

Pose inv(const Pose& a) {
  const double c = std::cos(a.t), s = std::sin(a.t);
  return {-(c * a.x + s * a.y), s * a.x - c * a.y, -a.t};
}

struct Params {
  double vox = 0.10;       // voxel size (m)
  int nb = 2;              // neighbourhood half width in voxels (2 -> 5x5 block, 0.5 m)
  int nmax = 40;           // points kept per voxel
  int min_pts = 6;         // points needed for a line fit
  double planar = 0.50;    // ev_min / ev_max below this -> a line (loose: L2/L3 noise)
  double rmin = 0.15, rmax = 14.0;
  double crop = 20.0;      // map radius around the robot (m)
  int iters = 12;
  double gate0 = 0.30;     // correspondence gate on the first iteration (m)
  double kappa_min = 0.01; // floor of the robust scale (m)
  double sig_cont_t = 0.01, sig_cont_r = 0.003;           // b_i vs e_{i-1}
  double sig_lon_a = 0.005, sig_lon_b = 0.05;             // odometry, along travel
  double sig_lat = 0.002;                                 // odometry, sideways
  double sig_rot_a = 0.002, sig_rot_b = 0.05;             // odometry, heading
  bool deskew = true;      // false: every beam at b (rigid scan)
  bool odom_prior = true;  // false: constant-velocity prediction, weak prior
  int stride = 1;          // use every stride-th beam for registration
  std::string matcher = "ct";  // --matcher: the scan matcher (matchers.hpp)
  // csm+ct: search window half-widths (m, deg), coarse step (m), and the score gain over the prediction needed to move
  double csm_win = 0.3, csm_deg = 4, csm_step = 0.05, csm_gain = 1.05;
  bool adaptive = false;   // line test l0 - sigma^2 < planar_a * l1, sigma from the residuals
  double planar_a = 0.10;
  double noise_scale = 1.0;  // sigma^2 used in the line test = (noise_scale * robust scale)^2
  double soft = 4.0;  // >0: residual variance += soft * (l0 - sigma^2)+ (line scatter beyond the noise)
  double tol = 1e-4;         // stop when the largest step is below this
  double max_step_t = 0, max_step_r = 0;  // >0: cap each Gauss-Newton step (trust region)
  double degen_ratio = 0.15;  // >0: keep the priors stiff when the scan's translation info ratio < this
  // >0: below this translation information ratio, drop the scan's information along the weak direction (solution
  // remapping) so odometry alone decides there: a corridor's forward motion comes from the wheels, not from a scan that
  // cannot see it (left to the scan, corridors come out short, alike on every pass: office_ring 4.4 % short, 162 cm;
  // with it 0.3 %, 14 cm; docs/gpu_loop_search.md). <0 (default): automatic, 0.05 when the odometry is timely and
  // used (no --odom-tau, no --no-odom), 0 otherwise (the CARMEN logs' late, freezing odometry: slightly worse there).
  double degen_remap = -1;
  double robust_prior = 3;   // >0: dynamic covariance scaling of each prior group, Phi = this
  // >0 (degrees): when the odometry's turn this scan differs from the last scan's turn by more than this, the scan is
  // also registered from a constant-turn-rate guess (the odometry's translation, the last turn), and the result whose
  // scan residual (kappa) is lower is kept: a glitched odometry turn starts the match outside its basin otherwise
  double odom_check = 0;
  // >0 (metres): the same for translation. When the odometry's step differs from the last scan's step by more than
  // this (an acceleration the robot cannot make in one scan: a stalled odometry's catch-up, a glitch), the scan is also
  // registered from the constant-velocity guess (the last step, the odometry's turn) with a weak prior, and the result
  // with the lower scan residual (kappa) is kept. In a corridor the map barely constrains the along-axis position, so
  // a wrong odometry step would otherwise be taken as it is
  double odom_seed = 0;
  double odom_seed_deg = 15;  // --odom-seed-deg: the same for the heading step (degrees)
  bool verbose_seed = false;  // --odom-seed-log: one stderr line per check
  // >0: rescue. A scan whose robust residual scale (kappa) exceeds this many times the running noise has lost its
  // basin (typically a fast turn whose odometry increment is several degrees off: the prediction lands beyond the
  // correspondence gate). It is registered again from rotated seeds (rescue_deg steps, both signs) and the lowest-kappa
  // result is kept when its kappa is below half the original's and it has at least as many correspondences
  double rescue = 0;
  // >0 (s): odometry timing jitter. The odometry's heading increment is stale by a variable delay (the log carries the
  // last odometry message, 50-180 ms old on aces), so its heading error grows with the turn RATE: the prior's heading
  // sigma becomes sqrt((a + b |dth|)^2 + (odom_tau |dth| / dt)^2)
  double odom_tau = 0;
  // >0: odometry stalls. A frozen odometry increment (exactly no translation; a heading that still updates is kept) and the first increment after a run of at
  // least odom_stall frozen ones (the catch-up: the motion of the whole stall at once) are not trusted: that scan's
  // prediction is the last motion and its odometry prior is weak (5 cm / 0.05 rad), so the scan match decides. A robot
  // that really stands still is not affected (its scans say so); a stalled odometry no longer pins the pose
  int odom_stall = 0;
  // 1: a frozen translation counts as a stall even while the heading updates (mit-csail); 0: only a fully frozen
  // reading (a robot turning in place reports exactly no translation; --odom-seed judges the catch-up instead)
  int odom_stall_xy = 0;
  // Odometry stream (the input's optional ODS1 block: every odometry message with its own stamp). When present, the
  // per-scan odometry is not taken from the log but built causally, as a live system would: for the sweep from t_i to
  // t_{i+1}, only messages stamped up to t_{i+1} + tau + odom_wait have arrived; the poses at t_i + tau and
  // t_{i+1} + tau are interpolated between the messages that bracket them, or extrapolated past the newest one.
  // Every increment carries a full 3x3 covariance (body frame: along, sideways, heading), the sum of
  //   motion         the odometry noise model (sig_lon / sig_lat / sig_rot), or the messages' own covariance;
  //   timing         sigma_tau^2 (v_a v_a^T + v_b v_b^T): the stamp uncertainty times the velocity at both ends;
  //   bracketing     (a G^2 / 24)^2 per end (G: the interval between the bracketing messages): interpolation error
  //                  of a motion with acceleration up to a (taken as 3 sigma): small at the stream's own rate, large
  //                  across a gap in the log;
  //   extrapolation  (a h^2 / 6)^2 per end (h: time past the newest message);
  // and the scan registration weighs the odometry by its inverse: no data is dropped, a doubtful increment is wide.
  // tau, the odometry-to-scan time offset, starts at odom_offset and is estimated online (odom_sync): the shift for
  // which the odometry's heading increments best match the registered ones over the recent window.
  bool odom_stream = true;      // use the ODS1 block when the input has one (--no-odom-stream: the per-scan odometry)
  double odom_wait = 0.0;       // s: how long a scan may wait for the odometry message after it
  double odom_offset = 0.0;     // s: initial odometry-to-scan time offset (odometry stamp = scan stamp + tau)
  bool odom_sync = true;        // estimate tau online
  double odom_sig_time = 0.02;  // s: stamp uncertainty after synchronisation
  double odom_acc_lin = 1.0, odom_acc_rot = 2.0;  // m/s^2, rad/s^2: acceleration bounds (bracketing, extrapolation)
  // s: the extrapolated MEAN goes at most this far past the newest message (the velocity is not trusted for longer;
  // the covariance still grows with the whole horizon). A late message corrects the prediction when it arrives: the
  // next sweep re-reads its start pose with the newer messages and moves the prediction (and its continuity anchor)
  // by the difference from what was predicted
  double odom_extrap_max = 0.5;
  // the stream's stamps are checked at load: a pair of consecutive messages whose implied speed exceeds odom_vmax
  // (m/s) or turn rate odom_wmax (rad/s) (1 cm / 0.01 rad slack) has stamps that cannot be when the poses were taken.
  // Above odom_bad_max of such pairs (intel: 59 %, stamped on arrival in bursts; aces, fr079, mit-killian: 0 %) the
  // stream is rejected and the per-scan odometry used (reported as odom_stream_rejected)
  double odom_vmax = 2.0, odom_wmax = 4.0, odom_bad_max = 0.05;
  // --segments a:b,c:d: only these scan ranges (inclusive) are processed, the rest skipped. Each later segment starts
  // from the pose dead-reckoned by odometry across the gap, or (--seg-init file.tum) the pose that trajectory has at
  // the segment's first scan; the pose graph gets a weak link across the gap (a short test of one place, e.g. the
  // first pass of a corridor and a later return to it, instead of the whole log)
  std::vector<std::pair<int, int>> segments;
  // >0: real time. Scan i is not processed before wall time start + (t_i - t_first) / realtime (a live sensor at that
  // speed: 1 = the log's own pace); SLAM keeps whatever it does per scan, so it falls behind when a scan takes longer
  // than the time to the next one. --events then carries "perf": cycle time per scan (mean, max), the budget, the lag
  // and the speed achieved, a few times a second
  double realtime = 0;
  // --realtime-mode: what happens when SLAM is slower than the sensor.
  //   latest (default, a live system): a frame whose successor has already arrived is dropped (its odometry carried
  //          over), so SLAM always works on the newest frame;
  //   queue  (--realtime-all): every frame is processed, queued: the lag grows;
  //   step   every frame, frame by frame: the sensor's clock runs at the speed at most and waits for SLAM (no frame is
  //          missed, no lag; the speed achieved drops below the target instead).
  // The budget is the sensor's frame period / speed in every mode
  int realtime_mode = 0;  // 0 latest, 1 queue, 2 step
  std::string seg_init;
  // >0 (deg): heading search. When the prior's heading sigma exceeds this, the scan's heading is first searched
  // (correlative, against the map's lines) over +-3 sigma (at most rs_max), and the best heading seeds Gauss-Newton:
  // a fast turn's prediction can be outside the matcher's basin (about gate / range: 4 deg at 4 m)
  double rot_search = 0;
  double rs_step = 0.5, rs_max = 15;
  double rescue_deg = 3;
  int rescue_n = 4;
  double chi2_max = 0;       // >0: fall back to odometry if the prior residuals exceed this chi^2
  int perturb = 0;           // >0: basin test every perturb-th scan (does not change the estimate)
  std::string diag;          // per-scan diagnostics file
  double gicp_noise = 0.04;  // --gicp 3 (auto): GICP below this range noise (m, from the scan itself), else line
  double map_weight = 0;     // >0: write a scan's points with weight min(1, tratio / map_weight) (uncertain scans
                             // cannot overwrite structure seen from well-constrained poses)
  double lc_sig_t = 0.02, lc_sig_r = 0.005;  // loop edge sigmas (m, rad)
  bool global_clouds = false;  // loop matching on clouds from optimised poses
  bool odom_calib = false;   // estimate wheel scale and heading-rate bias online from well-constrained stretches
  double info_boost = 0.3;   // >0: weight matches by their information along the weak direction (target ratio)
  double boost_max = 20;
  int gicp = 3;  // 3 (default): auto by the scan noise; 1: GICP / NDT-style residual (block covariance) for every block; 2: hybrid, point-to-line
                 // for line blocks and the covariance residual only for corners / jambs the line test rejects
  std::string oracle_gt, oracle_out;  // DIAGNOSTIC ONLY: shadow tracker against a map built from ground truth
  std::string timing;        // per-scan processing time (ms) file
  std::string loc_map;       // localization mode: frozen prior map (float32 x, y pairs, map frame)
  double loc_init[3] = {0, 0, 0};  // localization mode: start pose in the map frame (as AMCL's initial pose)
  std::string ll_cov;        // lifelong: per-point map covariance used as the removal tolerance (cxx cxy cyy f32)
  double ll_k = 2.0;
  int lc_info = 0;            // --slam loop edges: 0 fixed sigmas, 1 match Hessian x lc_info_scale
  double lc_info_scale = 1.0;
  double lc_floor[2] = {0.0, 0.0};
  double lc_radius = 6.0, lc_win_t = 1.0, lc_win_r = 0.17;  // --slam loop search: candidates within radius, window
  // --slam adaptive loop search (ct_kfmap.hpp KfParams): windows and radius grow with the uncertainty; overlap and
  // place (intersection) triggers; big corrections confirmed by a second match. --lc-adaptive: all three
  bool lc_adapt = false, lc_overlap = false, lc_places = false;
  bool lc_radius_src = true, lc_sc = false;  // --lc-detectors (radius, sc; overlap and place above)
  double lc_unc[3] = {0.012, 0.05, 3.0};           // heading random walk rad/sqrt(m), per-turn rad/rad, k sigma
  double lc_max[3] = {40.0, 12.0, 0.7};            // radius, window translation, window rotation at most
  bool lc_keep_degen = false;                      // --lc-degenerate: keep corridor matches (Hessian-weighted)
  bool lc_free_side = false;                       // --lc-free-side: walls match only from the side they were seen
#ifdef CT_WITH_CERES
  int solver = 2;                                  // --solver gn-pcg|lm-pcg|ceres (ct_kfmap.hpp); ceres where built in
#else
  int solver = 0;                                  // --solver gn-pcg|lm-pcg|ceres (ct_kfmap.hpp)
#endif
  bool lc_bnb = false;                             // --lc-bnb: the wide loop search by branch and bound (ct_kfmap.hpp)
  // the live viewer (slam_viewer): events as JSON lines; a control file re-read while running (lines "name value");
  // --kp name=value: a keyframe-map parameter at the start (the same names)
  std::string events, control;
  std::vector<std::pair<std::string, double>> kp_set;
  double lc_degen_scale = 0.034;
  std::string lifelong;      // localization mode: maintain the map (removals / additions), write it here (f32 x y)
  std::string loc_map_cov;   // localization mode: per-point map covariance (float32 cxx cxy cyy, map_uncertainty.py)
  std::string cov_out;       // per-scan information matrix of the scan match (t, H00 H01 H02 H11 H12 H22)
  std::string dump_graph;    // write keyframes and graph edges (diagnosis of the back end)
  bool kfmap = false;        // keyframe / submap map with regret (ct_kfmap.hpp) instead of the one-way voxel map
  int kf_win = 8, render_submaps = 2;
  double kf_dist = 0.25, kf_time = 0.5;
  double kf_unc = 0;
  int map_opt = 0;
  double map_opt_info = 0.1;
  bool async = false, omp = true;
  bool kf_graph = false;  // submaps as pose-graph nodes with loop closure (global regret)
  bool loop = false;         // back end: keyframes, loop closure, pose graph (ct_backend.hpp)
  int median = 1;          // beam-median gate: 1 drop spikes, 2 also replace by the median
  double median_gate = 0.4;
  // >0 (deg): shadow filter (laser_filters' ScanShadowsFilter). At a jump between neighbouring beams, a beam that meets
  // the line between the two returns at under this angle has hit an edge: its farther return is a mixed pixel / veil
  // (a point between the corner and the wall behind it) and is dropped
  double shadow_deg = 0;
  // >0 (deg): returns whose surface meets the beam at under this incidence are dropped (grazing: long range error)
  double graze_min = 0;
};

struct Vox {
  int c = 0;       // points written (cap, minimum-points test)
  double n = 0;    // weight sum (statistics): uncertain scans write with weight < 1
  double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
};

struct Line {
  bool ok = false;  // a line (point-to-line residual)
  double mx = 0, my = 0, nx = 0, ny = 0, excess = 0;
  bool cov = false;  // block statistics available (GICP residual: lines, corners and door jambs alike)
  double cxx = 0, cxy = 0, cyy = 0;
};

inline int64_t key(int ix, int iy) {
  // pack both cell indices as unsigned 32-bit (shifting a negative signed value is undefined in C++17; UBSan)
  return static_cast<int64_t>((static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) | static_cast<uint32_t>(iy));
}

class VoxelMap {
 public:
  explicit VoxelMap(const Params& p) : p_(p) {}

  void add(double x, double y, double w = 1.0) {
    const int ix = static_cast<int>(std::floor(x / p_.vox));
    const int iy = static_cast<int>(std::floor(y / p_.vox));
    Vox& v = m_[key(ix, iy)];
    if (v.c >= p_.nmax) return;
    v.c++;
    v.n += w;
    v.sx += w * x; v.sy += w * y;
    v.sxx += w * x * x; v.sxy += w * x * y; v.syy += w * y * y;
  }

  // Local line from the (2 nb + 1)^2 block around (x, y); cached per scan.
  const Line& line(double x, double y) {
    const int ix = static_cast<int>(std::floor(x / p_.vox));
    const int iy = static_cast<int>(std::floor(y / p_.vox));
    const int64_t k = key(ix, iy);
    auto it = cache_.find(k);
    if (it != cache_.end()) return it->second;
    Vox s;
    for (int dx = -p_.nb; dx <= p_.nb; ++dx)
      for (int dy = -p_.nb; dy <= p_.nb; ++dy) {
        auto f = m_.find(key(ix + dx, iy + dy));
        if (f == m_.end()) continue;
        const Vox& v = f->second;
        s.c += v.c; s.n += v.n; s.sx += v.sx; s.sy += v.sy;
        s.sxx += v.sxx; s.sxy += v.sxy; s.syy += v.syy;
      }
    Line L;
    ++lines_built;
    if (s.c >= p_.min_pts && s.n > 0) {
      const double mx = s.sx / s.n, my = s.sy / s.n;
      const double cxx = s.sxx / s.n - mx * mx, cxy = s.sxy / s.n - mx * my,
                   cyy = s.syy / s.n - my * my;
      const double tr = cxx + cyy, dt = cxx * cyy - cxy * cxy;
      const double disc = std::sqrt(std::max(0.25 * tr * tr - dt, 0.0));
      const double l1 = 0.5 * tr + disc, l0 = 0.5 * tr - disc;
      const double ext = p_.vox * 0.5;  // the points must spread along the line
      const bool flat = p_.adaptive ? (l0 - noise2_ < p_.planar_a * l1) : (l0 < p_.planar * l1);
      L.cov = true;
      L.mx = mx; L.my = my; L.cxx = cxx; L.cxy = cxy; L.cyy = cyy;
      if (l1 > ext * ext * 0.25 && flat) {
        // eigenvector of l0
        double ax = cxy, ay = l0 - cxx, bx = l0 - cyy, by = cxy;
        double nx, ny;
        if (ax * ax + ay * ay > bx * bx + by * by) { nx = ax; ny = ay; } else { nx = bx; ny = by; }
        const double nn = std::hypot(nx, ny);
        if (nn > 1e-12) L.ok = true, L.nx = nx / nn, L.ny = ny / nn, L.excess = std::max(l0 - noise2_, 0.0);
      }
    }
    return cache_.emplace(k, L).first->second;
  }

  // remove one point written with weight 1 (lifelong map: a stored point found to be gone)
  void sub(double x, double y) {
    auto f = m_.find(key(static_cast<int>(std::floor(x / p_.vox)), static_cast<int>(std::floor(y / p_.vox))));
    if (f == m_.end()) return;
    Vox& v = f->second;
    v.c--, v.n -= 1;
    v.sx -= x; v.sy -= y;
    v.sxx -= x * x; v.sxy -= x * y; v.syy -= y * y;
    if (v.c <= 0 || v.n <= 1e-9) m_.erase(f);
  }

  void new_scan() { cache_.clear(); }
  void clear() { m_.clear(); cache_.clear(); }
  // clear() keeps the hash tables' bucket counts, so the iteration order afterwards (and the order of floating-point
  // sums over voxels) depends on what the map held before. reset() releases them: a scratch map then gives the same
  // result whatever ran on it earlier (the loop search uses it: synchronous and worker runs agree)
  void reset() { std::unordered_map<int64_t, Vox>().swap(m_); std::unordered_map<int64_t, Line>().swap(cache_); }
  void set_noise(double s2) { noise2_ = s2; }
  size_t lines_built = 0;

  void crop(double x, double y) {
    const double r2 = p_.crop * p_.crop;
    for (auto it = m_.begin(); it != m_.end();) {
      const Vox& v = it->second;
      const double dx = v.sx / v.n - x, dy = v.sy / v.n - y;
      it = (dx * dx + dy * dy > r2) ? m_.erase(it) : std::next(it);
    }
  }

  size_t size() const { return m_.size(); }

 private:
  const Params& p_;
  std::unordered_map<int64_t, Vox> m_;
  std::unordered_map<int64_t, Line> cache_;
  double noise2_ = 0;
};

// Solve H x = g for a symmetric positive definite 6x6 (Cholesky). Returns false if not SPD.
bool solve6(double H[6][6], const double g[6], double x[6]) {
  double L[6][6] = {};
  for (int i = 0; i < 6; ++i)
    for (int j = 0; j <= i; ++j) {
      double s = H[i][j];
      for (int k = 0; k < j; ++k) s -= L[i][k] * L[j][k];
      if (i == j) {
        if (s <= 0) return false;
        L[i][i] = std::sqrt(s);
      } else {
        L[i][j] = s / L[j][j];
      }
    }
  double y[6];
  for (int i = 0; i < 6; ++i) {
    double s = g[i];
    for (int k = 0; k < i; ++k) s -= L[i][k] * y[k];
    y[i] = s / L[i][i];
  }
  for (int i = 5; i >= 0; --i) {
    double s = y[i];
    for (int k = i + 1; k < 6; ++k) s -= L[k][i] * x[k];
    x[i] = s / L[i][i];
  }
  return true;
}

// Add a prior residual r (scalar) with Jacobian J (6) and information w.
inline void add_res(double H[6][6], double g[6], const double J[6], double r, double w) {
  for (int a = 0; a < 6; ++a) {
    g[a] += w * J[a] * r;
    for (int c = 0; c < 6; ++c) H[a][c] += w * J[a] * J[c];
  }
}

// The odometry stream (ODS1), queried causally: what a live system knows at a given time.
struct OdomStream {
  std::vector<double> t, x, y, th;  // th unwrapped
  std::vector<double> cov;           // per message, motion since the previous one (xx xy xt yy yt tt), may be empty
  bool empty() const { return t.size() < 2; }
  void set(const Data& d) {
    const size_t m = d.os_t.size();
    t = d.os_t, x.resize(m), y.resize(m), th.resize(m), cov = d.os_cov;
    for (size_t k = 0; k < m; ++k) {
      x[k] = d.os_p[3 * k], y[k] = d.os_p[3 * k + 1], th[k] = d.os_p[3 * k + 2];
      if (k) th[k] = th[k - 1] + wrap(th[k] - th[k - 1]);
    }
  }
  // a message as it arrives (topic input): the heading unwrapped as in set()
  void append(double ts, double px, double py, double pth, const double* c6) {
    const double u = th.empty() ? pth : th.back() + wrap(pth - th.back());
    t.push_back(ts), x.push_back(px), y.push_back(py), th.push_back(u);
    if (c6) cov.insert(cov.end(), c6, c6 + 6);
  }
  struct Q {
    Pose p;               // pose at tq
    double vx, vy, w;     // velocity there (world frame, rad/s)
    double G = 0, h = 0;  // the bracketing interval; time past the newest message (extrapolated)
    size_t k0 = 0, k1 = 0;  // messages used (bracket)
  };
  // the pose at tq from the messages stamped <= t_avail
  Q at(double tq, double t_avail, double extrap_max = 1e9) const {
    Q q;
    size_t hi = std::upper_bound(t.begin(), t.end(), t_avail) - t.begin();  // messages [0, hi) have arrived
    hi = std::max<size_t>(hi, 2);
    size_t k = std::upper_bound(t.begin(), t.begin() + hi, tq) - t.begin();
    size_t a, b;
    if (k == 0) a = 0, b = 1;
    else if (k >= hi) a = hi - 2, b = hi - 1;
    else a = k - 1, b = k;
    const double G = std::max(t[b] - t[a], 1e-6);
    q.vx = (x[b] - x[a]) / G, q.vy = (y[b] - y[a]) / G, q.w = (th[b] - th[a]) / G;
    q.G = G, q.k0 = a, q.k1 = b;
    // interpolation inside the bracket; outside it, constant velocity from the nearest pair
    const size_t r = (k >= hi) ? b : a;
    double s = tq - t[r];
    if (k >= hi) s = std::min(s, extrap_max);  // the mean: not past extrap_max beyond the newest message
    if (k >= hi) q.h = std::max(0.0, tq - t[b]);
    else if (k == 0) q.h = std::max(0.0, t[0] - tq);
    q.p = {x[r] + q.vx * s, y[r] + q.vy * s, wrap(th[r] + q.w * s)};
    return q;
  }
};

// The odometry increment from a to b and its covariance (body frame at a: along, sideways, heading) -> information
void odom_increment(const OdomStream& os, const OdomStream::Q& A, const OdomStream::Q& B, const Params& P, Pose& du,
                    double C[9]) {
  du = comp(inv(A.p), B.p);
  for (int k = 0; k < 9; ++k) C[k] = 0;
  // motion
  bool own = !os.cov.empty() && B.k1 > A.k0;
  if (own) {  // the messages' own covariances, summed over the messages spanned (rotated to the frame at a)
    for (size_t k = A.k0 + 1; k <= B.k1; ++k) {
      const double* m = &os.cov[6 * k];
      const double rel = wrap(os.th[k - 1] - A.p.t), c = std::cos(rel), sn = std::sin(rel);
      const double R[9] = {c, -sn, 0, sn, c, 0, 0, 0, 1};
      const double M[9] = {m[0], m[1], m[2], m[1], m[3], m[4], m[2], m[4], m[5]};
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
          double v = 0;
          for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b) v += R[3 * i + a] * M[3 * a + b] * R[3 * j + b];
          C[3 * i + j] += v;
        }
    }
  } else {
    const double slon = P.sig_lon_a + P.sig_lon_b * std::fabs(du.x), slat = P.sig_lat;
    const double srot = P.sig_rot_a + P.sig_rot_b * std::fabs(du.t);
    C[0] += slon * slon, C[4] += slat * slat, C[8] += srot * srot;
  }
  // timing, bracketing and extrapolation at each end (velocities into the frame at a)
  const double ca = std::cos(A.p.t), sa = std::sin(A.p.t);
  for (const OdomStream::Q* q : {&A, &B}) {
    const double v[3] = {ca * q->vx + sa * q->vy, -sa * q->vx + ca * q->vy, q->w};
    const double st2 = P.odom_sig_time * P.odom_sig_time;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) C[3 * i + j] += st2 * v[i] * v[j];
    const double bl = P.odom_acc_lin * q->G * q->G / 24, br = P.odom_acc_rot * q->G * q->G / 24;
    const double el = P.odom_acc_lin * q->h * q->h / 6, er = P.odom_acc_rot * q->h * q->h / 6;
    C[0] += bl * bl + el * el, C[4] += bl * bl + el * el, C[8] += br * br + er * er;
  }
}

#ifdef CT_WITH_FASTMQ
// Input from sensor topics (`fastmq:PREFIX`, sensor_topics.hpp; data_loader or a driver publishes them). The same Data
// is filled as the messages arrive: scan i is processed once scan i+1 is there (its stamp ends the sweep), and an
// odometry query at time t waits for the stream to pass t. The loader publishes in stamp order, so the front end then
// holds exactly the messages a file run uses at that point: the run is the same as the file run.
class TopicInput {
 public:
  explicit TopicInput(const std::string& prefix)
      : meta_(sensor_topics::topic(prefix, "meta"), opts()), scan_(sensor_topics::topic(prefix, "scan"), opts()),
        odom_(sensor_topics::topic(prefix, "odom"), opts()) {}
  // the META message: sizes, beam geometry, the first and last stamps; Data sized for every scan
  bool init(Data& d) {
    auto* b = new sensor_topics::MetaBlob{};
    bool got = false;
    for (int k = 0; k < 600 && !got; ++k) got = meta_.receive(*b, std::chrono::milliseconds(100)) && b->type == sensor_topics::META;
    if (got) {
      std::memcpy(&h_, b->data, sizeof h_);
      d.n = (int)h_.n_scans, d.N = (int)h_.beams, d.dt = h_.scan_period;
      d.ang.resize(d.N), d.beam_time.resize(d.N);
      std::memcpy(d.ang.data(), b->data + sizeof h_, 8 * (size_t)d.N);
      std::memcpy(d.beam_time.data(), b->data + sizeof h_ + 8 * (size_t)d.N, 8 * (size_t)d.N);
      d.t.assign(d.n, 0.0), d.scans.assign((size_t)d.n * d.N, 0.f), d.odom.assign(3 * (size_t)d.n, 0.0);
      d.t.front() = h_.t_first, d.t.back() = h_.t_last;
    }
    delete b;
    return got;
  }
  const sensor_topics::MetaHead& meta() const { return h_; }
  int received() const { return got_; }
  bool scans_ended() const { return scan_end_; }
  // block until scan k has arrived (true) or the scans ended before it (false); the odometry is drained meanwhile
  bool need(Data& d, int k, OdomStream* os) {
    while (got_ <= k && !scan_end_) {
      if (!pump_scan(d) && !(os && pump_odom(*os))) std::this_thread::sleep_for(std::chrono::microseconds(50));
    }
    return got_ > k;
  }
  // block until the odometry stream has a message stamped after t (or has ended): every message up to t is then held
  void odom_until(Data& d, OdomStream& os, double t) {
    while (!odom_end_ && (os.t.size() < 2 || os.t.back() <= t)) {
      if (!pump_odom(os) && !pump_scan(d)) std::this_thread::sleep_for(std::chrono::microseconds(50));
    }
  }
  // the stream's implausible pairs so far (the load-time check of a file run, made as messages arrive)
  long pairs() const { return pairs_; }
  long bad() const { return bad_; }

 private:
  static fastmq::NodeOptions opts() {
    fastmq::NodeOptions o;
    o.policy = fastmq::WaitPolicy::Hybrid;
    o.connect_timeout = std::chrono::milliseconds(60000);
    return o;
  }
  bool pump_scan(Data& d) {
    if (scan_end_ || !scan_.try_receive(sb_)) return false;
    if (sb_.type == sensor_topics::END) { scan_end_ = true; return true; }
    sensor_topics::ScanHead hd;
    std::memcpy(&hd, sb_.data, sizeof hd);
    const int i = hd.index;
    if (i < 0 || i >= d.n || (int)hd.beams != d.N) return true;
    d.t[i] = hd.stamp;
    std::memcpy(&d.odom[3 * (size_t)i], hd.odom, sizeof hd.odom);
    std::memcpy(&d.scans[(size_t)i * d.N], sb_.data + sizeof hd, 4 * (size_t)d.N);
    got_ = std::max(got_, i + 1);
    return true;
  }
  bool pump_odom(OdomStream& os) {
    if (odom_end_ || !odom_.try_receive(ob_)) return false;
    if (ob_.type == sensor_topics::END) { odom_end_ = true; return true; }
    sensor_topics::OdomMsg m;
    std::memcpy(&m, ob_.data, sizeof m);
    if (!os.t.empty()) {
      const double dt = m.stamp - os.t.back();
      const double ds = std::hypot(m.x - os.x.back(), m.y - os.y.back());
      const double dth = std::fabs(wrap(m.th - os.th.back()));
      if (!(ds < 1e-4 && dth < 1e-4)) bad_ += (dt <= 0 || ds > vmax_ * dt + 0.01 || dth > wmax_ * dt + 0.01);
      ++pairs_;
    }
    os.append(m.stamp, m.x, m.y, m.th, m.has_cov ? m.cov : nullptr);
    return true;
  }
 public:
  void set_plausible(double vmax, double wmax) { vmax_ = vmax, wmax_ = wmax; }

 private:
  fastmq::InlineSubscriber<sensor_topics::MetaBlob, sensor_topics::kMetaCap> meta_;
  fastmq::InlineSubscriber<sensor_topics::ScanBlob, sensor_topics::kScanCap> scan_;
  fastmq::InlineSubscriber<sensor_topics::OdomBlob, sensor_topics::kOdomCap> odom_;
  sensor_topics::MetaHead h_{};
  sensor_topics::ScanBlob sb_{};
  sensor_topics::OdomBlob ob_{};
  int got_ = 0;
  bool scan_end_ = false, odom_end_ = false;
  long pairs_ = 0, bad_ = 0;
  double vmax_ = 2.0, wmax_ = 4.0;
};
#endif

bool inv3(const double C[9], double W[9]) {
  const double a = C[0], b = C[1], c = C[2], d = C[3], e = C[4], f = C[5], g = C[6], h = C[7], i = C[8];
  const double A = e * i - f * h, B = -(d * i - f * g), Cc = d * h - e * g;
  const double det = a * A + b * B + c * Cc;
  if (!(std::fabs(det) > 1e-300)) return false;
  W[0] = A / det, W[1] = -(b * i - c * h) / det, W[2] = (b * f - c * e) / det;
  W[3] = B / det, W[4] = (a * i - c * g) / det, W[5] = -(a * f - c * d) / det;
  W[6] = Cc / det, W[7] = -(a * h - b * g) / det, W[8] = (a * e - b * d) / det;
  return true;
}

}  // namespace

struct RegOut {
  Pose b, e;
  double kappa = 0.1, chi2 = 0, eig_min = 0, eig_max = 0, tratio = 1, boost = 0;
  double inl = 0;       // share of the scan's points within 3 cm of the map, last iteration (seed comparison)
  double tratio_n = 1;  // the same ratio from the matched lines' normals only (no GICP regularisation; diagnosis)
  double H[3][3] = {};  // scan information (whole-scan pose), last iteration
  int ncorr = 0, it = 0;
};

// eigenvalues of a symmetric 3x3 (cyclic Jacobi)
void eig3(double A[3][3], double ev[3]) {
  double a[3][3];
  std::memcpy(a, A, sizeof(a));
  for (int sweep = 0; sweep < 30; ++sweep) {
    double off = std::fabs(a[0][1]) + std::fabs(a[0][2]) + std::fabs(a[1][2]);
    if (off < 1e-15) break;
    for (int p = 0; p < 2; ++p)
      for (int q = p + 1; q < 3; ++q) {
        if (std::fabs(a[p][q]) < 1e-18) continue;
        const double th = 0.5 * std::atan2(2 * a[p][q], a[q][q] - a[p][p]);
        const double c = std::cos(th), s = std::sin(th);
        for (int k = 0; k < 3; ++k) {
          const double akp = a[k][p], akq = a[k][q];
          a[k][p] = c * akp - s * akq;
          a[k][q] = s * akp + c * akq;
        }
        for (int k = 0; k < 3; ++k) {
          const double apk = a[p][k], aqk = a[q][k];
          a[p][k] = c * apk - s * aqk;
          a[q][k] = s * apk + c * aqk;
        }
      }
  }
  ev[0] = a[0][0]; ev[1] = a[1][1]; ev[2] = a[2][2];
  std::sort(ev, ev + 3);
}

// Heading search: the scan rotated about b by each candidate offset, scored by its points' closeness to the map's
// lines (Gaussian, 5 cm); returns the best offset (rad) and the scores at it and at 0
double heading_search(VoxelMap& map, const float* r, const std::vector<double>& ang, int N, const Params& P, const Pose& b,
                      double half, double& s_best, double& s_zero) {
  const int K = (int)std::ceil(half / (P.rs_step * M_PI / 180));
  double best = 0;
  s_best = -1, s_zero = 0;
  for (int k = -K; k <= K; ++k) {
    const double dl = k * P.rs_step * M_PI / 180;
    double sc = 0;
    for (int j = 0; j < N; j += 2) {
      const double rj = r[j];
      if (!std::isfinite(rj) || rj < P.rmin || rj > P.rmax) continue;
      const double th = b.t + dl + ang[j];
      const double X = b.x + rj * std::cos(th), Y = b.y + rj * std::sin(th);
      const Line& L = map.line(X, Y);
      if (!L.ok) continue;
      const double res = L.nx * (X - L.mx) + L.ny * (Y - L.my);
      sc += std::exp(-0.5 * res * res / 0.0025);
    }
    if (k == 0) s_zero = sc;
    if (sc > s_best + 1e-9 || (std::fabs(sc - s_best) < 1e-9 && std::fabs(dl) < std::fabs(best))) s_best = sc, best = dl;
  }
  return best;
}

// One scan: Gauss-Newton on (b, e) against the map, priors b = anchor and inv(b) e = du.
// frac[j]: time of beam j as a fraction of the interval from this scan's stamp to the next one (b -> e)
RegOut register_scan(VoxelMap& map, const float* r, const std::vector<double>& ang, const std::vector<double>& frac,
                     int N, const Params& P,
                     const Pose& anchor, const Pose& du, Pose b, Pose e, std::vector<double>& absr, int mode,
                     double dts = 0, bool weak_odom = false, const double* odom_info = nullptr) {
  RegOut o;
  double kappa = 0.1, gate = P.gate0;
  int ncorr = 0, it = 0;
  double Hm[3][3] = {};
  double tratio = 1;  // translation information ratio of the scan (min / max eigenvalue), last iteration
  double N11 = 0, N12 = 0, N22 = 0;  // sum of n n^T over the matched line blocks (geometry only)
  struct Corr {
    double Jx[6], Jy[6];  // rows: dX, dY of the projected point w.r.t. (b, e)
    double px[3], py[3];  // the same w.r.t. a single scan pose (degeneracy / information analysis)
    double o11, o12, o22;  // weighted metric (robust weight x Omega); line: w n n^T, GICP: w (C + k2 I)^-1
    double rx, ry;
  };
  std::vector<Corr> corr;
  corr.reserve(N);
  for (it = 0; it < P.iters; ++it) {
    double H[6][6] = {}, g[6] = {};
    std::memset(Hm, 0, sizeof(Hm));
    absr.clear();
    corr.clear();
    ncorr = 0;
    N11 = N12 = N22 = 0;
    const double det = wrap(e.t - b.t);
    const double k2 = kappa * kappa;
    for (int j = 0; j < N; j += P.stride) {
      const double rj = r[j];
      if (!std::isfinite(rj) || rj < P.rmin || rj > P.rmax) continue;
      const double sj = P.deskew ? frac[j] : 0.0;
      const double px = b.x + sj * (e.x - b.x), py = b.y + sj * (e.y - b.y);
      const double th = b.t + sj * det + ang[j];
      const double c = std::cos(th), s = std::sin(th);
      const double X = px + rj * c, Y = py + rj * s;
      const Line& L = map.line(X, Y);
      Corr q{{1 - sj, 0, (1 - sj) * (-rj * s), sj, 0, sj * (-rj * s)},
             {0, 1 - sj, (1 - sj) * (rj * c), 0, sj, sj * (rj * c)},
             {1, 0, -rj * s},
             {0, 1, rj * c},
             0, 0, 0, X - L.mx, Y - L.my};
      if (mode == 1 || (mode == 2 && !L.ok)) {
        // GICP / NDT-style residual: the block's covariance, regularised by the robust scale, as the metric.
        // A line block behaves as point-to-line; a corner or door jamb constrains both directions.
        if (!L.cov) continue;
        const double a11 = L.cxx + k2, a12 = L.cxy, a22 = L.cyy + k2, det2 = a11 * a22 - a12 * a12;
        if (det2 <= 0) continue;
        const double o11 = a22 / det2, o12 = -a12 / det2, o22 = a11 / det2;  // Omega = (C + k2 I)^-1
        const double d2 = q.rx * (o11 * q.rx + o12 * q.ry) + q.ry * (o12 * q.rx + o22 * q.ry);
        if (d2 > 25.0) continue;
        absr.push_back(std::sqrt(d2) * kappa);
        const double w = 1.0 / ((1.0 + d2 / 9.0) * (1.0 + d2 / 9.0));  // Geman-McClure on the Mahalanobis distance
        q.o11 = w * o11, q.o12 = w * o12, q.o22 = w * o22;
      } else {
        if (!L.ok) continue;
        const double res = L.nx * q.rx + L.ny * q.ry;
        if (std::fabs(res) > gate) continue;
        absr.push_back(std::fabs(res));
        const double qq = k2 + res * res;
        const double m = P.soft > 0 ? k2 / (k2 + P.soft * L.excess) : 1.0;  // line quality
        const double w = m * k2 / (qq * qq);
        q.o11 = w * L.nx * L.nx, q.o12 = w * L.nx * L.ny, q.o22 = w * L.ny * L.ny;
      }
      if (L.ok && std::fabs(L.nx * q.rx + L.ny * q.ry) < std::max(gate, 0.05)) N11 += L.nx * L.nx, N12 += L.nx * L.ny, N22 += L.ny * L.ny;
      corr.push_back(q);
      ++ncorr;
    }
    if (ncorr < 50) { ncorr = 0; break; }
    // information of the scan (translation block = sum of the metrics), its weak direction v
    double T11 = 0, T12 = 0, T22 = 0;
    for (const Corr& q : corr) T11 += q.o11, T12 += q.o12, T22 += q.o22;
    const double dsc0 = std::sqrt(std::max(0.25 * (T11 - T22) * (T11 - T22) + T12 * T12, 0.0));
    const double lmax = 0.5 * (T11 + T22) + dsc0, lmin = 0.5 * (T11 + T22) - dsc0;
    double vx = T12, vy = lmin - T11;
    if (std::hypot(vx, vy) < 1e-12) vx = lmin - T22, vy = T12;
    {
      const double vn = std::hypot(vx, vy);
      if (vn > 1e-12) vx /= vn, vy /= vn; else vx = 1, vy = 0;
    }
    // information-weighted points: boost the matches whose information lies along the weak direction (door jambs,
    // corridor ends, corners in a corridor) so they are not outvoted by the many wall points
    double beta = 0;
    if (P.info_boost > 0 && lmin > 0) beta = std::min(P.boost_max, std::max(0.0, P.info_boost * lmax / lmin - 1.0));
    for (const Corr& q : corr) {
      double m = 1.0;
      if (beta > 0) {
        const double tr = q.o11 + q.o22;
        const double along = vx * (q.o11 * vx + q.o12 * vy) + vy * (q.o12 * vx + q.o22 * vy);
        m = 1.0 + beta * (tr > 0 ? along / tr : 0.0);
      }
      const double o11 = m * q.o11, o12 = m * q.o12, o22 = m * q.o22;
      for (int a = 0; a < 6; ++a) {
        const double ox = o11 * q.Jx[a] + o12 * q.Jy[a], oy = o12 * q.Jx[a] + o22 * q.Jy[a];  // (Omega J)_a
        g[a] += ox * q.rx + oy * q.ry;
        for (int b2 = 0; b2 < 6; ++b2) H[a][b2] += ox * q.Jx[b2] + oy * q.Jy[b2];
      }
      // degeneracy analysis on the unboosted information
      for (int a = 0; a < 3; ++a) {
        const double ox = q.o11 * q.px[a] + q.o12 * q.py[a], oy = q.o12 * q.px[a] + q.o22 * q.py[a];
        for (int c2 = 0; c2 < 3; ++c2) Hm[a][c2] += ox * q.px[c2] + oy * q.py[c2];
      }
    }
    o.boost = beta;
    {
      const double a = Hm[0][0], c = Hm[1][1], bb = Hm[0][1];
      const double tr = a + c, dsc = std::sqrt(std::max(0.25 * (a - c) * (a - c) + bb * bb, 0.0));
      tratio = (0.5 * tr - dsc) / std::max(0.5 * tr + dsc, 1e-12);
    }
    if (P.degen_remap > 0 && tratio < P.degen_remap) {
      // weak direction v of the scan's translation information; remove the scan's information along v for both
      // the begin and the end translation (H <- Q H Q, g <- Q g with Q = I - v v^T on each translation block)
      const double a = Hm[0][0], c = Hm[1][1], bb = Hm[0][1];
      const double l0 = 0.5 * (a + c) - std::sqrt(0.25 * (a - c) * (a - c) + bb * bb);
      double vx = bb, vy = l0 - a;
      if (std::hypot(vx, vy) < 1e-12) { vx = l0 - c; vy = bb; }
      const double vn = std::hypot(vx, vy);
      if (vn > 1e-12) {
        vx /= vn; vy /= vn;
        double Q[6][6] = {};
        for (int k = 0; k < 6; ++k) Q[k][k] = 1;
        for (int o : {0, 3}) {
          Q[o][o] -= vx * vx; Q[o][o + 1] -= vx * vy;
          Q[o + 1][o] -= vy * vx; Q[o + 1][o + 1] -= vy * vy;
        }
        double QH[6][6] = {}, H2[6][6] = {}, g2[6] = {};
        for (int r = 0; r < 6; ++r)
          for (int cc = 0; cc < 6; ++cc)
            for (int k = 0; k < 6; ++k) QH[r][cc] += Q[r][k] * H[k][cc];
        for (int r = 0; r < 6; ++r)
          for (int cc = 0; cc < 6; ++cc)
            for (int k = 0; k < 6; ++k) H2[r][cc] += QH[r][k] * Q[k][cc];
        for (int r = 0; r < 6; ++r)
          for (int k = 0; k < 6; ++k) g2[r] += Q[r][k] * g[k];
        std::memcpy(H, H2, sizeof(H2));
        std::memcpy(g, g2, sizeof(g2));
      }
    }
    const bool robust = P.robust_prior > 0 && tratio >= P.degen_ratio;
    double chi2 = 0;
    {
      const double Jx[6] = {1, 0, 0, 0, 0, 0}, Jy[6] = {0, 1, 0, 0, 0, 0}, Jt[6] = {0, 0, 1, 0, 0, 0};
      const double wt = 1 / (P.sig_cont_t * P.sig_cont_t), wr = 1 / (P.sig_cont_r * P.sig_cont_r);
      const double rx = b.x - anchor.x, ry = b.y - anchor.y, rt = wrap(b.t - anchor.t);
      const double c2 = wt * (rx * rx + ry * ry) + wr * rt * rt;
      const double sc = robust ? std::min(1.0, 2 * P.robust_prior / (P.robust_prior + c2)) : 1.0;
      add_res(H, g, Jx, rx, sc * sc * wt);
      add_res(H, g, Jy, ry, sc * sc * wt);
      add_res(H, g, Jt, rt, sc * sc * wr);
      chi2 += c2;
    }
    {
      const double cb = std::cos(b.t), sb = std::sin(b.t);
      const double Dx = e.x - b.x, Dy = e.y - b.y;
      const double lx = cb * Dx + sb * Dy, ly = -sb * Dx + cb * Dy;
      const bool trust = P.odom_prior && !weak_odom;
      const double slon = trust ? P.sig_lon_a + P.sig_lon_b * std::fabs(du.x) : 0.05;
      const double slat = trust ? P.sig_lat : 0.05;
      double srot = trust ? P.sig_rot_a + P.sig_rot_b * std::fabs(du.t) : 0.05;
      if (P.odom_prior && P.odom_tau > 0 && dts > 0) srot = std::hypot(srot, P.odom_tau * std::fabs(du.t) / dts);
      const double J1[6] = {-cb, -sb, ly, cb, sb, 0};
      const double J2[6] = {sb, -cb, -lx, -sb, cb, 0};
      const double J3[6] = {0, 0, -1, 0, 0, 1};
      const double r1 = lx - du.x, r2 = ly - du.y, r3 = wrap(e.t - b.t - du.t);
      if (odom_info) {  // the increment's full covariance (odometry stream): H += J^T W J, g += J^T W r
        const double* W = odom_info;
        const double rr[3] = {r1, r2, r3};
        const double* JJ[3] = {J1, J2, J3};
        double c2 = 0;
        for (int a = 0; a < 3; ++a)
          for (int c = 0; c < 3; ++c) c2 += rr[a] * W[3 * a + c] * rr[c];
        const double sc = robust ? std::min(1.0, 2 * P.robust_prior / (P.robust_prior + c2)) : 1.0;
        for (int a = 0; a < 3; ++a)
          for (int c = 0; c < 3; ++c) {
            const double w = sc * sc * W[3 * a + c];
            if (w == 0) continue;
            for (int u = 0; u < 6; ++u) {
              g[u] += JJ[a][u] * w * rr[c];
              for (int v = 0; v < 6; ++v) H[u][v] += JJ[a][u] * w * JJ[c][v];
            }
          }
        chi2 += c2;
      } else {
        const double c2 = r1 * r1 / (slon * slon) + r2 * r2 / (slat * slat) + r3 * r3 / (srot * srot);
        const double sc = robust ? std::min(1.0, 2 * P.robust_prior / (P.robust_prior + c2)) : 1.0;
        add_res(H, g, J1, r1, sc * sc / (slon * slon));
        add_res(H, g, J2, r2, sc * sc / (slat * slat));
        add_res(H, g, J3, r3, sc * sc / (srot * srot));
        chi2 += c2;
      }
    }
    o.chi2 = chi2;
    double st[6];
    for (double& v : g) v = -v;
    if (!solve6(H, g, st)) { ncorr = 0; break; }
    if (P.max_step_t > 0) {  // trust region: shrink the whole step
      double f = 1;
      for (int k : {0, 1, 3, 4}) f = std::min(f, P.max_step_t / std::max(std::fabs(st[k]), 1e-12));
      for (int k : {2, 5}) f = std::min(f, P.max_step_r / std::max(std::fabs(st[k]), 1e-12));
      for (double& v : st) v *= f;
    }
    b = {b.x + st[0], b.y + st[1], wrap(b.t + st[2])};
    e = {e.x + st[3], e.y + st[4], wrap(e.t + st[5])};
    o.inl = 0;
    for (double v : absr) o.inl += (v < 0.03);
    o.inl /= std::max(N, 1);
    std::nth_element(absr.begin(), absr.begin() + absr.size() / 2, absr.end());
    kappa = std::max(1.4826 * absr[absr.size() / 2], P.kappa_min);
    gate = std::max(5 * kappa, 0.05);
    double mx = 0;
    for (double v : st) mx = std::max(mx, std::fabs(v));
    if (mx < P.tol) { ++it; break; }
  }
  double ev[3];
  eig3(Hm, ev);
  o.b = b; o.e = e; o.kappa = kappa; o.ncorr = ncorr; o.it = it;
  o.eig_min = ev[0]; o.eig_max = ev[2]; o.tratio = tratio;
  {
    const double tr = N11 + N22, dsc = std::sqrt(std::max(0.25 * (N11 - N22) * (N11 - N22) + N12 * N12, 0.0));
    o.tratio_n = (0.5 * tr - dsc) / std::max(0.5 * tr + dsc, 1e-12);
  }
  std::memcpy(o.H, Hm, sizeof(Hm));
  return o;
}

namespace {
// The event stream's writer (--events): one thread formats and writes every event line, in the order queued, so the
// tracking thread never waits for the viewer's output. A job is a line, or a function that formats one from copies
// taken when it was queued. A keyed job (a submap, the pose list) replaces the same key's job still waiting, in its
// place: a burst of re-sends costs one write.
class EvWriter {
 public:
  using Fn = std::function<std::string()>;
  explicit EvWriter(FILE* f) : f_(f) { if (f_) th_ = std::thread([this] { run(); }); }
  ~EvWriter() { close(); }
  bool on() const { return f_ != nullptr; }
  void line(std::string s) { push(-1, [s = std::move(s)] { return s; }); }
  void printf(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
    va_list ap, ap2;
    va_start(ap, fmt);
    va_copy(ap2, ap);
    const int n = std::vsnprintf(nullptr, 0, fmt, ap);
    va_end(ap);
    std::string s(n > 0 ? (size_t)n : 0, '\0');
    if (n > 0) std::vsnprintf(s.data(), (size_t)n + 1, fmt, ap2);
    va_end(ap2);
    line(std::move(s));
  }
  // key >= 0: replaces the job with the same key still waiting (keeps its place in the order)
  void push(long key, Fn fn) {
    if (!f_) return;
    std::lock_guard<std::mutex> lk(mu_);
    if (key >= 0) {
      auto it = pending_.find(key);
      if (it != pending_.end()) { it->second->fn = std::move(fn); ++coalesced_; return; }
    }
    q_.push_back({key, std::move(fn)});
    if (key >= 0) pending_[key] = std::prev(q_.end());
    max_q_ = std::max(max_q_, q_.size());
    cv_.notify_one();
  }
  void close() {
    if (!th_.joinable()) return;
    { std::lock_guard<std::mutex> lk(mu_); stop_ = true; cv_.notify_one(); }
    th_.join();
    std::fflush(f_);
  }
  size_t max_queue() const { return max_q_; }
  long coalesced() const { return coalesced_; }
  double busy_s() const { return busy_s_; }

 private:
  struct Job { long key; Fn fn; };
  void run() {
    std::unique_lock<std::mutex> lk(mu_);
    for (;;) {
      cv_.wait(lk, [this] { return stop_ || !q_.empty(); });
      if (q_.empty() && stop_) return;
      std::list<Job> batch;
      batch.splice(batch.end(), q_);
      pending_.clear();
      lk.unlock();
      const auto t0 = std::chrono::steady_clock::now();
      for (Job& j : batch) {
        const std::string s = j.fn();
        std::fputs(s.c_str(), f_);
      }
      std::fflush(f_);
      busy_s_ += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      lk.lock();
    }
  }
  FILE* f_;
  std::thread th_;
  std::mutex mu_;
  std::condition_variable cv_;
  std::list<Job> q_;
  std::unordered_map<long, std::list<Job>::iterator> pending_;
  bool stop_ = false;
  size_t max_q_ = 0;
  long coalesced_ = 0;
  double busy_s_ = 0;  // written by the writer thread only; read after close()
};

#include "ct_backend.hpp"
#include "ct_kfmap.hpp"
#include "ct_lifelong.hpp"
}  // namespace

namespace {  // the matchers live with the rest of the front end (their headers are included above)
#include "matchers.hpp"
}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr,
                 "usage: %s in.bin out.tum [--vox v] [--nb k] [--nmax n] [--planar r] [--no-deskew] [--no-odom]\n"
                 "  [--stride s] [--sig-lat s] [--adaptive] [--planar-a a] [--noise-scale k] [--median 0|1|2]\n"
                 "  [--soft a] [--tol t] [--max-step m rad] [--chi2-max c] [--perturb K] [--diag file] [--rescue k] [--rescue-seeds deg n]\n",
                 argv[0]);
    return 2;
  }
  Params P;
  for (int a = 3; a < argc; ++a) {
    const std::string s = argv[a];
    auto nxt = [&]() { return std::atof(argv[++a]); };
    if (s == "--vox") P.vox = nxt();
    else if (s == "--nb") P.nb = static_cast<int>(nxt());
    else if (s == "--nmax") P.nmax = static_cast<int>(nxt());
    else if (s == "--planar") P.planar = nxt();
    else if (s == "--stride") P.stride = static_cast<int>(nxt());
    else if (s == "--sig-lat") P.sig_lat = nxt();
    else if (s == "--no-deskew") P.deskew = false;
    else if (s == "--no-odom") P.odom_prior = false;
    else if (s == "--adaptive") P.adaptive = true;
    else if (s == "--planar-a") P.planar_a = nxt();
    else if (s == "--noise-scale") P.noise_scale = nxt();
    else if (s == "--median") P.median = static_cast<int>(nxt());
    else if (s == "--shadow-filter") P.shadow_deg = nxt();
    else if (s == "--graze-min") P.graze_min = nxt();
    else if (s == "--soft") P.soft = nxt();
    else if (s == "--tol") P.tol = nxt();
    else if (s == "--max-step") { P.max_step_t = nxt(); P.max_step_r = nxt(); }
    else if (s == "--chi2-max") P.chi2_max = nxt();
    else if (s == "--robust-prior") P.robust_prior = nxt();
    else if (s == "--odom-check") P.odom_check = nxt();
    else if (s == "--odom-seed") P.odom_seed = nxt();
    else if (s == "--odom-seed-log") P.verbose_seed = true;
    else if (s == "--odom-seed-deg") P.odom_seed_deg = nxt();
    else if (s == "--matcher") P.matcher = argv[++a];
    else if (s == "--csm-win") P.csm_win = nxt();
    else if (s == "--csm-deg") P.csm_deg = nxt();
    else if (s == "--csm-step") P.csm_step = nxt();
    else if (s == "--csm-gain") P.csm_gain = nxt();
    else if (s == "--rescue") P.rescue = nxt();
    else if (s == "--odom-tau") P.odom_tau = nxt();
    else if (s == "--no-odom-stream") P.odom_stream = false;
    else if (s == "--odom-wait") P.odom_wait = nxt();
    else if (s == "--odom-offset") P.odom_offset = nxt();
    else if (s == "--no-odom-sync") P.odom_sync = false;
    else if (s == "--odom-sig-time") P.odom_sig_time = nxt();
    else if (s == "--odom-accel") { P.odom_acc_lin = nxt(); P.odom_acc_rot = nxt(); }
    else if (s == "--odom-extrap-max") P.odom_extrap_max = nxt();
    else if (s == "--odom-plausible") { P.odom_vmax = nxt(); P.odom_wmax = nxt(); P.odom_bad_max = nxt(); }
    else if (s == "--odom-stall") P.odom_stall = static_cast<int>(nxt());
    else if (s == "--odom-stall-xy") P.odom_stall_xy = static_cast<int>(nxt());
    else if (s == "--realtime") P.realtime = nxt();
    else if (s == "--realtime-all") P.realtime_mode = 1;
    else if (s == "--realtime-mode") {
      const std::string m = argv[++a];
      P.realtime_mode = m == "latest" ? 0 : m == "queue" ? 1 : m == "step" ? 2 : -1;
      if (P.realtime_mode < 0) { std::fprintf(stderr, "--realtime-mode latest|queue|step\n"); return 1; }
    }
    else if (s == "--segments") {
      const std::string v = argv[++a];
      size_t q = 0;
      while (q < v.size()) {
        const size_t c = v.find(',', q), e2 = c == std::string::npos ? v.size() : c, m = v.find(':', q);
        if (m == std::string::npos || m > e2) { std::fprintf(stderr, "--segments a:b,c:d\n"); return 1; }
        P.segments.push_back({std::atoi(v.substr(q, m - q).c_str()), std::atoi(v.substr(m + 1, e2 - m - 1).c_str())});
        q = e2 + 1;
      }
    }
    else if (s == "--seg-init") P.seg_init = argv[++a];
    else if (s == "--rot-search") P.rot_search = nxt();
    else if (s == "--rot-search-grid") { P.rs_step = nxt(); P.rs_max = nxt(); }
    else if (s == "--rescue-seeds") { P.rescue_deg = nxt(); P.rescue_n = static_cast<int>(nxt()); }
    else if (s == "--degen-remap") P.degen_remap = nxt();
    else if (s == "--degen-ratio") P.degen_ratio = nxt();
    else if (s == "--sig-cont") { P.sig_cont_t = nxt(); P.sig_cont_r = nxt(); }
    else if (s == "--perturb") P.perturb = static_cast<int>(nxt());
    else if (s == "--diag") P.diag = argv[++a];
    else if (s == "--loop") P.loop = true;
    else if (s == "--kfmap") P.kfmap = true;
    else if (s == "--kf-win") P.kf_win = static_cast<int>(nxt());
    else if (s == "--kf-dist") { P.kf_dist = nxt(); P.kf_time = nxt(); }
    else if (s == "--render-submaps") P.render_submaps = static_cast<int>(nxt());
    else if (s == "--kf-unc") P.kf_unc = nxt();
    else if (s == "--kf-graph") P.kf_graph = true;
    else if (s == "--async") P.async = true;
    else if (s == "--decouple") {}  // the only back end now (docs/decoupled_backend.md): accepted for old command lines
    else if (s == "--async-delay") {  // retired: --async gives the synchronous result without waiting
      nxt();
      P.async = true;
      std::fprintf(stderr, "--async-delay is retired: running --async (the same result as synchronous, never waits)\n");
    }
    else if (s == "--no-omp") P.omp = false;
    else if (s == "--map-opt") P.map_opt = static_cast<int>(nxt());
    else if (s == "--map-opt-info") P.map_opt_info = nxt();
    else if (s == "--slam") {  // full SLAM preset: keyframe map, uncertainty-weighted rendering, submap pose graph
      P.kfmap = true; P.kf_win = 1; P.kf_dist = 0.1; P.kf_time = 0.25; P.render_submaps = 4; P.kf_unc = 0.05;
      P.kf_graph = true;
    }
    else if (s == "--oracle-gt") P.oracle_gt = argv[++a];
    else if (s == "--oracle-out") P.oracle_out = argv[++a];
    else if (s == "--dump-graph") P.dump_graph = argv[++a];
    else if (s == "--timing") P.timing = argv[++a];
    else if (s == "--loc-map") P.loc_map = argv[++a];
    else if (s == "--loc-init") { P.loc_init[0] = nxt(); P.loc_init[1] = nxt(); P.loc_init[2] = nxt(); }
    else if (s == "--cov-out") P.cov_out = argv[++a];
    else if (s == "--loc-map-cov") P.loc_map_cov = argv[++a];
    else if (s == "--lifelong") P.lifelong = argv[++a];
    else if (s == "--ll-cov") P.ll_cov = argv[++a];
    else if (s == "--ll-k") P.ll_k = nxt();
    else if (s == "--gicp") P.gicp = static_cast<int>(nxt());
    else if (s == "--gicp-noise") P.gicp_noise = nxt();
    else if (s == "--info-boost") P.info_boost = nxt();
    else if (s == "--map-weight") P.map_weight = nxt();
    else if (s == "--odom-calib") P.odom_calib = true;
    else if (s == "--lc-sigma") { P.lc_sig_t = nxt(); P.lc_sig_r = nxt(); }
    else if (s == "--lc-info") { const std::string v = argv[++a]; P.lc_info = v == "hessian" ? 1 : 0; }
    else if (s == "--lc-info-scale") P.lc_info_scale = nxt();
    else if (s == "--lc-info-floor") { P.lc_floor[0] = nxt(); P.lc_floor[1] = nxt(); }
    else if (s == "--lc-radius") P.lc_radius = nxt();
    else if (s == "--lc-window") { P.lc_win_t = nxt(); P.lc_win_r = nxt(); }
    else if (s == "--lc-adaptive") P.lc_adapt = P.lc_overlap = P.lc_places = true;
    else if (s == "--lc-adapt") P.lc_adapt = nxt() != 0;
    else if (s == "--lc-overlap") P.lc_overlap = nxt() != 0;
    else if (s == "--lc-places") P.lc_places = nxt() != 0;
    else if (s == "--lc-unc") { P.lc_unc[0] = nxt(); P.lc_unc[1] = nxt(); P.lc_unc[2] = nxt(); }
    else if (s == "--lc-max") { P.lc_max[0] = nxt(); P.lc_max[1] = nxt(); P.lc_max[2] = nxt(); }
    else if (s == "--lc-degenerate") P.lc_keep_degen = true;
    else if (s == "--lc-free-side") P.lc_free_side = true;
    else if (s == "--lc-bnb") P.lc_bnb = true;
    else if (s == "--lc-detectors") {  // radius,overlap,place,sc
      const std::string v = std::string(",") + argv[++a] + ",";
      auto has = [&](const char* k) { return v.find(std::string(",") + k + ",") != std::string::npos; };
      P.lc_radius_src = has("radius"), P.lc_overlap = has("overlap"), P.lc_places = has("place"), P.lc_sc = has("sc");
    }
    else if (s == "--solver") {
      const std::string v = argv[++a];
      P.solver = v == "gn-pcg" ? 0 : v == "lm-pcg" ? 1 : v == "ceres" ? 2 : -1;
#ifndef CT_WITH_CERES
      if (P.solver == 2) P.solver = -2;
#endif
      if (P.solver < 0) {
        std::fprintf(stderr, P.solver == -2 ? "--solver ceres: build with -DWITH_CERES=ON\n" : "--solver: gn-pcg, lm-pcg or ceres\n");
        return 2;
      }
    }
    else if (s == "--lc-pair-info") P.kp_set.push_back({"lc_pair_info", 1.0});
    else if (s == "--free-space") P.kp_set.push_back({"free_space", 1.0});
    else if (s == "--events") P.events = argv[++a];
    else if (s == "--control") P.control = argv[++a];
    else if (s == "--kp") {
      const std::string kv = argv[++a];
      const size_t eq = kv.find('=');
      if (eq == std::string::npos) { std::fprintf(stderr, "--kp name=value, not %s\n", kv.c_str()); return 1; }
      P.kp_set.push_back({kv.substr(0, eq), std::atof(kv.c_str() + eq + 1)});
    }
    else if (s == "--lc-degen-scale") P.lc_degen_scale = nxt();
    else if (s == "--global-clouds") P.global_clouds = true;
    else if (s == "--boost-max") P.boost_max = nxt();
    else if (s == "--rmax") { P.rmax = nxt(); P.crop = std::max(P.crop, P.rmax + 5.0); }
    else { std::fprintf(stderr, "unknown option %s\n", s.c_str()); return 2; }
  }
  Data d;
  // the input: a file, or sensor topics (`fastmq:PREFIX`: data_loader or a driver publishes them; filled as they come)
  bool from_topics = false;
#ifdef CT_WITH_FASTMQ
  std::unique_ptr<TopicInput> topics;
  if (std::strncmp(argv[1], "fastmq:", 7) == 0) {
    from_topics = true;
    try {
      topics = std::make_unique<TopicInput>(argv[1] + 7);
    } catch (const std::exception& ex) {
      std::fprintf(stderr, "cannot connect to %s: %s\n", argv[1], ex.what());
      return 1;
    }
    topics->set_plausible(P.odom_vmax, P.odom_wmax);
    if (!topics->init(d)) { std::fprintf(stderr, "no meta message on %s\n", argv[1]); return 1; }
    P.realtime = 0;  // the publisher paces the input
  }
#endif
  if (!from_topics && !load(argv[1], d)) { std::fprintf(stderr, "cannot read %s\n", argv[1]); return 1; }
  const int n = d.n, N = d.N;
  // the odometry stream (ODS1): per-scan odometry built causally at run time, with a covariance per increment
  OdomStream ostream;
  double os_bad_frac = 0;  // the stream's implausible message pairs (stamps that cannot be when the poses were taken)
  if (P.odom_stream && P.odom_prior && d.os_t.size() >= 2) {
    ostream.set(d);
    size_t bad = 0;
    for (size_t k = 1; k < ostream.t.size(); ++k) {
      const double dt = ostream.t[k] - ostream.t[k - 1];
      const double ds = std::hypot(ostream.x[k] - ostream.x[k - 1], ostream.y[k] - ostream.y[k - 1]);
      const double dth = std::fabs(ostream.th[k] - ostream.th[k - 1]);
      if (ds < 1e-4 && dth < 1e-4) continue;  // no motion: any stamps will do
      if (dt <= 0 || ds > P.odom_vmax * dt + 0.01 || dth > P.odom_wmax * dt + 0.01) ++bad;
    }
    os_bad_frac = (double)bad / (double)(ostream.t.size() - 1);
    if (os_bad_frac > P.odom_bad_max)
      std::fprintf(stderr, "odometry stream rejected: %.1f %% of message pairs imply more than %.1f m/s or %.1f rad/s "
                           "(stamps not when the poses were taken); using the per-scan odometry\n",
                   100 * os_bad_frac, P.odom_vmax, P.odom_wmax);
  }
  bool use_os = !ostream.empty() && os_bad_frac <= P.odom_bad_max;
#ifdef CT_WITH_FASTMQ
  if (from_topics) use_os = P.odom_stream && P.odom_prior && topics->meta().has_stream;  // checked as messages arrive
#endif
  double tau_est = P.odom_offset;  // odometry-to-scan time offset (s), estimated online
  double cur_C[9] = {}, cur_W[9] = {};
  const double* cur_odom_info = nullptr;  // the current scan's odometry information (the matcher's prior)
  struct TauSample { double ta, tb, dth; };
  std::vector<TauSample> tau_win;  // recent registered heading increments (trusted scans)
  int tau_updates = 0, os_extrap = 0, os_corrected = 0;
  double pf_os_sig = 0;            // --events "perf": the stream's heading sigma summed over the window's sweeps
  int pf_os_n = 0, pf_os_ext = 0;  // ... sweeps, and those whose end was extrapolated
  OdomStream::Q os_prev_B;     // the last sweep's end as the stream gave it then
  bool os_have_prev = false;
  Pose os_corr{0, 0, 0};       // this sweep's late correction (newer messages vs that prediction)
  double os_corr_max = 0;
  bool tau_prev_ok = false;
  double os_gap_max = 0, os_sig_rot_max = 0;
  std::vector<std::pair<int, double>> tau_track;  // (scan, tau) after each update

  // odometry delta of each sweep i: from t_i to t_{i+1}, in the body frame at t_i
  std::vector<Pose> dod(n);
  int dod_done = 0;  // dod[0, dod_done) computed (topic input: as the scans arrive)
  auto fill_dod = [&](int have) {  // scans [0, have) are in d
    for (; dod_done + 1 < have; ++dod_done) {
      const int i = dod_done;
      const Pose a{d.odom[3 * i], d.odom[3 * i + 1], d.odom[3 * i + 2]};
      const Pose b{d.odom[3 * i + 3], d.odom[3 * i + 4], d.odom[3 * i + 5]};
      dod[i] = comp(inv(a), b);
    }
    if (have == n && n > 1 && dod_done == n - 1) dod[n - 1] = dod[n - 2], dod_done = n;
  };
  if (!from_topics) fill_dod(n);

  // basin test: perturbations (translation m, rotation rad) with random directions;
  // mode 0 moves only the initial guess, mode 1 also the continuity anchor (a wrong prediction)
  const std::vector<std::pair<double, double>> pert = {
      {0.05, 0}, {0.1, 0}, {0.2, 0}, {0.3, 0}, {0.5, 0}, {0, 0.035}, {0, 0.087}, {0, 0.175}, {0.2, 0.087}};
  std::vector<std::array<int, 3>> pstat(2 * pert.size(), {0, 0, 0});  // ok, total, far (> 10 cm or 2 deg)
  std::vector<std::vector<double>> perr(2 * pert.size());
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> uni(0, 2 * M_PI);
  std::bernoulli_distribution coin(0.5);

  FILE* fd = P.diag.empty() ? nullptr : std::fopen(P.diag.c_str(), "w");
  if (fd) std::fprintf(fd, "i ncorr iters kappa db_t db_r eig_min eig_max chi2 fallback tratio tratio_n\n");

  VoxelMap map(P);
  // DIAGNOSTIC shadow tracker (never feeds the estimate): same registration, priors and odometry as the front end,
  // but its map is built from ground-truth poses and it starts each ground-truth segment at ground truth. Its drift
  // is the error without map corruption; the gap to the real run is what the map's own errors cost.
  std::vector<Pose> gtp;
  std::vector<char> gtok;
  if (!P.oracle_gt.empty()) {
    FILE* fg = std::fopen(P.oracle_gt.c_str(), "rb");
    gtp.resize(n);
    gtok.assign(n, 0);
    for (int i = 0; i < n && fg; ++i) {
      double v[3];
      if (std::fread(v, 8, 3, fg) != 3) break;
      gtp[i] = {v[0], v[1], v[2]};
      gtok[i] = std::isfinite(v[0]);
    }
    if (fg) std::fclose(fg);
  }
  if (P.degen_remap < 0) P.degen_remap = (P.odom_prior && P.odom_tau <= 0) ? 0.05 : 0.0;
  VoxelMap omap(P);
  std::vector<Pose> oout(n, Pose{NAN, NAN, NAN});
  Pose oe_prev{};
  bool o_on = false;
  std::vector<double> oabsr;
  std::vector<Pose> out(n);
  std::vector<Pose> online(n);  // the pose as known when the scan was processed, in the global frame
  Pose e_prev{0, 0, 0};  // zero start pose
  std::vector<double> absr;
  double sum_corr = 0, sum_iter = 0;
  int n_reg = 0, n_fallback = 0, n_gicp_scans = 0;
  double t_pre = 0, t_reg = 0, t_ins = 0, t_crop = 0, noise_ema = 0.03;
  double pf_t_reg = 0, pf_t_ins = 0, pf_kg = 0, pf_kv = 0;  // --events "perf": the phase timers at the last window
  std::vector<float> rbuf(N), nbh;
  std::vector<double> sd2;
  double scan_noise = 0.02;
  std::vector<double> frac(N);
  auto now = [] { return std::chrono::steady_clock::now(); };
  auto sec = [](auto a, auto b) { return std::chrono::duration<double>(b - a).count(); };
  Pose last_d{};
  std::deque<std::pair<Pose, double>> seed_hist;  // --odom-seed: the last scans' registered motions and intervals
  bool seed_alt = false;        // --odom-seed: the last scan's step was in doubt; its constant-velocity end pose
  Pose seed_alt_e{};
  bool seed_alt_cv_default = false;  // when this scan cannot tell: the constant-velocity guess (a catch-up not believed)
  int n_odom_checks = 0, n_odom_overruled = 0, n_seed_checks = 0, n_seed_overruled = 0, n_rescue_tries = 0, n_rescued = 0, n_rs = 0, n_rs_moved = 0, n_badfit = 0;
  double rs_maxd = 0;
  double rescue_max = 0;  // the largest rescue rotation (rad)
  double cal_scale = 1.0, cal_bias = 0.0;
  int cal_n = 0;
  std::vector<double> tr_hist(n, 0.0);
  KfParams KP;
  KP.win = P.kf_win;
  KP.render_submaps = P.render_submaps;
  KP.kf_dist = P.kf_dist;
  KP.kf_time = P.kf_time;
  KP.unc_ref = P.kf_unc;
  KP.graph = P.kf_graph;
  KP.async = P.async;
  KP.omp = P.omp;
  KP.map_opt = P.map_opt;
  KP.map_opt_info = P.map_opt_info;
  KP.lc_info = P.lc_info;
  KP.lc_info_scale = P.lc_info_scale;
  KP.lc_floor_t = P.lc_floor[0];
  KP.lc_floor_r = P.lc_floor[1];
  KP.lc_radius = P.lc_radius;
  KP.lc_win_t = P.lc_win_t;
  KP.lc_win_r = P.lc_win_r;
  KP.lc_adapt = P.lc_adapt;
  KP.lc_overlap = P.lc_overlap;
  KP.lc_places = P.lc_places;
  KP.lc_radius_src = P.lc_radius_src;
  KP.lc_sc = P.lc_sc;
  KP.u_th_rw = P.lc_unc[0];
  KP.u_th_turn = P.lc_unc[1];
  KP.u_k = P.lc_unc[2];
  KP.lc_radius_max = P.lc_max[0];
  KP.lc_win_t_max = P.lc_max[1];
  KP.lc_win_r_max = P.lc_max[2];
  KP.lc_keep_degen = P.lc_keep_degen;
  KP.lc_free_side = P.lc_free_side;
  KP.lc_bnb = P.lc_bnb;
  KP.solver = P.solver;
  KP.lc_degen_scale = P.lc_degen_scale;
  KeyframeMap kmap(KP, P);
  for (const auto& [k, v] : P.kp_set)
    if (!kmap.set_param(k, v)) { std::fprintf(stderr, "--kp %s: not a keyframe-map parameter\n", k.c_str()); return 1; }
  FILE* fev = P.events.empty() ? nullptr : std::fopen(P.events.c_str(), "w");
  if (!P.events.empty() && !fev) { std::fprintf(stderr, "cannot write %s\n", P.events.c_str()); return 1; }
  EvWriter evw(fev);  // every event line is formatted and written on its own thread (the tracker never waits for it)
  if (fev) {
    kmap.set_events(fev, &evw);
    evw.printf("{\"e\":\"start\",\"n\":%d,\"t0\":%.3f,\"t1\":%.3f,\"params\":%s}\n", n, d.t[0], d.t[n - 1],
                 kmap.params_json().c_str());
  }
  long control_mtime = 0;
  // localization mode: a frozen prior map; nothing is written into it
  Params LP = P;
  LP.nmax = 1000000;
  VoxelMap locmap(LP);
  std::unordered_map<int64_t, std::array<double, 4>> mapcov;  // voxel -> sum cxx, cxy, cyy, count
  double scov[4];
  LifelongParams LLP;
  LLP.unc_k = P.ll_k;
  std::unique_ptr<LifelongMap> ll;
  if (!P.loc_map.empty() && !P.lifelong.empty()) ll = std::make_unique<LifelongMap>(LLP);
  const bool loc = !P.loc_map.empty();
  if (loc) {
    FILE* fm = std::fopen(P.loc_map.c_str(), "rb");
    if (!fm) { std::fprintf(stderr, "cannot read %s\n", P.loc_map.c_str()); return 1; }
    FILE* fmc = P.loc_map_cov.empty() ? nullptr : std::fopen(P.loc_map_cov.c_str(), "rb");
    FILE* flc = P.ll_cov.empty() ? nullptr : std::fopen(P.ll_cov.c_str(), "rb");
    float xy[2], cv[3], lc[3];
    while (std::fread(xy, 4, 2, fm) == 2) {
      locmap.add(xy[0], xy[1]);
      if (ll) ll->load(xy[0], xy[1], (flc && std::fread(lc, 4, 3, flc) == 3) ? lc : nullptr);
      if (fmc && std::fread(cv, 4, 3, fmc) == 3) {  // map uncertainty: mean point covariance per voxel
        auto& m = mapcov[key((int)std::floor(xy[0] / P.vox), (int)std::floor(xy[1] / P.vox))];
        m[0] += cv[0], m[1] += cv[1], m[2] += cv[2], m[3] += 1;
      }
    }
    std::fclose(fm);
    if (fmc) std::fclose(fmc);
    if (flc) std::fclose(flc);
    if (ll) ll->finish_load();
    e_prev = {P.loc_init[0], P.loc_init[1], P.loc_init[2]};
  }
  FILE* fcov = P.cov_out.empty() ? nullptr : std::fopen(P.cov_out.c_str(), "w");
  VoxelMap& M = loc ? locmap : (P.kfmap ? kmap.map() : map);
  std::unique_ptr<IScanMatcher> MT = make_matcher(P.matcher);
  if (!MT) {
    std::fprintf(stderr, "unknown matcher %s (known: %s)\n", P.matcher.c_str(), matcher_names());
    return 2;
  }
  // every registration of a scan against the tracking map goes through the chosen matcher
  auto reg = [&](VoxelMap& mp, const float* rr, const std::vector<double>& an, const std::vector<double>& fr, int NN,
                 const Params& PP, const Pose& anc, const Pose& duu, Pose bb, Pose ee, std::vector<double>& ab, int md,
                 double dts = 0, bool wk = false) {
    MatchReq q{&mp, rr, &an, &fr, NN, &PP, anc, duu, bb, ee, md, dts, wk};
    q.odom_info = cur_odom_info;
    return MT->match(q, ab);
  };
  std::vector<int> scan_kf(n, -1);
  std::vector<Pose> scan_rel(n);
  BackendParams BP;
  BP.sig_lc_t = P.lc_sig_t;
  BP.sig_lc_r = P.lc_sig_r;
  BP.global_clouds = P.global_clouds;
  Backend backend(BP, P);
  std::vector<float> kfx, kfy, kmx, kmy;
  std::vector<float> scan_xy;  // the live viewer: this scan's points in the map frame
  std::vector<double> scan_ms;
  const auto t0 = now();
  double rt_first = -1, rt_wall0 = 0;  // --realtime: the first scan's log time and wall time
  // the sensor's frame period (median interval of the log): the budget per frame is period / speed
  double sensor_period = 0.1;
#ifdef CT_WITH_FASTMQ
  if (from_topics) sensor_period = topics->meta().period_median;  // the same median, taken by the publisher
  else
#endif
  {
    std::vector<double> dts;
    for (int k = 1; k < n; ++k)
      if (d.t[k] > d.t[k - 1]) dts.push_back(d.t[k] - d.t[k - 1]);
    if (!dts.empty()) {
      std::nth_element(dts.begin(), dts.begin() + dts.size() / 2, dts.end());
      sensor_period = dts[dts.size() / 2];
    }
  }
  Pose skip_acc{0, 0, 0};  // --realtime: odometry of the frames dropped since the last processed one
  std::vector<char> processed(n, 0);
  int n_dropped = 0, pf_dropped = 0;
  long n_shadow = 0, n_graze = 0;
  int stall_run = 0, n_stall_scans = 0;
  bool stall_head_live = false;  // the current stall froze only the translation  // --odom-stall: frozen increments in a row; scans with a weak odometry prior  // returns dropped by --shadow-filter / --graze-min
  std::vector<float> sbuf;
  double pf_lat_sum = 0, pf_lat_max = 0;
  // --events "perf": this window's cycle times, and where the last window ended
  double pf_sum = 0, pf_max = 0, pf_last_t = -1, pf_last_wall = -1;
  int pf_n = 0, pf_last_i = -1;

  // segments: which scans run, and the start pose of each later segment
  std::vector<char> run_scan(n, P.segments.empty() ? 1 : 0), seg_start(n, 0);
  for (auto [a0, b0] : P.segments)
    for (int i = std::max(0, a0); i <= std::min(n - 1, b0); ++i) run_scan[i] = 1;
  for (int i = 1; i < n; ++i) seg_start[i] = run_scan[i] && !run_scan[i - 1];
  std::vector<double> si_t;
  std::vector<Pose> si_p;
  if (!P.seg_init.empty()) {
    FILE* fs = std::fopen(P.seg_init.c_str(), "r");
    if (!fs) { std::fprintf(stderr, "cannot read %s\n", P.seg_init.c_str()); return 1; }
    double tt, x, y, z0, qx, qy, qz, qw;
    while (std::fscanf(fs, "%lf %lf %lf %lf %lf %lf %lf %lf", &tt, &x, &y, &z0, &qx, &qy, &qz, &qw) == 8)
      si_t.push_back(tt), si_p.push_back({x, y, 2 * std::atan2(qz, qw)});
    std::fclose(fs);
  }
  int last_run = -1, n_segs = 0;
  for (int i = 0; i < n; ++i) {
#ifdef CT_WITH_FASTMQ
    if (from_topics) {  // scan i and the next one (its stamp ends the sweep) from the topics
      if (!topics->need(d, i, &ostream)) {
        std::fprintf(stderr, "the scans ended after %d of %d\n", topics->received(), n);
        break;
      }
      topics->need(d, std::min(i + 1, n - 1), &ostream);
      fill_dod(topics->received());
      // the stream's stamps checked as they arrive (a file run checks them at load): rejected once 50 pairs show
      // more than odom_bad_max implausible ones; the per-scan odometry from then on
      if (use_os && topics->pairs() >= 50 && (double)topics->bad() / topics->pairs() > P.odom_bad_max) {
        use_os = false, os_bad_frac = (double)topics->bad() / topics->pairs();
        std::fprintf(stderr, "odometry stream rejected at scan %d: %.1f %% of %ld message pairs imply more than %.1f m/s "
                             "or %.1f rad/s; using the per-scan odometry\n", i, 100 * os_bad_frac, topics->pairs(),
                     P.odom_vmax, P.odom_wmax);
      }
    }
#endif
    if (!run_scan[i]) continue;
    if ((last_run >= 0 && seg_start[i]) || (last_run < 0 && i > 0 && !si_t.empty())) {
      // a later segment (or the first one, with --seg-init): its start pose; later ones get a weak link in the graph
      Pose dr{0, 0, 0};
      double gap_path = 0;
      Pose start = e_prev;
      if (last_run >= 0) {
        for (int k = last_run; k < i; ++k) dr = comp(dr, dod[k]), gap_path += std::hypot(dod[k].x, dod[k].y);
        start = comp(e_prev, comp(inv(dod[last_run]), dr));  // e_prev is the pose at last_run + 1: back to last_run
      }
      if (!si_t.empty()) {
        const size_t k = std::lower_bound(si_t.begin(), si_t.end(), d.t[i] - 1e-6) - si_t.begin();
        const size_t kk = std::min(k, si_t.size() - 1);
        start = si_p[kk];
      }
      e_prev = start;
      os_have_prev = false, os_corr = {0, 0, 0};  // a new segment: no prediction to correct
      last_d = {0, 0, 0};
      if (P.kfmap && last_run >= 0) kmap.begin_segment(gap_path);
      std::fprintf(stderr, "segment %d starts at scan %d at (%.2f, %.2f, %.1f deg)%s (gap %.0f m of odometry path)\n", ++n_segs, i,
                   start.x, start.y, start.t * 180 / M_PI, si_t.empty() ? "" : " from --seg-init", gap_path);
    }
    last_run = i;
    if (use_os) {  // this sweep's odometry from the stream: what has arrived by its end (+ odom_wait)
      const double tb_s = i + 1 < n ? d.t[i + 1] : d.t[i] + d.dt;
      const double avail = tb_s + tau_est + P.odom_wait;
#ifdef CT_WITH_FASTMQ
      if (from_topics) topics->odom_until(d, ostream, avail);  // every message up to `avail` is then held
#endif
      const OdomStream::Q A = ostream.at(d.t[i] + tau_est, avail, P.odom_extrap_max);
      const OdomStream::Q B = ostream.at(tb_s + tau_est, avail, P.odom_extrap_max);
      // late correction: this sweep's start was predicted as the last sweep's end (os_prev_B); newer messages may
      // have moved it
      os_corr = os_have_prev ? comp(inv(os_prev_B.p), A.p) : Pose{0, 0, 0};
      if (std::fabs(os_corr.t) > 1e-6 || std::hypot(os_corr.x, os_corr.y) > 1e-6) ++os_corrected;
      os_corr_max = std::max(os_corr_max, std::fabs(os_corr.t));
      os_prev_B = B, os_have_prev = true;
      odom_increment(ostream, A, B, P, dod[i], cur_C);
      os_extrap += (B.h > 0);
      pf_os_ext += (B.h > 0);
      os_gap_max = std::max({os_gap_max, A.G, B.G});
    }
    double due_i = -1;
    if (P.realtime > 0) {  // wait for this frame's time (a live sensor)
      if (rt_first < 0) rt_first = d.t[i], rt_wall0 = sec(t0, now());
      due_i = rt_wall0 + (d.t[i] - rt_first) / P.realtime;
      if (P.realtime_mode == 2 && due_i < sec(t0, now())) {  // step: the clock waits for SLAM (no frame missed)
        rt_wall0 += sec(t0, now()) - due_i;
        due_i = sec(t0, now());
      }
      const double wait = due_i - sec(t0, now());
      if (wait > 0) std::this_thread::sleep_for(std::chrono::duration<double>(wait));
      // a live system works on the newest frame: this one is dropped when the next has already arrived
      if (P.realtime_mode == 0 && i + 1 < n && run_scan[i + 1] && !seg_start[i + 1] &&
          rt_wall0 + (d.t[i + 1] - rt_first) / P.realtime <= sec(t0, now())) {
        skip_acc = comp(skip_acc, use_os ? comp(os_corr, dod[i]) : dod[i]);
        ++pf_dropped, ++n_dropped;
        continue;
      }
    }
    if (skip_acc.x != 0 || skip_acc.y != 0 || skip_acc.t != 0) {  // frames dropped since the last: their odometry
      e_prev = comp(e_prev, skip_acc);
      skip_acc = {0, 0, 0};
    }
    processed[i] = 1;
    const auto c0 = now();
    const float* r = &d.scans[static_cast<size_t>(i) * N];
    {
      // range noise from the scan itself (mode-independent): on smooth surfaces r_j - (r_{j-1} + r_{j+1}) / 2 has
      // spread sigma * sqrt(1.5); robust (MAD) over the scan, then smoothed over scans
      sd2.clear();
      for (int j = 1; j + 1 < N; ++j) {
        const float a = r[j - 1], m = r[j], c = r[j + 1];
        if (std::isfinite(a) && std::isfinite(m) && std::isfinite(c) && std::fabs(c - a) < 0.1 && m < P.rmax)
          sd2.push_back(std::fabs(m - 0.5 * (a + c)));
      }
      if (sd2.size() > 50) {
        std::nth_element(sd2.begin(), sd2.begin() + sd2.size() / 2, sd2.end());
        const double sig = 1.4826 * sd2[sd2.size() / 2] / std::sqrt(1.5);
        scan_noise = i == 0 ? sig : 0.95 * scan_noise + 0.05 * sig;
      }
    }
    if (P.median > 0) {  // beam-neighbourhood median (5 beams), as export_bag.py's SCAN_FILTER
      for (int j = 0; j < N; ++j) {
        nbh.clear();
        for (int k = -2; k <= 2; ++k) {
          const float v = r[(j + k + N) % N];
          if (std::isfinite(v)) nbh.push_back(v);
        }
        rbuf[j] = INFINITY;
        if (!std::isfinite(r[j]) || nbh.empty()) continue;
        std::nth_element(nbh.begin(), nbh.begin() + nbh.size() / 2, nbh.end());
        const float med = nbh[nbh.size() / 2];
        if (std::fabs(r[j] - med) < P.median_gate) rbuf[j] = P.median == 2 ? med : r[j];
      }
      r = rbuf.data();
    }
    if (P.shadow_deg > 0 || P.graze_min > 0) {  // edges (mixed pixels, veils) and grazing returns out
      sbuf.assign(r, r + N);
      const double dA = N > 1 ? d.ang[1] - d.ang[0] : 0.0;
      if (P.shadow_deg > 0)
        for (int j = 0; j + 1 < N; ++j) {
          const double r1 = r[j], r2 = r[j + 1];
          if (!std::isfinite(r1) || !std::isfinite(r2)) continue;
          const double a = std::fabs(std::atan2(r2 * std::sin(dA), r1 - r2 * std::cos(dA))) * 180 / M_PI;
          if (a < P.shadow_deg || a > 180 - P.shadow_deg) {
            sbuf[r1 > r2 ? j : j + 1] = INFINITY;
            ++n_shadow;
          }
        }
      if (P.graze_min > 0)
        for (int j = 1; j + 1 < N; ++j) {
          const double ra = r[j - 1], rb = r[j + 1];
          if (!std::isfinite(r[j]) || !std::isfinite(ra) || !std::isfinite(rb)) continue;
          const double sx = rb * std::cos(d.ang[j + 1]) - ra * std::cos(d.ang[j - 1]);
          const double sy = rb * std::sin(d.ang[j + 1]) - ra * std::sin(d.ang[j - 1]);
          const double L = std::hypot(sx, sy);
          if (L < 1e-6 || L > 0.5) continue;  // across a gap: not one surface
          const double inc = std::asin(std::min(1.0, std::fabs(std::cos(d.ang[j]) * sy - std::sin(d.ang[j]) * sx) / L)) * 180 / M_PI;
          if (inc < P.graze_min) sbuf[j] = INFINITY, ++n_graze;
        }
      r = sbuf.data();
    }
    map.set_noise(P.noise_scale * P.noise_scale * noise_ema * noise_ema);
    const auto c1 = now();
    t_pre += sec(c0, c1);
    // beam timing: fraction of the interval to the next stamp (the sweep may be shorter than the interval)
    const double dti = i + 1 < n ? d.t[i + 1] - d.t[i] : (n > 1 ? d.t[i] - d.t[i - 1] : d.dt);
    for (int j = 0; j < N; ++j) frac[j] = std::min(d.beam_time[j] / std::max(dti, 1e-6), 1.0);
    // residual type: point-to-line, GICP, hybrid; --gicp 3 chooses by the measured range noise (auto)
    const int mode = P.gicp == 3 ? (scan_noise < P.gicp_noise ? 1 : 0) : P.gicp;
    n_gicp_scans += (mode == 1);
    Pose du = P.odom_prior ? dod[i] : last_d;
    cur_odom_info = nullptr;
    bool weak_odom = false;  // --odom-stall: this scan's odometry not trusted (a freeze or its catch-up)
    if (P.odom_stall > 0 && P.odom_prior) {
      // frozen: no translation. The heading may still update (mit-csail: the position freezes for 2-3 scans while
      // the heading turns, then catches up 0.4-0.8 m at once); then the heading increment is kept
      const bool frozen = std::fabs(dod[i].x) < 1e-9 && std::fabs(dod[i].y) < 1e-9 &&
                          (P.odom_stall_xy || std::fabs(dod[i].t) < 1e-9);
      const bool head_live = std::fabs(dod[i].t) >= 1e-9;
      if (frozen || stall_run >= P.odom_stall) {
        weak_odom = true, ++n_stall_scans;
        du = (frozen ? head_live : stall_head_live) ? Pose{last_d.x, last_d.y, dod[i].t} : last_d;
      }
      if (frozen) stall_head_live = (stall_run == 0 ? true : stall_head_live) && head_live;
      stall_run = frozen ? stall_run + 1 : 0;
    }
    if (use_os) {
      // the stream gives the increment a covariance: a stalled reading is kept as the mean but made wide (the scan
      // match decides), not replaced
      if (weak_odom) {
        du = dod[i];
        cur_C[0] += 0.05 * 0.05 + last_d.x * last_d.x, cur_C[4] += 0.05 * 0.05 + last_d.y * last_d.y;
        cur_C[8] += 0.15 * 0.15 + last_d.t * last_d.t;
      }
      if (inv3(cur_C, cur_W)) cur_odom_info = cur_W;
      os_sig_rot_max = std::max(os_sig_rot_max, std::sqrt(cur_C[8]));
      pf_os_sig += std::sqrt(cur_C[8]), ++pf_os_n;
    }
    if (P.odom_calib && P.odom_prior) {  // calibrated odometry: scale and heading-rate bias estimated online
      const double dti2 = i + 1 < n ? d.t[i + 1] - d.t[i] : d.dt;
      du = {du.x * cal_scale, du.y * cal_scale, du.t + cal_bias * dti2};
    }
    if (use_os) e_prev = comp(e_prev, os_corr);  // the late odometry correction (also the continuity anchor's)
    Pose b_pred = e_prev, e_pred = comp(b_pred, du);
    Pose b = b_pred, e = e_pred;
    M.new_scan();
    RegOut o;
    bool fallback = false;
    Pose anchor = e_prev;
    if (i > 0 && M.size() > 50 && P.rot_search > 0 && P.odom_prior) {
      double srot = weak_odom ? 0.15 : P.sig_rot_a + P.sig_rot_b * std::fabs(du.t);  // a freeze says nothing of turning
      if (P.odom_tau > 0) srot = std::hypot(srot, P.odom_tau * std::fabs(du.t) / std::max(dti, 1e-3));
      if (cur_odom_info) srot = std::sqrt(cur_C[8]);  // the stream's heading sigma
      if (srot > P.rot_search * M_PI / 180) {
        ++n_rs;
        double sb, s0;
        const double half = std::min(3 * srot, (weak_odom ? std::max(P.rs_max, 30.0) : P.rs_max) * M_PI / 180);
        const double dl = heading_search(M, r, d.ang, N, P, b_pred, half, sb, s0);
        if (dl != 0 && sb > 1.05 * s0) {  // a clearly better heading: seed (and the continuity anchor) moved there
          b_pred.t = wrap(b_pred.t + dl);
          anchor.t = wrap(anchor.t + dl);
          e_pred = comp(b_pred, du);
          b = b_pred, e = e_pred;
          ++n_rs_moved;
          rs_maxd = std::max(rs_maxd, std::fabs(dl));
        }
      }
    }
    if (i > 0 && M.size() > 50) {
      o = reg(M, r, d.ang, frac, N, P, anchor, du, b_pred, e_pred, absr, mode, dti, weak_odom);
      if (P.odom_check > 0 && P.odom_prior && std::fabs(wrap(du.t - last_d.t)) > P.odom_check * M_PI / 180) {
        const Pose du2{du.x, du.y, last_d.t}, e2 = comp(b_pred, du2);
        std::vector<double> absr2;
        const RegOut o2 = reg(M, r, d.ang, frac, N, P, anchor, du2, b_pred, e2, absr2, mode, dti, weak_odom);
        ++n_odom_checks;
        if (o2.ncorr > 0 && (o.ncorr == 0 || o2.kappa < 0.9 * o.kappa)) o = o2, du = du2, ++n_odom_overruled;
      }
      // constant velocity: the registered motion over the last 5 scans, scaled to this scan's interval
      Pose cv = last_d;
      if (i >= 6 && std::isfinite(out[i - 5].x)) {
        const Pose m = comp(inv(out[i - 5]), b_pred);
        const double f = dti / std::max(d.t[i] - d.t[i - 5], 1e-3);
        cv = {m.x * f, m.y * f, m.t * f};
      }
      // --odom-seed, decided on this scan: the last scan's step put this scan's start (the continuity anchor) where the
      // odometry said; the constant-velocity alternative is tried here too and this scan's fit to the map decides
      if (seed_alt) {
        const Pose eb = seed_alt_e, ee = comp(eb, du);
        std::vector<double> absr2;
        const RegOut o2 = reg(M, r, d.ang, frac, N, P, eb, du, eb, ee, absr2, mode, dti, weak_odom);
        const bool clear2 = o2.inl > o.inl + 0.02, clear0 = o.inl > o2.inl + 0.02;
        const bool take = o2.ncorr > 0 && (o.ncorr == 0 || clear2 || (!clear0 && seed_alt_cv_default));
        if (P.verbose_seed) std::fprintf(stderr, "seed scan %d: inliers odometry %.3f, constant velocity %.3f%s\n", i, o.inl, o2.inl,
                                         take ? "  -> constant velocity" : "");
        if (take) o = o2, b_pred = eb, e_pred = ee, ++n_seed_overruled;
        seed_alt = false;
      }
      if (P.rescue > 0 && (o.ncorr == 0 || o.kappa > P.rescue * noise_ema)) {
        ++n_rescue_tries;
        RegOut best = o;
        double best_d = 0;
        std::vector<double> absr2;
        for (int k = 1; k <= P.rescue_n; ++k)
          for (double sg : {1.0, -1.0}) {
            const double dl = sg * k * P.rescue_deg * M_PI / 180;
            const Pose bs{b_pred.x, b_pred.y, wrap(b_pred.t + dl)}, as{anchor.x, anchor.y, wrap(anchor.t + dl)};
            const RegOut z = reg(M, r, d.ang, frac, N, P, as, du, bs, comp(bs, du), absr2, mode, dti, weak_odom);
            if (z.ncorr > 0 && z.kappa < best.kappa && z.ncorr >= o.ncorr) best = z, best_d = dl;
          }
        if (best_d != 0 && (o.ncorr == 0 || best.kappa < 0.5 * o.kappa)) {
          o = best, ++n_rescued;
          rescue_max = std::max(rescue_max, std::fabs(best_d));
        }
      }
      if (o.ncorr > 0) {
        b = o.b; e = o.e;
        if (P.chi2_max > 0 && o.chi2 > P.chi2_max) { b = b_pred; e = e_pred; fallback = true; ++n_fallback; }
      }
    }
    const auto c2 = now();
    t_reg += sec(c1, c2);
    if (i > 0 && M.size() > 50 && (o.ncorr == 0 || o.kappa > 3 * noise_ema)) ++n_badfit;
    if (o.ncorr > 0) {
      sum_corr += o.ncorr; sum_iter += o.it; ++n_reg;
      noise_ema = 0.95 * noise_ema + 0.05 * o.kappa;
    }
    if (P.perturb > 0 && o.ncorr > 0 && i > 100 && i % P.perturb == 0) {
      for (size_t k = 0; k < pert.size(); ++k)
        for (int mode = 0; mode < 2; ++mode) {
          const double a = uni(rng), sg = coin(rng) ? 1.0 : -1.0;
          const Pose dlt{pert[k].first * std::cos(a), pert[k].first * std::sin(a), sg * pert[k].second};
          auto sh = [&](const Pose& q) { return Pose{q.x + dlt.x, q.y + dlt.y, wrap(q.t + dlt.t)}; };
          const Pose anc = mode ? sh(e_prev) : e_prev;
          const RegOut z = reg(M, r, d.ang, frac, N, P, anc, du, sh(b_pred), sh(e_pred), absr, mode);
          const double et = std::hypot(z.b.x - o.b.x, z.b.y - o.b.y), er = std::fabs(wrap(z.b.t - o.b.t));
          auto& st = pstat[2 * k + mode];
          st[1]++;
          if (z.ncorr > 0 && et < 0.01 && er < 0.00175) st[0]++;
          if (z.ncorr == 0 || et > 0.10 || er > 0.035) st[2]++;
          perr[2 * k + mode].push_back(et);
        }
    }
    if (fd)
      std::fprintf(fd, "%d %d %d %.5f %.5f %.6f %.4g %.4g %.3f %d %.4f %.4f\n", i, o.ncorr, o.it, o.kappa,
                   std::hypot(b.x - b_pred.x, b.y - b_pred.y), wrap(b.t - b_pred.t), o.eig_min, o.eig_max,
                   o.chi2, int(fallback), o.tratio, o.tratio_n);
    // write the deskewed beams into the map (and keep them for a keyframe)
    const double det = wrap(e.t - b.t);
    const bool kf = P.loop && backend.wants_keyframe(d.t[i], b);
    // uncertainty-weighted insertion: a degenerate (uncertain) registration writes with low weight
    const double mw = (P.map_weight > 0 && o.ncorr > 0) ? std::clamp(o.tratio / P.map_weight, 0.05, 1.0) : 1.0;
    kfx.clear();
    kfy.clear();
    const bool kmx_on = P.kfmap && kmap.wants(d.t[i], b);
    kmx.clear();
    scan_xy.clear();
    kmy.clear();
    scov[0] = scov[1] = scov[2] = scov[3] = 0;
    for (int j = 0; j < N; ++j) {
      const double rj = r[j];
      if (!std::isfinite(rj) || rj < P.rmin || rj > P.rmax) continue;
      const double sj = P.deskew ? frac[j] : 0.0;
      const double th = b.t + sj * det + d.ang[j];
      const double X = b.x + sj * (e.x - b.x) + rj * std::cos(th), Y = b.y + sj * (e.y - b.y) + rj * std::sin(th);
      if (!P.kfmap && !loc) map.add(X, Y, mw);
      if (ll && j % LLP.stride == 0)
        ll->beam(i, b.x + sj * (e.x - b.x), b.y + sj * (e.y - b.y), X, Y, o.ncorr > 0 && !fallback);
      if (!mapcov.empty()) {  // the map's own uncertainty where this scan lands (fully correlated: averaged)
        auto f = mapcov.find(key((int)std::floor(X / P.vox), (int)std::floor(Y / P.vox)));
        if (f != mapcov.end())
          for (int q = 0; q < 3; ++q) scov[q] += f->second[q] / f->second[3];
        if (f != mapcov.end()) scov[3] += 1;
      }
      if (kmx_on) kmx.push_back((float)X), kmy.push_back((float)Y);
      if (fev) scan_xy.push_back((float)X), scan_xy.push_back((float)Y);
      if (kf && j % 2 == 0) kfx.push_back((float)X), kfy.push_back((float)Y);
    }
    if (kf) backend.add_keyframe(i, d.t[i], b, kfx, kfy);
    if (ll) ll->end_scan(locmap);
    if (P.kfmap) {
      if (kmx_on) {
        // a new keyframe: written into the keyframe map, window refined (regret), map re-rendered; the newest
        // keyframe's correction is handed back to the tracker state
        const Pose corr = kmap.add(i, d.t[i], b, kmx, kmy, o.ncorr > 0 ? o.tratio : 0.0);
        b = comp(corr, b);
        e = comp(corr, e);
      }
      const int kk = (int)kmap.size() - 1;
      scan_kf[i] = kk;
      scan_rel[i] = comp(inv(kmap.keyframe(kk).pose), b);
    }
    const auto c3 = now();
    t_ins += sec(c2, c3);
    if (!P.kfmap && !loc && i % 10 == 0) map.crop(b.x, b.y);
    t_crop += sec(c3, now());
    out[i] = b;
    online[i] = P.kfmap ? comp(kmap.correction_now(), b) : b;  // as known at the time, in the global frame
    tr_hist[i] = o.ncorr > 0 ? o.tratio : 0.0;
    const bool tau_ok = o.ncorr > 0 && !fallback && o.kappa < 2 * noise_ema;
    if (use_os && P.odom_sync && tau_ok && i > 0 && processed[i - 1] && tau_prev_ok) {
      // online time offset: the shift that best matches the odometry's heading increments to the registered ones
      // (scan to scan: the begin poses; within a sweep the end pose follows the odometry prior when beams carry no time)
      tau_win.push_back({d.t[i - 1], d.t[i], wrap(out[i].t - out[i - 1].t)});
      if (tau_win.size() > 400) tau_win.erase(tau_win.begin());
      double excite = 0;
      for (const auto& w : tau_win) excite += std::fabs(w.dth);
      if (tau_win.size() >= 100 && tau_win.size() % 25 == 0 && excite > 1.0) {
#ifdef CT_WITH_FASTMQ
        if (from_topics) topics->odom_until(d, ostream, d.t[std::min(i + 1, n - 1)] + tau_est + 0.3 + P.odom_wait);
#endif
        auto cost = [&](double tau) {
          double c = 0;
          for (const auto& w : tau_win) {
            const double av = d.t[std::min(i + 1, n - 1)] + tau + P.odom_wait;  // what has arrived by now
            const double da = ostream.at(w.tb + tau, av).p.t - ostream.at(w.ta + tau, av).p.t;
            c += std::min(std::fabs(wrap(da - w.dth)), 10 * M_PI / 180);
          }
          return c / tau_win.size();
        };
        double best = tau_est, cbest = cost(tau_est);
        const double c0 = cbest;
        for (double tt = tau_est - 0.3; tt <= tau_est + 0.3 + 1e-9; tt += 0.005) {
          const double c = cost(tt);
          if (c < cbest) cbest = c, best = tt;
        }
        if (cbest < 0.98 * c0) {
          tau_est += 0.5 * (best - tau_est);
          ++tau_updates;
          tau_track.push_back({i, tau_est});
        }
      }
    }
    tau_prev_ok = tau_ok;
    if (P.odom_calib && i >= 20) {
      // compare the estimated motion over the last second with the raw odometry, only if every scan in the window
      // was well constrained; slow exponential average (the prior's pull fades as the estimate converges)
      const int k = i - 20;
      bool good = true;
      for (int q = k + 1; q <= i && good; ++q) good = tr_hist[q] >= 0.3;
      const Pose oa{d.odom[3 * k], d.odom[3 * k + 1], d.odom[3 * k + 2]}, ob{d.odom[3 * i], d.odom[3 * i + 1], d.odom[3 * i + 2]};
      const Pose ro = comp(inv(oa), ob), re = comp(inv(out[k]), out[i]);
      const double lo = std::hypot(ro.x, ro.y), le = std::hypot(re.x, re.y), T = d.t[i] - d.t[k];
      if (good && lo > 0.2 && T > 0) {
        const double a = 0.02;
        cal_scale = (1 - a) * cal_scale + a * std::clamp(le / lo, 0.9, 1.1);
        cal_bias = (1 - a) * cal_bias + a * std::clamp(wrap(re.t - ro.t) / T, -0.02, 0.02);
        ++cal_n;
      }
    }
    if (!gtp.empty()) {
      const bool ok_now = gtok[i] && i + 1 < n && gtok[i + 1];
      if (ok_now) {
        if (!o_on) oe_prev = gtp[i], o_on = true;  // (re)start at ground truth at a segment start
        omap.new_scan();
        Pose ob = oe_prev, oe = comp(ob, du);
        if (omap.size() > 50) {
          const RegOut z = register_scan(omap, r, d.ang, frac, N, P, oe_prev, du, ob, oe, oabsr, mode);
          if (z.ncorr > 0) ob = z.b, oe = z.e;
        }
        oout[i] = ob;
        oe_prev = oe;
        // the shadow map is written at ground-truth poses (beams interpolated between this stamp and the next)
        const Pose& g0 = gtp[i];
        const Pose& g1 = gtp[i + 1];
        const double dth = wrap(g1.t - g0.t);
        for (int j = 0; j < N; ++j) {
          const double rj = r[j];
          if (!std::isfinite(rj) || rj < P.rmin || rj > P.rmax) continue;
          const double sj = frac[j];
          const double th = g0.t + sj * dth + d.ang[j];
          omap.add(g0.x + sj * (g1.x - g0.x) + rj * std::cos(th), g0.y + sj * (g1.y - g0.y) + rj * std::sin(th));
        }
        if (i % 10 == 0) omap.crop(g0.x, g0.y);
      } else {
        o_on = false;
      }
    }
    last_d = comp(inv(b), e);
    if (P.odom_seed > 0 && P.odom_prior) {
      // constant velocity from the last 5 scans' own registered motions (b to e: relative, so a back-end correction
      // moving the tracker between them does not enter it), scaled to this scan's interval
      const Pose st = comp(inv(b), e);
      if (!weak_odom && seed_hist.size() >= 5) {
        double vx = 0, vy = 0, vt = 0, T = 0;
        for (const auto& [h, dt] : seed_hist) vx += h.x, vy += h.y, vt += h.t, T += dt;
        const double f = dti / std::max(T, 1e-3);
        const Pose m{vx, vy, vt};
        const bool dt_bad = std::hypot(st.x - m.x * f, st.y - m.y * f) > P.odom_seed;
        const bool dr_bad = std::fabs(wrap(st.t - m.t * f)) > P.odom_seed_deg * M_PI / 180;
        if (dt_bad || dr_bad) {  // the doubtful part of the step replaced by constant velocity
          const Pose cv{dt_bad ? m.x * f : st.x, dt_bad ? m.y * f : st.y, dr_bad ? m.t * f : st.t};
          seed_alt = true, seed_alt_e = comp(b, cv), ++n_seed_checks;
          seed_alt_cv_default = std::hypot(st.x, st.y) > std::hypot(cv.x, cv.y) + 0.5 * P.odom_seed ||
                                std::fabs(st.t) > std::fabs(cv.t) + 0.5 * P.odom_seed_deg * M_PI / 180;
        }
      }
      seed_hist.push_back({st, dti});
      if (seed_hist.size() > 5) seed_hist.pop_front();
    }
    e_prev = e;
    if (!P.timing.empty()) scan_ms.push_back(1e3 * sec(c0, now()));
    {
      const double cyc = 1e3 * sec(c0, now());
      pf_sum += cyc, pf_max = std::max(pf_max, cyc), ++pf_n;
      if (due_i >= 0) {  // latency: from the frame's arrival to its pose
        const double lat = sec(t0, now()) - due_i;
        pf_lat_sum += lat, pf_lat_max = std::max(pf_lat_max, lat);
      }
    }
    if (fev) {  // the live viewer: progress a few times a second, the counters, parameters changed in the control file
      static double last_ev = -1, last_st = -1;
      const double el_now = sec(t0, now());
      if (el_now - last_ev >= 0.25 || i == n - 1) {
        last_ev = el_now;
        if (pf_n > 0) {
          // this window: cycle time of the frames processed (mean, worst), the budget (the sensor's frame period at
          // the run's speed: a 30 Hz sensor gives 33 ms whether or not SLAM uses every frame), frames arrived / used /
          // dropped, latency (frame arrival to pose; real time only) and the speed achieved (log s per wall s)
          const double speed = pf_last_t >= 0 && el_now > pf_last_wall ? (d.t[i] - pf_last_t) / (el_now - pf_last_wall) : 0.0;
          const double budget = 1e3 * sensor_period / (P.realtime > 0 ? P.realtime : 1.0);
          const int arrived = i - pf_last_i;
          // the back end's share: its time on the tracking thread (an inline step, or the wait at the --async-delay
          // apply point) per frame, and the steps' own compute time; the front end's share is the rest of the cycle
          double bk_block = 0, bk_block_max = 0, bk_step = 0, bk_step_max = 0;
          int bk_steps = 0;
          if (P.kfmap) kmap.take_perf(bk_block, bk_block_max, bk_step, bk_step_max, bk_steps);
          const double cyc_mean = pf_sum / pf_n, bw_ms = 1e3 * bk_block / pf_n;
          // the tracking thread's cycle by phase (per frame, this window): registration, map update (keyframe map,
          // free space, places, window refinement, rendering), the back end's step (graph_step: snapshot, launch, the
          // wait or the inline step), the viewer output (submaps, poses, free-space results) and the rest
          double kg = 0, kv = 0;
          if (P.kfmap) { const KfStats& K = kmap.stats(); kg = K.tt_graph, kv = K.tt_view; }
          const double ms_reg = 1e3 * (t_reg - pf_t_reg) / pf_n, ms_ins = 1e3 * (t_ins - pf_t_ins) / pf_n;
          const double ms_graph = 1e3 * (kg - pf_kg) / pf_n, ms_view = 1e3 * (kv - pf_kv) / pf_n;
          const double ms_map = std::max(0.0, ms_ins - ms_graph - ms_view);
          pf_t_reg = t_reg, pf_t_ins = t_ins, pf_kg = kg, pf_kv = kv;
          std::string extra;
          char eb[400];
          std::snprintf(eb, sizeof(eb), ",\"ph_reg_ms\":%.2f,\"ph_map_ms\":%.2f,\"ph_back_ms\":%.2f,\"ph_view_ms\":%.2f,"
                        "\"ph_other_ms\":%.2f", ms_reg, ms_map, ms_graph, ms_view,
                        std::max(0.0, cyc_mean - ms_reg - ms_map - ms_graph - ms_view));
          extra += eb;
          std::snprintf(eb, sizeof(eb), ",\"fe_ms\":%.2f,\"bw_ms\":%.2f,\"bw_max_ms\":%.2f,\"bs_ms\":%.2f,\"bs_max_ms\":%.2f,"
                        "\"bs_n\":%d,\"bk\":\"%s\"", std::max(0.0, cyc_mean - bw_ms), bw_ms, 1e3 * bk_block_max,
                        bk_steps ? 1e3 * bk_step / bk_steps : 0.0, 1e3 * bk_step_max, bk_steps,
                        !P.async ? "sync" : "async");
          extra += eb;
          if (use_os) {
            std::snprintf(eb, sizeof(eb), ",\"odom_tau_ms\":%.1f,\"odom_sig_deg\":%.3f,\"odom_extrap_pct\":%.1f",
                          1e3 * tau_est, pf_os_n ? pf_os_sig / pf_os_n * 180 / M_PI : 0.0,
                          pf_os_n ? 100.0 * pf_os_ext / pf_os_n : 0.0);
            extra += eb;
          }
          pf_os_sig = 0, pf_os_n = pf_os_ext = 0;
          evw.printf("{\"e\":\"perf\",\"i\":%d,\"t\":%.3f,\"el\":%.3f,\"n\":%d,\"cyc_ms\":%.2f,\"cyc_max_ms\":%.2f,"
                            "\"budget_ms\":%.2f,\"period_ms\":%.2f,\"arrived\":%d,\"used\":%d,\"dropped\":%d,"
                            "\"lat_s\":%.3f,\"lat_max_s\":%.3f,\"lag_s\":%.3f,\"speed\":%.3f,\"target\":%.3f,\"mode\":\"%s\"%s}\n",
                       i, d.t[i], el_now, pf_n, pf_sum / pf_n, pf_max, budget, 1e3 * sensor_period, arrived, pf_n,
                       pf_dropped, pf_n ? pf_lat_sum / pf_n : 0.0, pf_lat_max, pf_n ? pf_lat_sum / pf_n : 0.0, speed,
                       P.realtime, P.realtime > 0 ? (P.realtime_mode == 0 ? "latest" : P.realtime_mode == 1 ? "queue" : "step") : "free",
                       extra.c_str());
          pf_sum = pf_max = pf_lat_sum = pf_lat_max = 0, pf_n = pf_dropped = 0, pf_last_t = d.t[i], pf_last_wall = el_now;
          pf_last_i = i;
        }
        // the live pose and scan in the global frame: the tracker's local ones composed with the back end's newest
        // correction (the map and the trajectory the viewer draws are global)
        const Pose Cg = P.kfmap ? kmap.correction_now() : Pose{0, 0, 0};
        const Pose eg = comp(Cg, e);
        const double cgc = std::cos(Cg.t), cgs = std::sin(Cg.t);
        std::string sc;  // this scan's points (map frame, cm): the live point cloud
        sc.reserve(scan_xy.size() * 7);
        char nb[32];
        for (size_t q = 0; q < scan_xy.size(); q += 2) {
          const double gx = Cg.x + cgc * scan_xy[q] - cgs * scan_xy[q + 1];
          const double gy = Cg.y + cgs * scan_xy[q] + cgc * scan_xy[q + 1];
          std::snprintf(nb, sizeof(nb), "%s%d,%d", q ? "," : "", (int)std::lround(100 * gx), (int)std::lround(100 * gy));
          sc += nb;
        }
        evw.printf("{\"e\":\"prog\",\"i\":%d,\"t\":%.3f,\"el\":%.2f,\"x\":%.3f,\"y\":%.3f,\"th\":%.4f,\"scan\":[%s]}\n", i,
                     d.t[i], el_now, eg.x, eg.y, eg.t, sc.c_str());
        if (el_now - last_st >= 1.0 && P.kfmap) {
          last_st = el_now;
          const KfStats& K = kmap.stats();
          evw.printf(
                       "{\"e\":\"stats\",\"kf\":%d,\"submaps\":%d,\"loops\":%d,\"cands\":%d,\"rej_score\":%d,"
                       "\"rej_ambiguous\":%d,\"rej_degenerate\":%d,\"degen_kept\":%d,\"big_held\":%d,\"big_confirmed\":%d,"
                       "\"big_rej_nb\":%d,\"places\":%d,\"wide\":%d,\"opts\":%d,\"loop_s\":%.1f,\"opt_s\":%.1f}\n",
                       K.keyframes, K.submaps, K.loops, K.loop_cands, K.rej_score, K.rej_ambiguous, K.rej_degenerate,
                       K.degen_kept, K.big_held, K.big_confirmed, K.big_rej_nb, K.places, K.wide_checks, K.optimisations,
                       K.loop_s, K.opt_s);
        }
      }
    }
    if (!P.control.empty() && P.kfmap && i % 50 == 0) {  // parameters changed while running
      struct stat sb;
      if (stat(P.control.c_str(), &sb) == 0 && (long)sb.st_mtime * 1000000000L + sb.st_mtim.tv_nsec != control_mtime) {
        control_mtime = (long)sb.st_mtime * 1000000000L + sb.st_mtim.tv_nsec;
        if (FILE* fc = std::fopen(P.control.c_str(), "r")) {
          char k[64];
          double v;
          while (std::fscanf(fc, "%63s %lf", k, &v) == 2) {
            const bool ok = kmap.set_param(k, v);
            if (fev) evw.printf("{\"e\":\"param\",\"k\":\"%s\",\"v\":%.6g,\"ok\":%d,\"i\":%d}\n", k, v, (int)ok, i);
          }
          std::fclose(fc);
        }
      }
    }
    if (fcov && o.ncorr > 0 && !mapcov.empty())  // + the map term: mean covariance of the map points the scan hits
      std::fprintf(fcov, "%.6f %.6g %.6g %.6g %.6g %.6g %.6g %.6g %.6g %.6g\n", d.t[i], o.H[0][0], o.H[0][1], o.H[0][2],
                   o.H[1][1], o.H[1][2], o.H[2][2], scov[3] > 0 ? scov[0] / scov[3] : 0.0, scov[3] > 0 ? scov[1] / scov[3] : 0.0,
                   scov[3] > 0 ? scov[2] / scov[3] : 0.0);
    else if (fcov && o.ncorr > 0)
      std::fprintf(fcov, "%.6f %.6g %.6g %.6g %.6g %.6g %.6g\n", d.t[i], o.H[0][0], o.H[0][1], o.H[0][2], o.H[1][1], o.H[1][2],
                   o.H[2][2]);
  }
  if (fcov) std::fclose(fcov);
  if (ll) {
    ll->write(P.lifelong.c_str(), (P.lifelong + ".log").c_str());
    std::fprintf(stderr, "{");
    ll->stats(stderr);
    std::fprintf(stderr, "}\n");
  }
  if (P.loop) backend.finish();
  if (!P.timing.empty()) {
    FILE* ft = std::fopen(P.timing.c_str(), "w");
    for (double v : scan_ms) if (ft) std::fprintf(ft, "%.4f\n", v);
    if (ft) std::fclose(ft);
  }
  if (!P.oracle_out.empty()) {
    FILE* fo = std::fopen(P.oracle_out.c_str(), "w");
    for (int i = 0; fo && i < n; ++i)
      if (std::isfinite(oout[i].x))
        std::fprintf(fo, "%.6f %.9f %.9f 0 0 0 %.12f %.12f\n", d.t[i], oout[i].x, oout[i].y, std::sin(oout[i].t / 2),
                     std::cos(oout[i].t / 2));
    if (fo) std::fclose(fo);
  }
  if (P.loop && !P.dump_graph.empty()) {
    FILE* fd2 = std::fopen(P.dump_graph.c_str(), "w");
    for (size_t k = 0; fd2 && k < backend.keyframes(); ++k) {
      const KeyFrame& K = backend.keyframe(k);
      std::fprintf(fd2, "K %zu %d %.6f %.6f %.6f %.6f %.6f %.6f\n", k, K.scan, K.local.x, K.local.y, K.local.t, K.global.x,
                   K.global.y, K.global.t);
    }
    for (const GraphEdge& e : backend.edges())
      if (fd2) std::fprintf(fd2, "E %d %d %.6f %.6f %.6f %.6g %.6g %d\n", e.a, e.b, e.z.x, e.z.y, e.z.t, e.wt, e.wr, (int)e.loop);
    if (fd2) std::fclose(fd2);
  }
  const double el = sec(t0, now());
  if (fd) std::fclose(fd);

  auto write = [&](const std::string& path, bool global, const std::vector<Pose>* src = nullptr) {
    FILE* f = std::fopen(path.c_str(), "w");
    if (!f) return false;
    for (int i = 0; i < n; ++i) {
      if (!run_scan[i] || !processed[i]) continue;
      const Pose p = src ? (*src)[i] : global ? backend.global_of(i, out[i]) : out[i];
      std::fprintf(f, "%.6f %.9f %.9f 0 0 0 %.12f %.12f\n", d.t[i], p.x, p.y, std::sin(p.t / 2), std::cos(p.t / 2));
    }
    std::fclose(f);
    return true;
  };
  // --kfmap: every scan re-expressed through its keyframe's final (refined) pose; the online one -> <out>.online.tum
  if (P.kfmap) {
    kmap.finish();
    kmap.viewer_final();
    if (!write(std::string(argv[2]) + ".online.tum", false, &online)) return 1;
    for (int i = 0; i < n; ++i)
      if (scan_kf[i] >= 0) out[i] = comp(kmap.global_pose(scan_kf[i]), scan_rel[i]);
  }
  if (P.kfmap && !P.dump_graph.empty()) {
    FILE* fg = std::fopen(P.dump_graph.c_str(), "w");
    if (fg) {
      kmap.dump_graph(fg);
      for (int i = 0; i < n; ++i)
        if (scan_kf[i] >= 0)  // scan, its keyframe, the scan's pose in the keyframe's frame
          std::fprintf(fg, "S %d %d %.9f %.9f %.9f\n", i, scan_kf[i], scan_rel[i].x, scan_rel[i].y, scan_rel[i].t);
      std::fclose(fg);
    }
  }
  // with --loop the main output is the loop-closed (global) trajectory, the front end's goes to <out>.local.tum
  if (!write(argv[2], P.loop)) return 1;
  if (P.loop && !write(std::string(argv[2]) + ".local.tum", false)) return 1;
  std::string ls;
  if (P.kfmap) {
    const KfStats& K = kmap.stats();
    char kb[400];
    std::snprintf(kb, sizeof(kb),
                  ", \"kf\": %d, \"submaps\": %d, \"submaps_degenerate\": %d, \"refinements\": %d, \"refine_s\": %.2f, "
                  "\"render_s\": %.2f, \"max_kf_correction_cm\": %.2f",
                  K.keyframes, K.submaps, K.submaps_degenerate, K.refinements, K.refine_s, K.render_s,
                  K.max_correction * 100);
    ls += kb;
    if (P.kf_graph) {
      std::snprintf(kb, sizeof(kb),
                    ", \"loop_checks\": %d, \"loop_cands\": %d, \"loops\": %d, \"rej_score\": %d, \"rej_ambiguous\": %d, "
                    "\"rej_degenerate\": %d, \"rej_inlier\": %d, \"rej_consistency\": %d, \"optimisations\": %d, "
                    "\"loop_s\": %.2f, \"opt_s\": %.2f, \"max_opt_correction_cm\": %.1f, \"async_applied\": %d, \"async_skipped\": %d",
                    K.loop_checks, K.loop_cands, K.loops, K.rej_score, K.rej_ambiguous, K.rej_degenerate, K.rej_inlier,
                    K.rej_consistency, K.optimisations, K.loop_s, K.opt_s, K.max_opt_correction * 100, K.async_applied, K.async_skipped);
      ls += kb;
      std::snprintf(kb, sizeof(kb), ", \"loops_by_source\": {\"radius\": %d, \"overlap\": %d, \"place\": %d, \"fixed\": %d, \"sc\": %d}, "
                    "\"sc_queries\": %d, \"cand_sc\": %d", K.loops_src[0], K.loops_src[1], K.loops_src[2], K.loops_src[3],
                    K.loops_src[4], K.sc_queries, K.cand_sc);
      ls += kb;
      std::snprintf(kb, sizeof(kb), ", \"keyframe_time_s\": {\"free_space\": %.2f, \"graph\": %.2f, \"render\": %.2f, \"viewer\": %.2f}",
                    K.tt_fs, K.tt_graph, K.tt_render, K.tt_view);
      ls += kb;
      std::snprintf(kb, sizeof(kb), ", \"fs_classify\": {\"own_s\": %.2f, \"own_n\": %ld, \"cross_s\": %.2f, \"cross_n\": %ld, \"others\": %ld, \"async_jobs\": %ld}",
                    K.fs_own_s, K.fs_own_n, K.fs_cross_s, K.fs_cross_n, K.fs_others, K.fs_async_jobs);
      ls += kb;
      std::snprintf(kb, sizeof(kb), ", \"loop_time_s\": {\"cloud\": %.2f, \"grid\": %.2f, \"blur\": %.2f, \"coarse\": %.2f, "
                    "\"refine\": %.2f}", K.lt_cloud, K.lt_grid, K.lt_blur, K.lt_coarse, K.lt_refine);
      ls += kb;
      if (P.lc_bnb) {
        std::snprintf(kb, sizeof(kb), ", \"bnb\": {\"pyramid_s\": %.2f, \"search_s\": %.2f, \"second_s\": %.2f, \"nodes\": %ld, \"nodes_second\": %ld, "
                      "\"built\": %ld, \"cached\": %ld, \"pyramid_mb_max\": %.1f}",
                      K.lt_pyr, K.lt_bnb, K.lt_bnb2, K.bnb_nodes, K.bnb_nodes2, K.pyr_built, K.pyr_hits, K.pyr_mb_max);
        ls += kb;
      }
      if (P.lc_adapt || P.lc_overlap || P.lc_places || P.lc_sc) {
        std::snprintf(kb, sizeof(kb),
                      ", \"cand_radius\": %d, \"cand_overlap\": %d, \"cand_place\": %d, \"places\": %d, \"wide_checks\": %d, "
                      "\"big_held\": %d, \"big_confirmed\": %d, \"big_expired\": %d, \"big_rej_nb\": %d, \"max_win_t\": %.2f, "
                      "\"max_win_r_deg\": %.1f, \"max_big_t\": %.2f, \"max_big_r_deg\": %.1f",
                      K.cand_radius, K.cand_overlap, K.cand_place, K.places, K.wide_checks, K.big_held, K.big_confirmed, K.big_expired,
                      K.big_rej_nb, K.max_win_t, K.max_win_r * 180 / M_PI, K.max_big_t, K.max_big_r * 180 / M_PI);
        ls += kb;
        std::snprintf(kb, sizeof(kb), ", \"degen_hidden\": %d, \"fs_ghosts\": %ld", K.degen_hidden, K.fs_ghosts);
        ls += kb;
      }
      if (P.lc_keep_degen) {
        std::snprintf(kb, sizeof(kb), ", \"degen_kept\": %d, \"ridge_kept\": %d, \"rej_degen_big\": %d",
                      K.degen_kept, K.ridge_kept, K.rej_degen_big);
        ls += kb;
      }
    }
  }
  if (P.loop) {
    const LoopStats& L = backend.stats();
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  ", \"keyframes\": %zu, \"loop_checks\": %d, \"loop_candidates\": %d, \"loops\": %d, "
                  "\"rej_score\": %d, \"rej_ambiguous\": %d, \"rej_degenerate\": %d, \"rej_inlier\": %d, "
                  "\"rej_consistency\": %d, \"optimisations\": %d, \"loop_search_s\": %.2f, \"opt_s\": %.2f",
                  backend.keyframes(), L.checked, L.candidates, L.accepted, L.rej_score, L.rej_ambiguous,
                  L.rej_degenerate, L.rej_inlier, L.rej_consistency, L.optimisations, L.search_s, L.opt_s);
    ls += buf;
  }
  std::string ps;
  if (P.perturb > 0) {
    ps = ", \"basin\": [";
    for (size_t k = 0; k < pert.size(); ++k)
      for (int mode = 0; mode < 2; ++mode) {
        auto& st = pstat[2 * k + mode];
        auto& v = perr[2 * k + mode];
        std::sort(v.begin(), v.end());
        char buf[256];
        std::snprintf(buf, sizeof(buf), "%s[%.2f, %.1f, %d, %d, %d, %d, %.4f, %.4f]", ps.size() > 12 ? ", " : "",
                      pert[k].first, pert[k].second * 180 / M_PI, mode, st[0], st[2], st[1],
                      v.empty() ? 0.0 : v[v.size() / 2], v.empty() ? 0.0 : v[v.size() * 95 / 100]);
        ps += buf;
      }
    ps += "]";
  }
  {
    char ob[200];
    std::snprintf(ob, sizeof(ob), ", \"bad_fits\": %d, \"frames_dropped\": %d, \"sensor_period_ms\": %.1f, \"shadow_dropped\": %ld, "
                  "\"graze_dropped\": %ld, \"stall_scans\": %d", n_badfit, n_dropped, 1e3 * sensor_period, n_shadow, n_graze,
                  n_stall_scans);
    ls += ob;
    if (P.rot_search > 0) {
      std::snprintf(ob, sizeof(ob), ", \"rot_searches\": %d, \"rot_moved\": %d, \"rot_max_deg\": %.1f", n_rs, n_rs_moved, rs_maxd * 180 / M_PI);
      ls += ob;
    }
  }
  if (P.rescue > 0) {
    char ob[160];
    std::snprintf(ob, sizeof(ob), ", \"rescue_tries\": %d, \"rescued\": %d, \"rescue_max_deg\": %.1f", n_rescue_tries, n_rescued,
                  rescue_max * 180 / M_PI);
    ls += ob;
  }
  if (!ostream.empty() && !use_os) {
    char ob[96];
    std::snprintf(ob, sizeof(ob), ", \"odom_stream_rejected\": %.3f", os_bad_frac);
    ls += ob;
  }
  if (use_os) {
    char ob[320];
    std::snprintf(ob, sizeof(ob), ", \"odom_stream\": %zu, \"odom_tau_s\": %.3f, \"odom_tau_updates\": %d, "
                  "\"odom_extrapolated\": %d, \"odom_gap_max_s\": %.2f, \"odom_sig_rot_max_deg\": %.1f, "
                  "\"odom_late_corrected\": %d, \"odom_late_corr_max_deg\": %.1f",
                  ostream.t.size(), tau_est, tau_updates, os_extrap, os_gap_max, os_sig_rot_max * 180 / M_PI,
                  os_corrected, os_corr_max * 180 / M_PI);
    ls += ob;
  }
  if (P.odom_seed > 0) {
    char ob[120];
    std::snprintf(ob, sizeof(ob), ", \"seed_checks\": %d, \"seed_overruled\": %d", n_seed_checks, n_seed_overruled);
    ls += ob;
  }
  if (P.odom_check > 0) {
    char ob[120];
    std::snprintf(ob, sizeof(ob), ", \"odom_checks\": %d, \"odom_overruled\": %d", n_odom_checks, n_odom_overruled);
    ls += ob;
  }
  std::printf(
      "{\"ms_per_scan\": %.3f, \"registered\": %d, \"corr_mean\": %.0f, \"iters_mean\": %.2f, \"voxels\": %zu, "
      "\"pre_ms\": %.3f, \"reg_ms\": %.3f, \"insert_ms\": %.3f, \"crop_ms\": %.3f, \"lines_per_scan\": %.0f, "
      "\"noise\": %.4f, \"scan_noise\": %.4f, \"fallbacks\": %d, \"gicp_scans\": %d, \"cal_scale\": %.4f, "
      "\"cal_bias\": %.5f, \"cal_updates\": %d, \"matcher\": \"%s\", \"solver\": \"%s\", \"degen_remap\": %.3f%s%s%s}\n",
      1e3 * el / n, n_reg, n_reg ? sum_corr / n_reg : 0.0, n_reg ? sum_iter / n_reg : 0.0, map.size(),
      1e3 * t_pre / n, 1e3 * t_reg / n, 1e3 * t_ins / n, 1e3 * t_crop / n,
      static_cast<double>(map.lines_built) / n, noise_ema, scan_noise, n_fallback, n_gicp_scans, cal_scale, cal_bias, cal_n,
      MT->name(), P.solver == 2 ? "ceres" : P.solver == 1 ? "lm-pcg" : "gn-pcg", P.degen_remap, MT->stats().c_str(), ps.c_str(),
      ls.c_str());
  if (fev) {  // the same summary as the last event; the final poses after the run's last optimisation
    evw.printf("{\"e\":\"end\",\"el\":%.2f,\"out\":\"%s\"}\n", el, argv[2]);
    evw.close();
    std::fprintf(stderr, "events: writer busy %.1f s, queue at most %zu, %ld submap re-sends coalesced\n", evw.busy_s(),
                 evw.max_queue(), evw.coalesced());
    std::fclose(fev);
  }
  return 0;
}
