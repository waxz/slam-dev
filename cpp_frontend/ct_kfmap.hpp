// Keyframe / submap map with regret, for ct_frontend (included inside its anonymous namespace, after
// register_scan). No dependencies.
//
// The voxel map of the front end is a one-way fusion: a scan written at a wrong pose stays wrong. Here the map is
// re-renderable instead:
//   keyframes  every kf_dist / kf_ang / kf_time; each keeps its deskewed points in its own frame, its pose estimate
//              and the information of its registration
//   submaps    consecutive keyframes. A new submap starts when the current one is long (max_dist, max_kf) or when
//              the degeneracy state of the scans changes (entering or leaving a weakly constrained stretch), so an
//              uncertain stretch is its own piece: it does not mix into the well-constrained ones, and a global
//              optimiser can later move it rigidly
//   rendering  the local map the front end matches against = keyframes of the current and previous submap within
//              crop radius, placed at their CURRENT poses; re-rendered whenever poses change
//   regret     after each keyframe, the last `win` keyframes are re-registered, each against the map rendered from
//              all the others (leave-one-out), and their poses re-solved jointly with the front end's relative
//              motions as odometry edges. A keyframe from a degenerate scan has little information along its weak
//              direction, so its neighbours correct it there; the map is then re-rendered (the corrupted write is
//              undone) and the correction of the newest keyframe is handed back to the tracker.

struct KfParams {
  double kf_dist = 0.25, kf_ang = 0.087, kf_time = 0.5;
  double max_dist = 6.0;
  int max_kf = 60, win = 8, refine_iters = 2;
  int render_submaps = 2;  // the local map = keyframes of the last render_submaps submaps
  double unc_ref = 0;      // >0: render each keyframe with weight 1 / (1 + U_rel / unc_ref^2), U_rel its pose variance
                           // relative to the newest keyframe (memory is kept only where it is trustworthy)
  double degen_ratio = 0.15;  // a keyframe is "degenerate" below this translation information ratio
  int degen_switch = 3;       // consecutive keyframes in the other state before a new submap starts
  double sig_t = 0.01, sig_tk = 0.02, sig_r = 0.002, sig_rk = 0.02;  // relative-motion edges (+ k x step)
  // submaps as pose-graph nodes (global regret)
  bool graph = false;
  double g_sig_t = 0.005, g_sig_tk = 0.005, g_sig_r = 0.001, g_sig_rk = 0.001;  // keyframe -> submap origin (+ k x m)
  // >0: chain edges' heading sigma also grows with the turning between their keyframes (rad per rad turned, in
  // quadrature): the front end's heading errors happen in turns (odometry timing jitter, lost basins), so a heading
  // correction belongs there, not spread over the straight corridors (which bends them)
  double g_sig_turn = 0;
  // 1: corridor-aware loop checks. A match is a corridor match when the matched line normals (not the regularised
  // GICP information, whose floor hides a corridor at ~3 cm noise) leave a weak direction; its edge carries no
  // information along the corridor; a big corridor correction is held and paired like any big match instead of being
  // rejected, using only its across-corridor offset and heading (for the neighbourhood check and the agreement test)
  int lc_pair_info = 0;
  // 1: free space (--free-space). Each submap keeps a grid (fs_res, its origin's frame) of the beams of its keyframes:
  // cells a beam passed through ("miss", not the last fs_margin before its return) and cells it ended in ("hit"),
  // counted once per keyframe. A point whose cell was seen through (misses >= fs_min_miss and > fs_ratio x hits) is a
  // ghost: a person who walked by, a scan placed a little wrong. Locally (its own submap's grid) it leaves the local
  // map, the submap's cloud and loop matching; globally, when a submap closes and after each optimisation, the points
  // of overlapping submaps (origins within fs_cross_r) are judged on all their grids together at the current poses, so
  // one submap's clear area removes another's ghosts. The viewer gets the cleaned clouds and each submap's clear area.
  int free_space = 0;
  double fs_res = 0.05, fs_margin = 0.15, fs_ratio = 4.0, fs_cross_r = 25.0;
  // the viewer's global re-judgement after optimisations: at most once every fs_every keyframes (it visits every
  // submap's points against its neighbours' grids; with --async optimisations come often)
  int fs_every = 50;
  int fs_min_miss = 3;
  double lc_sig_t = 0.04, lc_sig_r = 0.0105, lc_cauchy = 2.0;  // loop edges (measured honest sigmas), Cauchy scale
  // loop-edge information: 0 = fixed sigmas above; 1 = the match's GICP Hessian x lc_info_scale (beams are
  // correlated, so the raw Hessian is overconfident; the scale is calibrated by NEES against truth in simulation)
  int lc_info = 0;
  double lc_info_scale = 1.0;
  double lc_floor_t = 0.0, lc_floor_r = 0.0;  // Sigma = (scale H)^-1 + diag(floor_t^2, floor_t^2, floor_r^2)
  int lc_every = 3, lc_max_cand = 3, lc_query_kf = 4, opt_every = 10, gn_iters = 5;
  double lc_radius = 6.0, lc_min_age = 30.0, lc_win_t = 1.0, lc_win_r = 0.17, lc_step_t = 0.05, lc_step_r = 0.0087;
  double lc_min_score = 0.55, lc_max_second = 0.9, lc_min_tratio = 0.1, lc_min_inlier = 0.5;
  // adaptive loop search (--lc-adaptive; off: the fixed search above, unchanged). The trajectory's uncertainty between
  // an old submap and the current keyframe (along the chain, or through one accepted loop that ties them closer)
  // sets the candidate radius and the matching window (u_k sigma); candidates also come from overlap (the trajectory
  // passes near the submap's keyframes, or the current scans fall on its footprint) and from places (intersections,
  // turns: a rotation-invariant descriptor matched against every older place, gated by the uncertainty). A match
  // that moves the trajectory by more than big_t / big_r is held until a second match agrees on the same
  // correction; then it is trusted: no robust kernel, its correction spread along the chain before optimising.
  bool lc_adapt = false, lc_overlap = false, lc_places = false;
  double u_th_rw = 0.012;   // heading random walk, rad / sqrt(m), x sqrt(0.15 / tratio) in degenerate stretches
  double u_th_turn = 0.05;  // heading sigma per radian of a turn (a turn's error grows with the turn)
  double u_k = 3.0;         // windows and radius at u_k sigma
  double lc_radius_max = 40.0, lc_win_t_max = 12.0, lc_win_r_max = 0.7;
  int lc_max_cand_adapt = 4, wide_recheck_kf = 15;  // a submap is searched with a wide window at most every N keyframes
  double ov_dist = 3.0, ov_min = 0.3, ov_cell = 0.5;  // overlap: trajectory within ov_dist, or this fraction on the footprint
  double pl_turn = 0.6, pl_turn_dist = 4.0, pl_gap = 3.0, pl_open = 4.0;  // places: a turn within dist; spacing; openings
  // loop candidate detectors (--lc-detectors): radius (submap origins within the uncertainty-scaled radius), overlap,
  // place (lc_overlap / lc_places above), sc: Scan Context (Kim and Kim, IROS 2018), our own implementation for planar
  // scans: a binary ring x sector occupancy of the last sc_back metres of path within sc_rmax, retrieved by ring key
  // (rotation invariant), aligned by sector key, scored by 1 - mean column cosine; candidates below sc_thr are
  // verified like a place (a wide search around the matched keyframe's pose turned by the descriptor's yaw)
  bool lc_radius_src = true, lc_sc = false;
  double sc_rmax = 12.0, sc_back = 8.0, sc_thr = 0.35, sc_win_t = 3.0, sc_win_r = 0.21;
  int sc_knn = 10, sc_max_cand = 2, sc_gate = 1;
  // 1: local submap merging for loop matching. A submap's matching cloud = its own points + the previous submap's
  // points visible from its keyframes (rays cast through the previous submap's occupancy, first hit kept): a 180-degree
  // sensor's short submap is completed with what it would have seen behind it, occluded and back-side walls left out
  int lc_merge = 0;
  // 1: a held big correction is also confirmed by a match against another submap or one seen after turning > 30
  // degrees (not only by submaps two apart or after 3 m of path: a robot standing at a junction never moves 3 m)
  int lc_indep = 0;
  double pl_min_sim = 0.6, pl_win_t = 2.5, pl_win_r = 0.17;  // place candidates: descriptor score; window around the place
  int pl_max_cand = 3;
  double big_t = 0.6, big_r = 0.087;          // a correction beyond these needs a second agreeing match
  double agree_t = 0.5, agree_r = 0.052;      // two corrections agree within these
  int agree_kf = 90;                          // a held match waits this many keyframes for its second
  double wide_min_score = 0.6, wide_max_second = 0.85;
  // a big correction must explain the neighbourhood: the recent stretch (stretch_m of path) placed on the older map
  // fits it better with the correction than without (by nb_gain) and well (nb_min), on 0.1 m cells
  double stretch_m = 15.0, nb_min = 0.45, nb_gain = 0.15;
  // a submap is a loop candidate once it is lc_min_age old OR lc_min_path of travel lies between its last keyframe
  // and now: an out-and-back (a dead-end corridor, a U-turn) revisits within seconds, and the turn's heading error is
  // exactly what that revisit should correct
  double lc_min_path = 15.0;
  // corridor matches (--lc-degenerate): a match that pins the pose only sideways and in heading (the score a ridge
  // along the corridor; a low translation information ratio) is kept instead of rejected, weighted by its own
  // Hessian x lc_degen_scale (strong across the corridor and in heading, weak along it); never a big correction
  bool lc_keep_degen = false;
  double lc_degen_scale = 0.034;
  // free-side matching (--lc-free-side): every keyframe point carries its wall's normal, pointing to the side the
  // sensor saw it from (the free side). The loop match and the neighbourhood check pair points only with map points
  // whose free side faces the same way (4 orientation channels of 90 degrees): a wall seen from the other side (the
  // opposite wall of a corridor, one width away) no longer scores
  bool lc_free_side = false;
  // --lc-bnb: the wide loop search by branch and bound over max-pooled grid pyramids (cached per submap) instead of
  // the coarse sweep on a blurred grid and its refined peaks: the best pose on the fine lattice, exhaustively
  bool lc_bnb = false;
  double lc_bnb_cache_mb = 256;
  int lc_bnb_levels = 7;
  int lc_async_batch = 8;  // --async: at most this many waiting keyframes per job, the newest (0: all)  // the pyramid's depth cap: top cells 2^7 x 5 cm = 6.4 m; wider windows start from several  // the cached pyramids' memory budget (least recently used dropped first)
  double anchor_w = 1e10;  // the first submap origin is fixed (gauge)
  // --solver: the pose-graph solver. 0 gn-pcg: Gauss-Newton, each step by block-Jacobi preconditioned conjugate
  // gradients (the default without Ceres). 1 lm-pcg: Levenberg-Marquardt (Marquardt damping, steps accepted only when the robust cost
  // falls) on the same linear solver. 2 ceres: Ceres, sparse Cholesky or CGNR (built with -DWITH_CERES=ON; then the default).
  // All three minimise the same graph: edges with their information, Cauchy-weighted untrusted loops, unary factors
#ifdef CT_WITH_CERES
  int solver = 2;  // the default where Ceres is built in
#else
  int solver = 0;
#endif
  bool async = false;  // the back end on its own thread (the same result as synchronous; the tracker never waits)
  bool omp = true;     // OpenMP in the correlative loop search
  int map_opt = 0;         // >0: map optimisation passes after the run (multi-view alignment against all keyframes)
  double map_opt_info = 0.1;  // scale of the GICP information of the unary map observations
  // sub-map alignment after the run (--sub-align N; GLIM's global matching-cost factors, in 2-D): every pair of
  // submaps that overlap at the current poses is registered (the source's points against the target's lines, never
  // its own), and the result enters the graph as an untrusted loop edge between their origins (its full information,
  // Cauchy kernel), next to the chain and the verified loops; N passes, each re-registering every pair from the poses
  // the last one left (the costs follow the geometry). Submaps stay rigid between their origins' edges.
  int sub_align = 0;
  double sa_overlap = 0.2;                  // the source's points on the target's footprint (0.5 m cells), at least
  double sa_info = 1.0;                     // x the registration's information (reg() keeps about 1 beam in 10)
  double sa_max_t = 0.3, sa_max_r = 0.052;  // a pair the registration moves further is another basin: no edge
  int sa_adjacent = 1;                      // 0: consecutive submaps (already tied by the chain) are not paired
  int sa_stride = 2;                        // the source's points: every n-th
  std::string sa_dump;  // a file: every pair edge of the last pass (origins' stamps, measurement, information, normals ratio)
  int sa_corridor = 0;  // 1: a pair whose matched normals leave a weak direction (ratio < lc_min_tratio, as the loop
                        // matcher's normals-only test) keeps no information along it (H <- Q H Q, as corridor loops)
};

struct KfRec {
  int scan;
  double t;
  Pose pose;  // current estimate (front-end frame)
  std::vector<float> px, py;
  std::vector<float> na;  // free-side matching: each point's wall normal, toward the sensor (radians, keyframe frame)
  std::vector<uint8_t> gh;  // --free-space: 1 a ghost (later beams of its own submap see through it), else 0 (sized as px)
  // the same judged on the overlapping submaps' grids too, at the current poses: for display only. Before a loop is
  // closed the poses are off, other submaps' beams cross this one's real walls, and SLAM must keep them to match
  std::vector<uint8_t> gx;
  double tratio;
  int submap;
  double ucum;  // accumulated relative-pose variance from the first keyframe up to this one (m^2)
  double path = 0, uth = 0;  // path length (m) and accumulated heading variance (rad^2) up to this keyframe
  double turn = 0;           // accumulated |heading change| (rad) up to this keyframe
};

struct GEdge {
  int a, b;  // keyframe indices (a: submap origin or older keyframe)
  Pose z;    // pose of b in a's frame
  double wt, wr;
  bool loop;
  bool full = false;     // full 3x3 information W (x, y, theta in a's frame) instead of diag(wt, wt, wr)
  bool trusted = false;  // a big loop confirmed by a second match: no robust kernel
  bool degen = false;    // a corridor match: informative across the corridor and in heading only
  double axis = 0;       // its corridor direction (radians, in a's frame)
  double W[9] = {};      // used when full
  double Hraw[9] = {};   // loop edges: the match Hessian before scaling (diagnosis, --dump-graph)
  double tr = 0, trn = 0;  // loop edges: the translation information ratio (GICP metric) and from line normals only
};

struct KfStats {
  int loop_checks = 0, loop_cands = 0, loops = 0, rej_score = 0, rej_ambiguous = 0, rej_degenerate = 0,
      rej_inlier = 0, rej_consistency = 0, optimisations = 0;
  long fs_ghosts = 0;  // --free-space: points judged ghosts (the latest classification)
  double loop_s = 0, opt_s = 0, max_opt_correction = 0, map_opt_s = 0;
  // loop search time split (s): submap clouds, likelihood grids, blurred grids (wide), coarse sweeps, refinement
  double lt_cloud = 0, lt_grid = 0, lt_blur = 0, lt_coarse = 0, lt_refine = 0;
  double lt_pyr = 0, lt_bnb = 0;  // --lc-bnb: pyramid builds, branch and bound
  long bnb_nodes = 0, bnb_nodes2 = 0, pyr_built = 0, pyr_hits = 0;
  double lt_bnb2 = 0, pyr_mb_max = 0;
  // tracking-thread time per keyframe stage (s): free-space insert, graph step, local map render, viewer events
  double tt_fs = 0, tt_graph = 0, tt_render = 0, tt_view = 0;
  double fs_cross_s = 0, fs_own_s = 0;
  long fs_cross_n = 0, fs_own_n = 0, fs_others = 0, fs_async_jobs = 0;  // of lt_bnb: the second (ambiguity) search
  int map_opt_passes = 0, async_applied = 0, async_skipped = 0;
  int sa_passes = 0, sa_pairs = 0, sa_edges = 0, sa_rej_move = 0, sa_rej_reg = 0, sa_corridor = 0;  // --sub-align (summed over passes)
  double sa_s = 0, sa_move_sum = 0;
  int keyframes = 0, submaps = 0, refinements = 0, renders = 0, submaps_degenerate = 0;
  // adaptive search: candidates by source, places, wide searches, big corrections held / confirmed, widest window
  int loops_src[5] = {0, 0, 0, 0, 0};  // accepted loops by candidate source (radius, overlap, place, fixed, sc)
  int cand_radius = 0, cand_overlap = 0, cand_place = 0, cand_sc = 0, sc_queries = 0, places = 0, wide_checks = 0, big_held = 0, big_confirmed = 0,
      big_expired = 0, big_rej_nb = 0, degen_hidden = 0, degen_kept = 0, ridge_kept = 0, rej_degen_big = 0;
  double max_win_t = 0, max_win_r = 0, max_big_t = 0, max_big_r = 0;
  double refine_s = 0, render_s = 0, max_correction = 0;
};

// --async: loop events found on the worker thread are collected here and written by the tracking thread
inline thread_local std::string* kf_ev_buf = nullptr;

class KeyframeMap {
 public:
  KeyframeMap(const KfParams& kp, const Params& fp) : kp_(kp), fp_(fp), vm_(fp), tmp_(fp), wtmp_(fp) {}
  ~KeyframeMap() { bk_join(); }

  VoxelMap& map() { return vm_; }

  // ---- the live viewer (slam_viewer): events as JSON lines, parameters changed while running ----------------------
  void set_events(FILE* f, EvWriter* w) { ev_ = f, evw_ = w; }
  void viewer_final() {  // after finish(): every submap (the last one too) and the final poses
    if (!ev_) return;
    fs_wait();
    if (kp_.free_space) fs_global();  // the final poses: every submap judged on all its neighbours' grids
    // every submap re-sent: optimisation (loops, --map-opt) moved keyframes inside closed submaps since they were sent
    for (int sm = 0; sm < ev_closed_; ++sm) ev_submap(sm);
    for (; ev_closed_ < (int)starts_.size(); ++ev_closed_) ev_submap(ev_closed_);
    ev_poses(true);
  }
  // a parameter by name (the adaptive search's and the loop checks'); false: not one of them
  bool set_param(const std::string& k, double v) {
    static const std::pair<const char*, double KfParams::*> dbl[] = {
        {"lc_radius", &KfParams::lc_radius}, {"lc_radius_max", &KfParams::lc_radius_max},
        {"lc_win_t", &KfParams::lc_win_t}, {"lc_win_r", &KfParams::lc_win_r},
        {"lc_win_t_max", &KfParams::lc_win_t_max}, {"lc_win_r_max", &KfParams::lc_win_r_max},
        {"lc_min_age", &KfParams::lc_min_age}, {"lc_min_path", &KfParams::lc_min_path},
        {"lc_min_score", &KfParams::lc_min_score}, {"lc_max_second", &KfParams::lc_max_second},
        {"lc_min_tratio", &KfParams::lc_min_tratio}, {"lc_min_inlier", &KfParams::lc_min_inlier},
        {"wide_min_score", &KfParams::wide_min_score}, {"wide_max_second", &KfParams::wide_max_second},
        {"u_th_rw", &KfParams::u_th_rw}, {"u_th_turn", &KfParams::u_th_turn}, {"u_k", &KfParams::u_k},
        {"big_t", &KfParams::big_t}, {"big_r", &KfParams::big_r}, {"agree_t", &KfParams::agree_t},
        {"agree_r", &KfParams::agree_r}, {"nb_min", &KfParams::nb_min}, {"nb_gain", &KfParams::nb_gain},
        {"stretch_m", &KfParams::stretch_m}, {"ov_dist", &KfParams::ov_dist}, {"ov_min", &KfParams::ov_min},
        {"pl_min_sim", &KfParams::pl_min_sim}, {"pl_win_t", &KfParams::pl_win_t}, {"pl_win_r", &KfParams::pl_win_r},
        {"lc_degen_scale", &KfParams::lc_degen_scale}, {"lc_sig_t", &KfParams::lc_sig_t},
        {"lc_sig_r", &KfParams::lc_sig_r}, {"lc_cauchy", &KfParams::lc_cauchy}, {"g_sig_turn", &KfParams::g_sig_turn},
        {"lc_bnb_cache_mb", &KfParams::lc_bnb_cache_mb},
        {"sc_rmax", &KfParams::sc_rmax}, {"sc_back", &KfParams::sc_back}, {"sc_thr", &KfParams::sc_thr},
        {"sc_win_t", &KfParams::sc_win_t}, {"sc_win_r", &KfParams::sc_win_r}};
    static const std::pair<const char*, int KfParams::*> ints[] = {
        {"lc_every", &KfParams::lc_every}, {"lc_max_cand", &KfParams::lc_max_cand},
        {"lc_max_cand_adapt", &KfParams::lc_max_cand_adapt}, {"wide_recheck_kf", &KfParams::wide_recheck_kf},
        {"agree_kf", &KfParams::agree_kf}, {"lc_pair_info", &KfParams::lc_pair_info}, {"free_space", &KfParams::free_space},
        {"fs_min_miss", &KfParams::fs_min_miss}, {"lc_async_batch", &KfParams::lc_async_batch}, {"lc_bnb_levels", &KfParams::lc_bnb_levels}, {"lc_merge", &KfParams::lc_merge}, {"lc_indep", &KfParams::lc_indep}, {"sc_knn", &KfParams::sc_knn}, {"sc_max_cand", &KfParams::sc_max_cand},
        {"sc_gate", &KfParams::sc_gate}, {"solver", &KfParams::solver}, {"fs_every", &KfParams::fs_every}, {"pl_max_cand", &KfParams::pl_max_cand}, {"opt_every", &KfParams::opt_every}};
    static const std::pair<const char*, bool KfParams::*> bools[] = {
        {"lc_adapt", &KfParams::lc_adapt}, {"lc_overlap", &KfParams::lc_overlap}, {"lc_places", &KfParams::lc_places},
        {"lc_keep_degen", &KfParams::lc_keep_degen}, {"lc_free_side", &KfParams::lc_free_side}, {"lc_bnb", &KfParams::lc_bnb},
        {"lc_radius_src", &KfParams::lc_radius_src}, {"lc_sc", &KfParams::lc_sc}};
    for (const auto& [n, m] : dbl)
      if (k == n) { kp_.*m = v; return true; }
    for (const auto& [n, m] : ints)
      if (k == n) { kp_.*m = std::max(1, (int)std::lround(v)); return true; }
    for (const auto& [n, m] : bools)
      if (k == n) { kp_.*m = v != 0; return true; }
    return false;
  }
  // every tunable parameter and its value, for the viewer's panel
  std::string params_json() const {
    std::string o = "{";
    char b[96];
    auto add = [&](const char* n, double v) { std::snprintf(b, sizeof(b), "%s\"%s\":%.6g", o.size() > 1 ? "," : "", n, v); o += b; };
    add("lc_radius", kp_.lc_radius), add("lc_radius_max", kp_.lc_radius_max), add("lc_win_t", kp_.lc_win_t);
    add("lc_win_r", kp_.lc_win_r), add("lc_win_t_max", kp_.lc_win_t_max), add("lc_win_r_max", kp_.lc_win_r_max);
    add("lc_min_age", kp_.lc_min_age), add("lc_min_path", kp_.lc_min_path), add("lc_min_score", kp_.lc_min_score);
    add("lc_max_second", kp_.lc_max_second), add("lc_min_tratio", kp_.lc_min_tratio), add("lc_min_inlier", kp_.lc_min_inlier);
    add("wide_min_score", kp_.wide_min_score), add("wide_max_second", kp_.wide_max_second), add("u_th_rw", kp_.u_th_rw);
    add("u_th_turn", kp_.u_th_turn), add("u_k", kp_.u_k), add("big_t", kp_.big_t), add("big_r", kp_.big_r);
    add("agree_t", kp_.agree_t), add("agree_r", kp_.agree_r), add("nb_min", kp_.nb_min), add("nb_gain", kp_.nb_gain);
    add("stretch_m", kp_.stretch_m), add("ov_dist", kp_.ov_dist), add("ov_min", kp_.ov_min), add("pl_min_sim", kp_.pl_min_sim);
    add("pl_win_t", kp_.pl_win_t), add("pl_win_r", kp_.pl_win_r), add("lc_degen_scale", kp_.lc_degen_scale);
    add("lc_sig_t", kp_.lc_sig_t), add("lc_sig_r", kp_.lc_sig_r), add("lc_cauchy", kp_.lc_cauchy), add("g_sig_turn", kp_.g_sig_turn);
    add("lc_every", kp_.lc_every), add("lc_max_cand", kp_.lc_max_cand), add("lc_max_cand_adapt", kp_.lc_max_cand_adapt);
    add("wide_recheck_kf", kp_.wide_recheck_kf), add("agree_kf", kp_.agree_kf), add("pl_max_cand", kp_.pl_max_cand);
    add("opt_every", kp_.opt_every), add("lc_adapt", kp_.lc_adapt), add("lc_overlap", kp_.lc_overlap);
    add("lc_places", kp_.lc_places), add("lc_keep_degen", kp_.lc_keep_degen), add("lc_free_side", kp_.lc_free_side);
    return o + "}";
  }
  const KfStats& stats() const { return st_; }
  size_t size() const { return kf_.size(); }

  // the final graph for map-uncertainty estimation (map_uncertainty.py): keyframes "K k scan t x y th", edges
  // "E a b zx zy zt wt wr loop" with the weights the optimiser used at the solution (Cauchy-scaled loop edges)
  void dump_graph(FILE* f) const {
    for (size_t k = 0; k < kf_.size(); ++k) {  // the global poses (the graph's frame)
      const Pose G = global_pose(k);
      std::fprintf(f, "K %zu %d %.6f %.9f %.9f %.9f\n", k, kf_[k].scan, kf_[k].t, G.x, G.y, G.t);
    }
    for (const GEdge& e : gedges_) {
      if (e.a >= (int)kf_.size() || e.b >= (int)kf_.size()) continue;
      double W[9] = {e.wt, 0, 0, 0, e.wt, 0, 0, 0, e.wr};
      if (e.full)
        for (int q = 0; q < 9; ++q) W[q] = e.W[q];
      double sc = 1.0;
      if (e.loop) {
        const Pose A = global_pose(e.a), B = global_pose(e.b);
        const double c = std::cos(A.t), s = std::sin(A.t), dx = B.x - A.x, dy = B.y - A.y;
        const double r[3] = {c * dx + s * dy - e.z.x, -s * dx + c * dy - e.z.y, wrap(B.t - A.t - e.z.t)};
        double chi2 = 0;
        for (int a = 0; a < 3; ++a)
          for (int b = 0; b < 3; ++b) chi2 += r[a] * W[3 * a + b] * r[b];
        sc = 1.0 / (1.0 + chi2 / (kp_.lc_cauchy * kp_.lc_cauchy));
      }
      // E a b zx zy zt wt wr loop | W (9, effective: Cauchy-scaled) | raw match Hessian (9, loop edges)
      std::fprintf(f, "E %d %d %.9f %.9f %.9f %.6g %.6g %d", e.a, e.b, e.z.x, e.z.y, e.z.t, e.wt * sc, e.wr * sc,
                   (int)e.loop);
      for (int q = 0; q < 9; ++q) std::fprintf(f, " %.6g", W[q] * sc);
      for (int q = 0; q < 9; ++q) std::fprintf(f, " %.6g", e.Hraw[q]);
      // | the Cauchy scale applied (W / sc: the edge's own information), trusted, corridor match and its axis
      std::fprintf(f, " %.6g %d %d %.6f\n", sc, (int)e.trusted, (int)e.degen, e.axis);
    }
  }
  const KfRec& keyframe(size_t k) const { return kf_[k]; }
  // keyframe k's global pose: its pose (--decouple: the back end's correction composed with its local pose)
  Pose global_pose(size_t k) const { return comp(dcor(k), kf_[k].pose); }
  // the newest correction the back end has delivered (local -> global, for the robot now): what the tracker composes
  // with its local pose for every output (live pose and scan, the online trajectory)
  Pose correction_now() const { return dcor(kf_.empty() ? 0 : kf_.size() - 1); }

  bool wants(double t, const Pose& p) const {
    if (kf_.empty()) return true;
    const KfRec& k = kf_.back();
    return std::hypot(p.x - k.pose.x, p.y - k.pose.y) > kp_.kf_dist || std::fabs(wrap(p.t - k.pose.t)) > kp_.kf_ang ||
           t - k.t > kp_.kf_time;
  }

  // wx, wy: deskewed points in the front-end frame. Returns the correction (new pose of the newest keyframe in the
  // frame of its old pose) to apply to the tracker state.
  Pose add(int scan, double t, const Pose& pose, const std::vector<float>& wx, const std::vector<float>& wy,
           double tratio) {
    KfRec k;
    k.scan = scan;
    k.t = t;
    k.pose = pose;
    k.tratio = tratio;
    const Pose il = inv(pose);
    const double c = std::cos(il.t), s = std::sin(il.t);
    for (size_t j = 0; j < wx.size(); ++j) {
      k.px.push_back(static_cast<float>(il.x + c * wx[j] - s * wy[j]));
      k.py.push_back(static_cast<float>(il.y + s * wx[j] + c * wy[j]));
    }
    if (kp_.lc_free_side) normals_of(k);
    // adaptive submaps
    const bool degen = tratio < kp_.degen_ratio;
    bool fresh = kf_.empty() || seg_break_;
    if (!fresh) {
      const KfRec& first = kf_[sub_first_];
      fresh = std::hypot(pose.x - first.pose.x, pose.y - first.pose.y) > kp_.max_dist ||
              (int)kf_.size() - sub_first_ >= kp_.max_kf;
      run_ = (degen != sub_degen_) ? run_ + 1 : 0;
      if (run_ >= kp_.degen_switch) fresh = true;
    }
    if (fresh) {
      starts_.push_back((int)kf_.size());
      prev_first_ = kf_.empty() ? 0 : sub_first_;
      sub_first_ = (int)kf_.size();
      sub_degen_ = degen;
      run_ = 0;
      st_.submaps++;
      st_.submaps_degenerate += degen;
    }
    k.submap = st_.submaps - 1;
    {
      // relative-pose variance added by this keyframe step: small when the scan was well constrained, larger
      // (odometry-like) when it was degenerate
      double step = 0;
      if (!kf_.empty()) step = seg_break_ ? seg_gap_ : std::hypot(pose.x - kf_.back().pose.x, pose.y - kf_.back().pose.y);
      const double var = 0.002 * 0.002 + (0.01 * step) * (0.01 * step) * (0.15 / std::max(tratio, 0.01));
      k.ucum = (kf_.empty() ? 0.0 : kf_.back().ucum) + var;
    }
    {
      // heading uncertainty: a random walk along the path (larger where the scans are degenerate) and, per turn, an
      // error that grows with the whole turn (sharp turns at intersections are where the heading goes wrong)
      double step = 0, dth = 0;
      if (!kf_.empty() && seg_break_) step = seg_gap_;  // across a gap: its odometry path, no turn known
      else if (!kf_.empty()) {
        step = std::hypot(pose.x - kf_.back().pose.x, pose.y - kf_.back().pose.y);
        dth = wrap(pose.t - kf_.back().pose.t);
      }
      const double f = std::min(std::max(0.15 / std::max(tratio, 0.01), 1.0), 10.0);
      double var = kp_.u_th_rw * kp_.u_th_rw * step * f;
      if (std::fabs(dth) > 0.02) since_turn_ = 0;
      else since_turn_ += step;
      if (since_turn_ > 1.0) turn_acc_ = 0;  // 1 m straight: the turn is over
      const double was = turn_acc_ * turn_acc_;
      turn_acc_ += std::fabs(dth);
      var += kp_.u_th_turn * kp_.u_th_turn * (turn_acc_ * turn_acc_ - was);
      k.path = (kf_.empty() ? 0.0 : kf_.back().path) + step;
      k.turn = (kf_.empty() ? 0.0 : kf_.back().turn) + std::fabs(dth);
      k.uth = (kf_.empty() ? 0.0 : kf_.back().uth) + var;
    }
    kf_.push_back(std::move(k));
    kf_.back().gh.assign(kf_.back().px.size(), 0);
    kf_.back().gx.assign(kf_.back().px.size(), 0);
    if (seg_break_) seg_kf_ = (int)kf_.size() - 1, seg_break_ = false;
    using clk = std::chrono::steady_clock;
    auto lap = [t = clk::now()](double& acc) mutable {
      const auto n = clk::now();
      acc += std::chrono::duration<double>(n - t).count();
      t = n;
    };
    double skip = 0;
    if (kp_.free_space) fs_insert((int)kf_.size() - 1);
    lap(st_.tt_fs);
    st_.keyframes++;
    if (kp_.lc_places) detect_place();
    const Pose before = kf_.back().pose;
    if (kp_.win > 1 && (int)kf_.size() > 2) refine();
    lap(skip);
    if (kp_.graph) graph_step();
    lap(st_.tt_graph);
    render(kf_.back().pose);
    lap(st_.tt_render);
    if (ev_) viewer_tick();
    lap(st_.tt_view);
    const Pose after = kf_.back().pose;
    const Pose corr = comp(after, inv(before));
    st_.max_correction = std::max(st_.max_correction, std::hypot(after.x - before.x, after.y - before.y));
    return corr;
  }

  void begin_segment(double gap_path) { seg_break_ = true, seg_gap_ = gap_path; }

  // ---- free space (--free-space) -----------------------------------------------------------------------------------
  using FsGrid = std::unordered_map<int64_t, uint32_t>;  // cell -> hits (low 16 bits) | misses (high 16)
  static int64_t fs_key(int ix, int iy) { return ((int64_t)(uint32_t)ix << 32) | (uint32_t)iy; }
  int fs_cell(double v) const { return (int)std::floor(v / kp_.fs_res); }
  // keyframe k's beams into its submap's grid (from the sensor at k's pose, in the submap origin's frame)
  void fs_insert(int k) {
    const KfRec& K = kf_[k];
    const int sm = K.submap;
    if ((int)fs_.size() <= sm) fs_.resize(sm + 1), fs_box_.resize(sm + 1, {1e18, 1e18, -1e18, -1e18});
    FsGrid& G = fs_[sm];
    std::array<double, 4>& bx = fs_box_[sm];
    const Pose T = comp(inv(kf_[starts_[sm]].pose), K.pose);
    const double c = std::cos(T.t), s = std::sin(T.t), step = 0.5 * kp_.fs_res;
    fs_miss_.clear(), fs_hit_.clear();
    for (size_t j = 0; j < K.px.size(); ++j) {
      const double ex = T.x + c * K.px[j] - s * K.py[j], ey = T.y + s * K.px[j] + c * K.py[j];
      const double dx = ex - T.x, dy = ey - T.y, L = std::hypot(dx, dy);
      bx[0] = std::min({bx[0], ex, T.x}), bx[1] = std::min({bx[1], ey, T.y});
      bx[2] = std::max({bx[2], ex, T.x}), bx[3] = std::max({bx[3], ey, T.y});
      fs_hit_.push_back(fs_key(fs_cell(ex), fs_cell(ey)));
      for (double q = 0.1; q < L - kp_.fs_margin; q += step)
        fs_miss_.push_back(fs_key(fs_cell(T.x + dx * q / L), fs_cell(T.y + dy * q / L)));
    }
    for (auto* v : {&fs_miss_, &fs_hit_}) {  // once per keyframe and cell
      std::sort(v->begin(), v->end());
      v->erase(std::unique(v->begin(), v->end()), v->end());
    }
    for (int64_t q : fs_miss_) G[q] += 1u << 16;
    for (int64_t q : fs_hit_) G[q] += 1u;
    fs_classify(sm, false);  // its own points, its own grid
    fs_dirty_.insert(sm);
  }
  bool fs_ghost(uint32_t hits, uint32_t misses) const {
    return misses >= (uint32_t)kp_.fs_min_miss && misses > kp_.fs_ratio * hits;
  }
  // submap sm's points judged: on its own grid (cross false), or on every overlapping submap's grid together (true)
  // at the current poses. Returns whether any point changed.
  // ---- --async --free-space: the cross judgement of closed submaps on a worker thread
  // Inputs are taken when a job starts: the keyframe poses (copied), the keyframes and the closed submaps' grids (by
  // pointer: a closed submap's grid and a keyframe's points no longer change). The worker computes the ghost flags;
  // the tracking thread writes them when the job is done (the loop worker reads snapshot copies of them).
  struct FsJob {
    std::vector<int> sms;
    std::vector<Pose> P;
    std::vector<const KfRec*> K;
    std::vector<int> starts;
    std::vector<const FsGrid*> G;
    std::vector<std::array<double, 4>> box;
  };
  struct FsOut {
    std::vector<std::pair<int, std::vector<uint8_t>>> gh;  // keyframe, its flags
    std::vector<int> sms;
    double s = 0;
    long others = 0;
  };
  std::future<FsOut> fs_job_;
  std::set<int> fs_queue_;

  FsOut fs_judge(const FsJob& J) const {
    const auto t0 = std::chrono::steady_clock::now();
    FsOut out;
    out.sms = J.sms;
    const int nsub = (int)J.G.size();
    auto wbox = [&](int q) {
      const std::array<double, 4>& b = J.box[q];
      const Pose& O = J.P[J.starts[q]];
      const double c = std::cos(O.t), s = std::sin(O.t);
      std::array<double, 4> w{1e18, 1e18, -1e18, -1e18};
      for (double x : {b[0], b[2]})
        for (double y : {b[1], b[3]}) {
          const double X = O.x + c * x - s * y, Y = O.y + s * x + c * y;
          w[0] = std::min(w[0], X), w[1] = std::min(w[1], Y), w[2] = std::max(w[2], X), w[3] = std::max(w[3], Y);
        }
      return w;
    };
    for (int sm : J.sms) {
      const int o = J.starts[sm], end = J.starts[sm + 1];
      const Pose& B = J.P[o];
      const auto bb = wbox(sm);
      std::vector<int> others;
      std::vector<Pose> to_other;
      for (int q = 0; q < nsub; ++q) {
        if (q == sm || J.G[q]->empty()) continue;
        const Pose& A = J.P[J.starts[q]];
        if (std::hypot(A.x - B.x, A.y - B.y) > kp_.fs_cross_r) continue;
        const auto qb = wbox(q);
        const double m = kp_.fs_res;
        if (!(qb[0] <= bb[2] + m && bb[0] <= qb[2] + m && qb[1] <= bb[3] + m && bb[1] <= qb[3] + m)) continue;
        others.push_back(q), to_other.push_back(comp(inv(A), B));
      }
      out.others += (long)others.size();
      const Pose io = inv(B);
      for (int k = o; k < end; ++k) {
        const KfRec& K = *J.K[k];
        const Pose T = comp(io, J.P[k]);
        const double c = std::cos(T.t), s = std::sin(T.t);
        std::vector<uint8_t> v(K.px.size(), 0);
        for (size_t j = 0; j < K.px.size(); ++j) {
          const double x = T.x + c * K.px[j] - s * K.py[j], y = T.y + s * K.px[j] + c * K.py[j];
          uint32_t hits = 0, misses = 0;
          auto f = J.G[sm]->find(fs_key(fs_cell(x), fs_cell(y)));
          if (f != J.G[sm]->end()) hits += f->second & 0xffff, misses += f->second >> 16;
          for (size_t q = 0; q < others.size(); ++q) {
            const Pose& U = to_other[q];
            const double cu = std::cos(U.t), su = std::sin(U.t);
            const double ox = U.x + cu * x - su * y, oy = U.y + su * x + cu * y;
            const std::array<double, 4>& qb = J.box[others[q]];
            if (ox < qb[0] - kp_.fs_res || oy < qb[1] - kp_.fs_res || ox > qb[2] + kp_.fs_res || oy > qb[3] + kp_.fs_res) continue;
            auto g = J.G[others[q]]->find(fs_key(fs_cell(ox), fs_cell(oy)));
            if (g != J.G[others[q]]->end()) hits += g->second & 0xffff, misses += g->second >> 16;
          }
          v[j] = fs_ghost(hits, misses) ? 1 : 0;
        }
        out.gh.emplace_back(k, std::move(v));
      }
    }
    out.s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return out;
  }

  void fs_launch(int closed) {
    FsJob J;
    J.sms.assign(fs_queue_.begin(), fs_queue_.end());
    fs_queue_.clear();
    const int nsub = std::min(closed, (int)fs_.size());
    J.sms.erase(std::remove_if(J.sms.begin(), J.sms.end(), [&](int sm) { return sm >= nsub; }), J.sms.end());
    if (J.sms.empty()) return;
    J.P.reserve(kf_.size()), J.K.reserve(kf_.size());
    for (size_t k = 0; k < kf_.size(); ++k) J.P.push_back(global_pose(k)), J.K.push_back(&kf_[k]);
    J.starts.assign(starts_.begin(), starts_.begin() + nsub + 1);  // the closed submaps and where the open one starts
    for (int q = 0; q < nsub; ++q) J.G.push_back(&fs_[q]), J.box.push_back(fs_box_[q]);
    fs_job_ = std::async(std::launch::async, [this, J = std::move(J)]() { return fs_judge(J); });
  }

  void fs_apply(FsOut o, int closed) {
    std::set<int> changed;
    for (auto& [k, v] : o.gh) {
      if (k >= (int)kf_.size() || kf_[k].gx.size() != v.size()) continue;
      if (kf_[k].gx != v) kf_[k].gx = std::move(v), changed.insert(kf_[k].submap);
    }
    for (int sm : changed)
      if (sm < closed && sm < ev_closed_) ev_submap(sm);
    st_.fs_cross_s += o.s, st_.fs_cross_n += (long)o.sms.size(), st_.fs_others += o.others, st_.fs_async_jobs++;
  }
  void fs_wait() {  // the end of the run: the last job applied before the final (synchronous) judgement
    if (fs_job_.valid()) fs_apply(fs_job_.get(), (int)starts_.size() - 1);
  }

  // a submap's grid box in the world (axis-aligned around its corners at the current origin pose)
  std::array<double, 4> fs_world_box(int sm) const {
    const std::array<double, 4>& b = fs_box_[sm];
    const Pose O = global_pose(starts_[sm]);
    const double c = std::cos(O.t), s = std::sin(O.t);
    std::array<double, 4> w{1e18, 1e18, -1e18, -1e18};
    for (double x : {b[0], b[2]})
      for (double y : {b[1], b[3]}) {
        const double X = O.x + c * x - s * y, Y = O.y + s * x + c * y;
        w[0] = std::min(w[0], X), w[1] = std::min(w[1], Y), w[2] = std::max(w[2], X), w[3] = std::max(w[3], Y);
      }
    return w;
  }
  bool fs_overlap(int a, int b) const {
    if (a >= (int)fs_box_.size() || b >= (int)fs_box_.size() || fs_box_[a][0] > fs_box_[a][2] || fs_box_[b][0] > fs_box_[b][2])
      return false;
    const auto A = fs_world_box(a), B = fs_world_box(b);
    const double m = kp_.fs_res;
    return A[0] <= B[2] + m && B[0] <= A[2] + m && A[1] <= B[3] + m && B[1] <= A[3] + m;
  }
  bool fs_classify(int sm, bool cross) {
    const auto tc0 = std::chrono::steady_clock::now();
    struct Tm { KfStats& st; std::chrono::steady_clock::time_point t; bool cross; size_t& no;
      ~Tm() { (cross ? st.fs_cross_s : st.fs_own_s) += std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
              (cross ? st.fs_cross_n : st.fs_own_n)++; } };
    size_t n_others = 0;
    Tm tm{st_, tc0, cross, n_others};
    if (sm >= (int)fs_.size()) return false;
    const int o = starts_[sm], end = sm + 1 < (int)starts_.size() ? starts_[sm + 1] : (int)kf_.size();
    std::vector<int> others;
    std::vector<Pose> to_other;  // the submap's frame -> each other's
    if (cross)
      for (int q = 0; q < (int)fs_.size() && q < (int)starts_.size(); ++q) {
        if (q == sm || fs_[q].empty()) continue;
        const Pose A = global_pose(starts_[q]);  // submap origins: global (their shapes are local)
        const Pose B = global_pose(o);
        if (std::hypot(A.x - B.x, A.y - B.y) > kp_.fs_cross_r) continue;
        if (!fs_overlap(q, sm)) continue;  // their grids cannot share a cell
        others.push_back(q), to_other.push_back(comp(inv(A), B));
        ++n_others, ++st_.fs_others;
      }
    bool changed = false;
    const Pose io = inv(kf_[o].pose);
    for (int k = o; k < end; ++k) {
      KfRec& K = kf_[k];
      const Pose T = comp(io, K.pose);
      const double c = std::cos(T.t), s = std::sin(T.t);
      for (size_t j = 0; j < K.px.size(); ++j) {
        const double x = T.x + c * K.px[j] - s * K.py[j], y = T.y + s * K.px[j] + c * K.py[j];
        uint32_t hits = 0, misses = 0;
        auto f = fs_[sm].find(fs_key(fs_cell(x), fs_cell(y)));
        if (f != fs_[sm].end()) hits += f->second & 0xffff, misses += f->second >> 16;
        for (size_t q = 0; q < others.size(); ++q) {
          const Pose& U = to_other[q];
          const double cu = std::cos(U.t), su = std::sin(U.t);
          const double ox = U.x + cu * x - su * y, oy = U.y + su * x + cu * y;
          const std::array<double, 4>& qb = fs_box_[others[q]];
          if (ox < qb[0] - kp_.fs_res || oy < qb[1] - kp_.fs_res || ox > qb[2] + kp_.fs_res || oy > qb[3] + kp_.fs_res) continue;
          auto g = fs_[others[q]].find(fs_key(fs_cell(ox), fs_cell(oy)));
          if (g != fs_[others[q]].end()) hits += g->second & 0xffff, misses += g->second >> 16;
        }
        const uint8_t v = fs_ghost(hits, misses) ? 1 : 0;
        std::vector<uint8_t>& F = cross ? K.gx : K.gh;  // the cross judgement is the display's (see KfRec::gx)
        changed |= F[j] != v;
        F[j] = v;
      }
    }
    return changed;
  }
  // global: every submap judged on all its neighbours' grids (after an optimisation; at the end)
  void fs_global() {
    if (!kp_.free_space) return;
    st_.fs_ghosts = 0;
    for (int sm = 0; sm < (int)fs_.size(); ++sm) {
      if (fs_classify(sm, true)) fs_dirty_.insert(sm);
      const int o = starts_[sm], end = sm + 1 < (int)starts_.size() ? starts_[sm + 1] : (int)kf_.size();
      for (int k = o; k < end; ++k)
        for (size_t j = 0; j < kf_[k].gh.size(); ++j) st_.fs_ghosts += kf_[k].gh[j] | kf_[k].gx[j];
    }
  }

  // pose of the keyframe at or before `scan`
  // for plugin modules (e.g. a matcher that needs another map representation): the keyframes that make up the local
  // map, and a version that changes whenever any keyframe pose changes (refinement, optimisation)
  template <class F>
  void for_active(F f) const {
    for (int k = active_first(); k < (int)kf_.size(); ++k) f(kf_[k]);
  }
  long version() const { return (long)st_.refinements * 1000003L + st_.optimisations; }

  int kf_of(int scan) const {
    int lo = 0, hi = (int)kf_.size() - 1, k = 0;
    while (lo <= hi) {
      const int m = (lo + hi) / 2;
      if (kf_[m].scan <= scan) k = m, lo = m + 1;
      else hi = m - 1;
    }
    return k;
  }

 private:
  // keyframes that make up the local map: current and previous submap
  int active_first() const {
    const int k = std::max(0, (int)starts_.size() - kp_.render_submaps);
    return starts_.empty() ? 0 : starts_[k];
  }

  void render_into(VoxelMap& vm, const Pose& around, int skip) {
    vm.clear();
    const double r2 = (fp_.crop + 2.0) * (fp_.crop + 2.0);
    for (int k = active_first(); k < (int)kf_.size(); ++k) {
      if (k == skip) continue;
      const KfRec& K = kf_[k];
      if ((K.pose.x - around.x) * (K.pose.x - around.x) + (K.pose.y - around.y) * (K.pose.y - around.y) > r2) continue;
      const double c = std::cos(K.pose.t), s = std::sin(K.pose.t);
      double w = 1.0;
      if (kp_.unc_ref > 0) {
        const double urel = kf_.back().ucum - K.ucum;
        w = 1.0 / (1.0 + urel / (kp_.unc_ref * kp_.unc_ref));
      }
      for (size_t j = 0; j < K.px.size(); ++j)
        if (j >= K.gh.size() || !K.gh[j]) vm.add(K.pose.x + c * K.px[j] - s * K.py[j], K.pose.y + s * K.px[j] + c * K.py[j], w);
    }
  }

  void render(const Pose& around) {
    const auto t0 = std::chrono::steady_clock::now();
    render_into(vm_, around, -1);
    st_.renders++;
    st_.render_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

  // rigid registration of keyframe k's points against tmp_; returns pose and the 3x3 information
  bool reg(VoxelMap& vm, int k, Pose& T, double I[3][3]) { return reg_pts(vm, kf_[k].px, kf_[k].py, T, I); }

  // points (px, py) placed at T against vm's lines: GICP point-to-line, robust; I = the information at the solution
  // N (optional): the matched lines' normal scatter sum(n n^T) of the last iteration (xx, xy, yy), unregularised
  static bool reg_pts(VoxelMap& vm, const std::vector<float>& px, const std::vector<float>& py, Pose& T, double I[3][3],
                      double* N = nullptr) {
    struct { const std::vector<float>& px; const std::vector<float>& py; } K{px, py};
    double kappa = 0.05;
    std::vector<double> absr;
    for (int it = 0; it < 8; ++it) {
      vm.new_scan();
      double H[6][6] = {}, g[6] = {};
      absr.clear();
      int n = 0;
      if (N) N[0] = N[1] = N[2] = 0;
      const double c = std::cos(T.t), s = std::sin(T.t);
      for (size_t j = 0; j < K.px.size(); ++j) {
        const double X = T.x + c * K.px[j] - s * K.py[j], Y = T.y + s * K.px[j] + c * K.py[j];
        const Line& L = vm.line(X, Y);
        if (!L.cov) continue;
        const double k2 = kappa * kappa;
        const double a11 = L.cxx + k2, a12 = L.cxy, a22 = L.cyy + k2, det = a11 * a22 - a12 * a12;
        if (det <= 0) continue;
        const double o11 = a22 / det, o12 = -a12 / det, o22 = a11 / det;
        const double rx = X - L.mx, ry = Y - L.my;
        const double d2 = rx * (o11 * rx + o12 * ry) + ry * (o12 * rx + o22 * ry);
        if (d2 > 25.0) continue;
        absr.push_back(std::sqrt(d2) * kappa);
        if (N && L.ok) N[0] += L.nx * L.nx, N[1] += L.nx * L.ny, N[2] += L.ny * L.ny;
        const double w = 1.0 / ((1.0 + d2 / 9.0) * (1.0 + d2 / 9.0));
        const double Jx[3] = {1, 0, -s * K.px[j] - c * K.py[j]}, Jy[3] = {0, 1, c * K.px[j] - s * K.py[j]};
        for (int a = 0; a < 3; ++a) {
          const double ox = o11 * Jx[a] + o12 * Jy[a], oy = o12 * Jx[a] + o22 * Jy[a];
          g[a] += w * (ox * rx + oy * ry);
          for (int b = 0; b < 3; ++b) H[a][b] += w * (ox * Jx[b] + oy * Jy[b]);
        }
        ++n;
      }
      if (n < 30) return false;
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) I[a][b] = H[a][b];
      for (int r = 3; r < 6; ++r) H[r][r] = 1;
      for (int r = 0; r < 3; ++r) H[r][r] += 1e-9;
      double st[6];
      for (double& v : g) v = -v;
      if (!solve6(H, g, st)) return false;
      T = {T.x + st[0], T.y + st[1], wrap(T.t + st[2])};
      std::nth_element(absr.begin(), absr.begin() + absr.size() / 2, absr.end());
      kappa = std::max(1.4826 * absr[absr.size() / 2], 0.01);
      if (std::max({std::fabs(st[0]), std::fabs(st[1]), std::fabs(st[2])}) < 1e-5) break;
    }
    // the information of correlated beams is overconfident; scale it to roughly one effective beam per 10
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b) I[a][b] *= 0.1;
    return true;
  }

  // leave-one-out registration of the window keyframes, then a joint solve with relative-motion edges
  void refine() {
    const auto t0 = std::chrono::steady_clock::now();
    const int n = (int)kf_.size();
    const int w0 = std::max(1, n - kp_.win), W = n - w0;  // keyframe w0-1 is the fixed anchor
    std::vector<Pose> rel(W);  // front-end relative motion between consecutive keyframes (fixed measurements)
    for (int q = 0; q < W; ++q) rel[q] = comp(inv(kf_[w0 + q - 1].pose), kf_[w0 + q].pose);
    for (int iter = 0; iter < kp_.refine_iters; ++iter) {
      std::vector<Pose> obs(W);
      std::vector<std::array<double, 9>> info(W);
      std::vector<char> has(W, 0);
      for (int q = 0; q < W; ++q) {
        const int k = w0 + q;
        render_into(tmp_, kf_[k].pose, k);
        if (tmp_.size() < 50) continue;
        Pose T = kf_[k].pose;
        double I[3][3];
        if (!reg(tmp_, k, T, I)) continue;
        obs[q] = T;
        for (int a = 0; a < 3; ++a)
          for (int b = 0; b < 3; ++b) info[q][3 * a + b] = I[a][b];
        has[q] = 1;
      }
      // joint Gauss-Newton over the window poses: absolute observations + relative edges (anchor fixed)
      std::vector<Pose> x(W);
      for (int q = 0; q < W; ++q) x[q] = kf_[w0 + q].pose;
      const int D = 3 * W;
      for (int gn = 0; gn < 5; ++gn) {
        std::vector<double> H((size_t)D * D, 0.0), g(D, 0.0);
        for (int q = 0; q < W; ++q) {
          if (!has[q]) continue;
          const double r[3] = {x[q].x - obs[q].x, x[q].y - obs[q].y, wrap(x[q].t - obs[q].t)};
          for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b) {
              H[(size_t)(3 * q + a) * D + 3 * q + b] += info[q][3 * a + b];
              g[3 * q + a] += info[q][3 * a + b] * r[b];
            }
        }
        for (int q = 0; q < W; ++q) {
          const Pose& A = q == 0 ? kf_[w0 - 1].pose : x[q - 1];
          const Pose& B = x[q];
          const double c = std::cos(A.t), s = std::sin(A.t);
          const double dx = B.x - A.x, dy = B.y - A.y;
          const double r[3] = {c * dx + s * dy - rel[q].x, -s * dx + c * dy - rel[q].y, wrap(B.t - A.t - rel[q].t)};
          const double step = std::hypot(rel[q].x, rel[q].y);
          const double st = kp_.sig_t + kp_.sig_tk * step, sr = kp_.sig_r + kp_.sig_rk * std::fabs(rel[q].t);
          const double wv[3] = {1 / (st * st), 1 / (st * st), 1 / (sr * sr)};
          const double Ja[3][3] = {{-c, -s, -s * dx + c * dy}, {s, -c, -c * dx - s * dy}, {0, 0, -1}};
          const double Jb[3][3] = {{c, s, 0}, {-s, c, 0}, {0, 0, 1}};
          const int ia = 3 * (q - 1), ib = 3 * q;
          for (int kk = 0; kk < 3; ++kk)
            for (int p = 0; p < 3; ++p) {
              g[ib + p] += wv[kk] * Jb[kk][p] * r[kk];
              for (int m = 0; m < 3; ++m) H[(size_t)(ib + p) * D + ib + m] += wv[kk] * Jb[kk][p] * Jb[kk][m];
              if (q > 0) {
                g[ia + p] += wv[kk] * Ja[kk][p] * r[kk];
                for (int m = 0; m < 3; ++m) {
                  H[(size_t)(ia + p) * D + ia + m] += wv[kk] * Ja[kk][p] * Ja[kk][m];
                  H[(size_t)(ia + p) * D + ib + m] += wv[kk] * Ja[kk][p] * Jb[kk][m];
                  H[(size_t)(ib + p) * D + ia + m] += wv[kk] * Jb[kk][p] * Ja[kk][m];
                }
              }
            }
        }
        for (int p = 0; p < D; ++p) H[(size_t)p * D + p] += 1e-9;
        // dense Cholesky (D <= 3 x win)
        std::vector<double> L((size_t)D * D, 0.0), y(D), dxv(D);
        bool ok = true;
        for (int i = 0; i < D && ok; ++i)
          for (int j = 0; j <= i; ++j) {
            double sum = H[(size_t)i * D + j];
            for (int k = 0; k < j; ++k) sum -= L[(size_t)i * D + k] * L[(size_t)j * D + k];
            if (i == j) {
              if (sum <= 0) { ok = false; break; }
              L[(size_t)i * D + i] = std::sqrt(sum);
            } else {
              L[(size_t)i * D + j] = sum / L[(size_t)j * D + j];
            }
          }
        if (!ok) break;
        for (int i = 0; i < D; ++i) {
          double sum = -g[i];
          for (int k = 0; k < i; ++k) sum -= L[(size_t)i * D + k] * y[k];
          y[i] = sum / L[(size_t)i * D + i];
        }
        for (int i = D - 1; i >= 0; --i) {
          double sum = y[i];
          for (int k = i + 1; k < D; ++k) sum -= L[(size_t)k * D + i] * dxv[k];
          dxv[i] = sum / L[(size_t)i * D + i];
        }
        double mx = 0;
        for (int q = 0; q < W; ++q) {
          x[q] = {x[q].x + dxv[3 * q], x[q].y + dxv[3 * q + 1], wrap(x[q].t + dxv[3 * q + 2])};
          mx = std::max({mx, std::fabs(dxv[3 * q]), std::fabs(dxv[3 * q + 1])});
        }
        if (mx < 1e-6) break;
      }
      for (int q = 0; q < W; ++q) kf_[w0 + q].pose = x[q];
    }
    st_.refinements++;
    st_.refine_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

  // ---------------------------------------------------------------- submaps as pose-graph nodes (global regret)
  std::vector<GEdge> gedges_;
  std::vector<int> sub_of_;  // submap index of each keyframe (graph bookkeeping)
  std::vector<Pose> unary_obs_;
  std::vector<std::array<double, 9>> unary_info_;
  std::vector<char> unary_has_;
  bool use_unary_ = false;
  bool pending_ = false;
  int last_opt_ = 0;

  int origin_of(int submap) const { return starts_[submap]; }

  // each point's wall normal from its neighbouring beams (within 0.3 m), turned to face the sensor (the keyframe's
  // origin); a point without neighbours: the direction to the sensor
  static void normals_of(KfRec& k) {
    const long n = (long)k.px.size();
    k.na.resize(n);
    for (long j = 0; j < n; ++j) {
      const double x = k.px[j], y = k.py[j];
      double tx = 0, ty = 0;
      int m = 0;
      for (int dd : {-1, 1}) {
        const long q = j + dd;
        if (q < 0 || q >= n) continue;
        const double dx = k.px[q] - x, dy = k.py[q] - y;
        if (dx * dx + dy * dy > 0.09) continue;
        tx += dd * dx, ty += dd * dy, ++m;
      }
      double nx = -x, ny = -y;  // toward the sensor
      const double tl = std::hypot(tx, ty);
      if (m > 0 && tl > 1e-6) {
        double ax = -ty / tl, ay = tx / tl;
        if (ax * -x + ay * -y < 0) ax = -ax, ay = -ay;
        nx = ax, ny = ay;
      }
      k.na[j] = (float)std::atan2(ny, nx);
    }
  }
  static int side_bin(double a) {  // 4 orientation channels of 90 degrees
    double u = std::fmod(a, 2 * M_PI);
    if (u < 0) u += 2 * M_PI;
    return std::min(3, (int)(u / (M_PI / 2)));
  }

  // a place: the heading turned by pl_turn within the last pl_turn_dist of path (a corner, an intersection taken), or
  // the scan shows three or more openings (runs of 5-degree bins reaching beyond pl_open: a junction passed straight)
  void detect_place() {
    const int cur = (int)kf_.size() - 1;
    const KfRec& K = kf_[cur];
    if (!places_.empty() && K.path - kf_[places_.back()].path < kp_.pl_gap) return;
    bool place = false;
    for (int j = cur - 1; j >= 0 && K.path - kf_[j].path <= kp_.pl_turn_dist; --j)
      if (std::fabs(wrap(K.pose.t - kf_[j].pose.t)) >= kp_.pl_turn) {
        place = true;
        break;
      }
    if (!place) {
      std::array<float, 72> far;
      far.fill(-1.f);
      for (size_t i = 0; i < K.px.size(); ++i) {
        const int b = (int)((std::atan2(K.py[i], K.px[i]) + M_PI) / (2 * M_PI) * 72) % 72;
        far[b] = std::max(far[b], std::hypot(K.px[i], K.py[i]));
      }
      int s0 = -1;
      for (int b = 0; b < 72 && s0 < 0; ++b)
        if (far[b] >= 0 && far[b] < kp_.pl_open) s0 = b;
      int open = 0, run = 0;
      if (s0 >= 0)
        for (int q = 1; q <= 72; ++q) {
          if (far[(s0 + q) % 72] >= kp_.pl_open) ++run;
          else {
            open += run >= 2;
            run = 0;
          }
        }
      place = open >= 3;
    }
    if (place) places_.push_back(cur), st_.places++;
  }

  // the rigid submap cloud in its origin's frame (current keyframe poses)
  // a consistent view of the graph for the loop search / optimiser: poses, keyframe records, submap starts. The
  // records are pointers into the deque (stable while the tracker appends); poses are a copy.
  struct Snap {
    std::vector<Pose> P;
    std::vector<const KfRec*> K;
    std::vector<int> starts;
    std::vector<std::pair<int, int>> loops;  // accepted loops (adaptive search: uncertainty through a loop)
    std::vector<int> places;                 // keyframes that are places (the worker must not read places_)
    std::vector<Pose> L;                     // --decouple: the local poses when the snapshot was taken
    std::vector<std::vector<uint8_t>> gh;    // --async --free-space: the ghost flags as they were (the tracking
                                             // thread rewrites the keyframes' own while the worker reads these)
  };
  // --decouple: keyframe k's correction (global = D_k o local); keyframes the back end has not optimised yet take the
  // newest one
  double pose_dist(int a, int b) const {
    const Pose A = global_pose(a), B = global_pose(b);
    return std::hypot(A.x - B.x, A.y - B.y);
  }
  Pose dcor_at(size_t k) const { return k < dcor_.size() ? dcor_[k] : (dcor_.empty() ? Pose{0, 0, 0} : dcor_.back()); }
  Pose dcor(size_t k) const {  // the tracker's read (the back end may be writing on its thread)
    std::lock_guard<std::mutex> lk(dc_mu_);
    return dcor_at(k);
  }
  Snap snapshot() const {
    Snap sn;
    sn.P.reserve(kf_.size());
    sn.K.reserve(kf_.size());
    for (size_t k = 0; k < kf_.size(); ++k) sn.P.push_back(global_pose(k)), sn.K.push_back(&kf_[k]);
    sn.L.reserve(kf_.size());
    for (const KfRec& k : kf_) sn.L.push_back(k.pose);
    sn.starts = starts_;
    sn.loops = loop_pairs_;
    sn.places = places_;
    if (kp_.async && kp_.free_space) {
      sn.gh.reserve(kf_.size());
      for (const KfRec& k : kf_) sn.gh.push_back(k.gh);
    }
    return sn;
  }

  // a submap's points (ghosts skipped) and, when A is given, their normals, in its origin's frame
  static void submap_points(const Snap& sn, int sm, std::vector<float>& X, std::vector<float>& Y, std::vector<float>* A) {
    const int o = sn.starts[sm];
    const int end = sm + 1 < (int)sn.starts.size() ? sn.starts[sm + 1] : (int)sn.K.size();
    const Pose io = inv(sn.P[o]);
    for (int k = o; k < end; ++k) {
      const Pose T = comp(io, sn.P[k]);
      const double c = std::cos(T.t), s = std::sin(T.t);
      const KfRec& R = *sn.K[k];
      const std::vector<uint8_t>& G = sn.gh.empty() ? R.gh : sn.gh[k];
      for (size_t j = 0; j < R.px.size(); j += 2) {
        if (j < G.size() && G[j]) continue;
        X.push_back((float)(T.x + c * R.px[j] - s * R.py[j]));
        Y.push_back((float)(T.y + s * R.px[j] + c * R.py[j]));
        if (A) A->push_back(j < R.na.size() ? (float)(R.na[j] + T.t) : 0.f);
      }
    }
  }
  // --kp lc_merge=1: the submap's own points and the previous submap's points visible from its keyframes (cached)
  struct Merged {
    uint64_t fp = 0;
    std::vector<float> X, Y, A;
    bool has_a = false;
  };
  mutable std::unordered_map<int, Merged> merged_;
  void merged_cloud(const Snap& sn, int sm, std::vector<float>& X, std::vector<float>& Y, std::vector<float>* A) const {
    const uint64_t fp = cloud_fp(sn, sm, -1);
    Merged& M = merged_[sm];
    if (M.fp != fp || (A && !M.has_a)) {
      M = Merged{};
      M.fp = fp, M.has_a = A != nullptr;
      submap_points(sn, sm, M.X, M.Y, A ? &M.A : nullptr);
      if (sm > 0) {
        std::vector<float> PX, PY, PA;
        submap_points(sn, sm - 1, PX, PY, A ? &PA : nullptr);
        const Pose T = comp(inv(sn.P[sn.starts[sm]]), sn.P[sn.starts[sm - 1]]);  // previous origin -> this one
        const double c = std::cos(T.t), s = std::sin(T.t), res = 0.1;
        std::unordered_map<int64_t, std::vector<int>> cells;
        for (size_t i = 0; i < PX.size(); ++i) {
          const double x = T.x + c * PX[i] - s * PY[i], y = T.y + s * PX[i] + c * PY[i];
          PX[i] = (float)x, PY[i] = (float)y;
          if (A) PA[i] += (float)T.t;
          cells[fs_key((int)std::floor(x / res), (int)std::floor(y / res))].push_back((int)i);
        }
        // rays from the submap's keyframes (every 3rd) through the previous submap's occupancy: the first hit is seen
        std::unordered_set<int64_t> seen;
        const int o = sn.starts[sm], end = sm + 1 < (int)sn.starts.size() ? sn.starts[sm + 1] : (int)sn.K.size();
        const Pose io = inv(sn.P[o]);
        for (int k = o; k < end; k += 3) {
          const Pose K = comp(io, sn.P[k]);
          for (int a = 0; a < 720; ++a) {
            const double th = a * M_PI / 360, dx = std::cos(th), dy = std::sin(th);
            int64_t last = -1;
            for (double r = 0.1; r < kp_.sc_rmax; r += 0.5 * res) {
              const int64_t key = fs_key((int)std::floor((K.x + r * dx) / res), (int)std::floor((K.y + r * dy) / res));
              if (key == last) continue;
              last = key;
              if (cells.count(key)) { seen.insert(key); break; }
            }
          }
        }
        for (int64_t key : seen)
          for (int i : cells[key]) {
            M.X.push_back(PX[i]), M.Y.push_back(PY[i]);
            if (A) M.A.push_back(PA[i]);
          }
      }
    }
    X.insert(X.end(), M.X.begin(), M.X.end()), Y.insert(Y.end(), M.Y.begin(), M.Y.end());
    if (A) A->insert(A->end(), M.A.begin(), M.A.end());
  }
  static void submap_normals(const Snap& sn, int sm, std::vector<float>& A) {
    const int o = sn.starts[sm];
    const int end = sm + 1 < (int)sn.starts.size() ? sn.starts[sm + 1] : (int)sn.K.size();
    const Pose io = inv(sn.P[o]);
    for (int k = o; k < end; ++k) {
      const Pose T = comp(io, sn.P[k]);
      const KfRec& R = *sn.K[k];
      for (size_t j = 0; j < R.px.size(); j += 2) A.push_back(j < R.na.size() ? (float)(R.na[j] + T.t) : 0.f);
    }
  }
  static void submap_cloud(const Snap& sn, int sm, std::vector<float>& X, std::vector<float>& Y) {
    const int o = sn.starts[sm];
    const int end = sm + 1 < (int)sn.starts.size() ? sn.starts[sm + 1] : (int)sn.K.size();
    const Pose io = inv(sn.P[o]);
    for (int k = o; k < end; ++k) {
      const Pose T = comp(io, sn.P[k]);
      const double c = std::cos(T.t), s = std::sin(T.t);
      const KfRec& R = *sn.K[k];
      const std::vector<uint8_t>& G = sn.gh.empty() ? R.gh : sn.gh[k];
      for (size_t j = 0; j < R.px.size(); j += 2) {
        if (j < G.size() && G[j]) continue;  // --free-space: a ghost
        X.push_back((float)(T.x + c * R.px[j] - s * R.py[j]));
        Y.push_back((float)(T.y + s * R.px[j] + c * R.py[j]));
      }
    }
  }

  // the back end (docs/decoupled_backend.md): it has its own edges, schedule and poses. The tracker hands over the
  // keyframes that have left the refinement window; synchronous runs process them here, --async on the back end's
  // thread, with the same result
  void graph_step() {
    const int cur = (int)kf_.size() - 1;
    sub_of_.push_back(kf_[cur].submap);
    const auto c0 = std::chrono::steady_clock::now();
    bk_handover(false);
    if (!kp_.async) note_block(std::chrono::duration<double>(std::chrono::steady_clock::now() - c0).count());
    bk_merge_stats();
  }

  // a loop edge's correction spread over the keyframes after a, on a snapshot's poses: in proportion to the
  // uncertainty accumulated since a, a rotation about a's position by a share of the angle and the same share of
  // the remaining translation; keyframes from b on take all of it
  static void spread_on(std::vector<Pose>& P, const Snap& sn, const GEdge& e) {
    const int a = e.a, b = e.b, n = (int)P.size();
    const Pose target = comp(P[a], e.z), B = P[b];
    const double dth = wrap(target.t - B.t), c = std::cos(dth), s = std::sin(dth);
    const double px = P[a].x, py = P[a].y;
    const double tx = target.x - (px + c * (B.x - px) - s * (B.y - py)), ty = target.y - (py + s * (B.x - px) + c * (B.y - py));
    const double U0 = sn.K[a]->uth * 1e3 + sn.K[a]->ucum, U1 = sn.K[b]->uth * 1e3 + sn.K[b]->ucum;
    for (int k = a + 1; k < n; ++k) {
      double f = k >= b ? 1.0 : (U1 > U0 ? (sn.K[k]->uth * 1e3 + sn.K[k]->ucum - U0) / (U1 - U0) : (double)(k - a) / (b - a));
      f = std::clamp(f, 0.0, 1.0);
      const double ca = std::cos(f * dth), sa = std::sin(f * dth);
      Pose& Q = P[k];
      const double x = px + ca * (Q.x - px) - sa * (Q.y - py) + f * tx, y = py + sa * (Q.x - px) + ca * (Q.y - py) + f * ty;
      Q = {x, y, wrap(Q.t + f * dth)};
    }
  }

  struct JobOut {
    int cur = 0;
    bool optimised = false;
    std::vector<GEdge> found;
    std::vector<Pose> before, after;
    std::vector<std::pair<int, int>> pairs;  // accepted loops (adaptive search)
    std::string events;                      // loop events, written when applied
    KfStats st;
    bool pending = false;  // the step's back-end state after it: an optimisation still pending, the last one's keyframe
    int last_opt = 0;
    double step_s = 0;     // the step's compute time
    std::vector<Pose> lsnap;  // --decouple: the local poses of the snapshot
  };
  // performance: the back end's time on the tracking thread (an inline step, or waiting at the --async-delay apply
  // point) and the steps' own compute time, accumulated until the front end takes them (take_perf)
  double pf_block_s_ = 0, pf_block_max_s_ = 0, pf_step_s_ = 0, pf_step_max_s_ = 0;
  int pf_steps_ = 0;
  void note_block(double s) { pf_block_s_ += s, pf_block_max_s_ = std::max(pf_block_max_s_, s); }
  // One back-end step on a snapshot (poses sn.P, loop edges): the loop search at each due keyframe (accepted loops
  // shorten the uncertainty paths of later searches; a confirmed big loop spreads its correction along the chain and
  // the graph is optimised at once), then the optimisation when one is pending and opt_every keyframes have passed.
  // Reads only the snapshot (and the keyframe records, which do not change), so it may run on the worker.
  JobOut step(Snap& sn, std::vector<GEdge>& edges, bool pending, int last_opt, int cur, const std::vector<int>& due) {
    const auto t_step = std::chrono::steady_clock::now();
    JobOut o;
    o.cur = cur;
    std::string* prev_buf = kf_ev_buf;
    kf_ev_buf = &o.events;
    o.before = sn.P;
    o.lsnap = sn.L;
    for (int k : due) {
      std::vector<GEdge> f;
      search_loops(sn, k, f, o.st, wtmp_);
      edges.insert(edges.end(), f.begin(), f.end());
      o.found.insert(o.found.end(), f.begin(), f.end());
      if (!f.empty()) pending = true;
      if (!adaptive()) continue;
      bool big = false;
      for (const GEdge& e : f) {
        sn.loops.push_back({e.a, e.b}), o.pairs.push_back({e.a, e.b});
        if (e.trusted) spread_on(sn.P, sn, e), big = true;
      }
      if (big) {
        optimise(3 * kp_.gn_iters, sn.P, edges, o.st);
        o.optimised = true, pending = false, last_opt = k;
      }
    }
    if (pending && cur - last_opt >= kp_.opt_every) {
      optimise(kp_.gn_iters, sn.P, edges, o.st);
      o.optimised = true, pending = false, last_opt = cur;
    }
    o.pending = pending, o.last_opt = last_opt;
    if (o.optimised) o.after = std::move(sn.P);
    kf_ev_buf = prev_buf;
    o.step_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_step).count();
    return o;
  }

  // apply a finished job: optimised poses for the keyframes it saw, the newest of them's correction for the ones
  // added since; new loop edges; statistics
  // ---- --decouple: the back end (docs/decoupled_backend.md, D2) -------------------------------------------------
  // The tracker hands each keyframe over once it has left the refinement window (its local pose is final): a pointer
  // to its record (points, normals, path, uncertainty: never written again), its local pose, whether it is a place,
  // whether a segment starts there. The back end owns everything it reads after that: the local poses as handed over,
  // the submap starts, the places, the graph edges, the loop pairs, the corrections. It processes the keyframes in
  // order and runs a step when one is due, counted in keyframes. Its result is therefore a function of the hand-over
  // sequence only: the same inline (synchronous) or on its thread (--async), at any speed, and the tracker never
  // waits for it. The corrections are published under a lock; the tracker reads them for output only.
  struct BkKf {
    int k;
    Pose L;
    const KfRec* rec;
    bool place, seg;
  };
  std::vector<Pose> bL_;              // local poses as handed over
  std::vector<const KfRec*> bK_;      // their records
  std::vector<int> bstarts_, bplaces_;
  int bk_seg_kf_ = -1, bk_last_step_ = 0;
  int hand_next_ = 0;                 // tracker: the next keyframe to hand over
  std::mutex bq_mu_;
  std::condition_variable bq_cv_;
  std::deque<BkKf> bq_;
  bool bq_stop_ = false;
  std::thread bk_th_;
  mutable std::mutex dc_mu_;          // guards dcor_ (written by the back end, read by the tracker)
  std::mutex bst_mu_;                 // guards bst_ and the back end's perf sums
  KfStats bst_;                       // the back end's statistics not merged yet
  double bpf_step_s_ = 0, bpf_step_max_s_ = 0;
  int bpf_steps_ = 0;
  std::atomic<int> bk_opts_{0};       // optimisations applied (the viewer re-sends poses)

  void bk_edge(int a, int b) {  // add_graph_edge on the back end's local poses
    const Pose z = comp(inv(bL_[a]), bL_[b]);
    const double dist = std::hypot(z.x, z.y);
    const double st = kp_.g_sig_t + kp_.g_sig_tk * dist;
    double sr = kp_.g_sig_r + kp_.g_sig_rk * dist;
    if (bk_seg_kf_ >= 0 && a < bk_seg_kf_ && b >= bk_seg_kf_) {
      gedges_.push_back({a, b, z, 1e-6, 1e-4, false});
      return;
    }
    if (kp_.g_sig_turn > 0) sr = std::hypot(sr, kp_.g_sig_turn * std::fabs(bK_[b]->turn - bK_[a]->turn));
    gedges_.push_back({a, b, z, 1 / (st * st), 1 / (sr * sr), false});
  }
  Snap bk_snapshot() const {
    Snap sn;
    const size_t n = bL_.size();
    sn.P.resize(n);
    for (size_t k = 0; k < n; ++k) sn.P[k] = comp(dcor_at(k), bL_[k]);
    sn.L = bL_;
    sn.K = bK_;
    sn.starts = bstarts_;
    sn.loops = loop_pairs_;
    sn.places = bplaces_;
    if (kp_.free_space) {  // the ghost flags of submaps the tracker has closed (final): the others are not searched
      const int nsub = (int)bstarts_.size();
      sn.gh.resize(n);
      for (size_t k = 0; k < n; ++k)
        if (bK_[k]->submap < nsub - kp_.render_submaps - 1) sn.gh[k] = bK_[k]->gh;
    }
    return sn;
  }
  void bk_apply(JobOut o) {
    gedges_.insert(gedges_.end(), o.found.begin(), o.found.end());
    loop_pairs_.insert(loop_pairs_.end(), o.pairs.begin(), o.pairs.end());
    if (evw_ && !o.events.empty()) evw_->line(std::move(o.events));
    pending_ = o.pending, last_opt_ = o.last_opt;
    if (o.optimised) {
      const size_t n = o.after.size();
      std::vector<Pose> d(n);
      for (size_t k = 0; k < n; ++k) d[k] = comp(o.after[k], inv(o.lsnap[k]));
      std::lock_guard<std::mutex> lk(dc_mu_);
      dcor_.swap(d);
    }
    bk_opts_ += o.st.optimisations;
    std::lock_guard<std::mutex> lk(bst_mu_);
    merge_stats(bst_, o.st);
    bpf_step_s_ += o.step_s, bpf_step_max_s_ = std::max(bpf_step_max_s_, o.step_s), ++bpf_steps_;
  }
  void bk_process(const BkKf& e) {
    const int k = e.k;
    bL_.push_back(e.L), bK_.push_back(e.rec);
    const int sm = e.rec->submap;
    while ((int)bstarts_.size() <= sm) bstarts_.push_back(k);
    if (e.seg) bk_seg_kf_ = k;
    if (e.place) bplaces_.push_back(k);
    if (k != bstarts_[sm]) bk_edge(bstarts_[sm], k);
    if (sm > 0) bk_edge(bstarts_[sm - 1], k);
    if (sm == 0 && k == 0) return;
    std::vector<int> due;
    for (int j = bk_last_step_ + 1; j <= k; ++j)
      if (j % kp_.lc_every == 0) due.push_back(j);
    if (due.empty() && !(pending_ && k - last_opt_ >= kp_.opt_every)) return;
    bk_last_step_ = k;
    Snap sn = bk_snapshot();
    std::vector<GEdge> edges = gedges_;
    bk_apply(step(sn, edges, pending_, last_opt_, k, due));
  }
  void bk_run() {  // the back end's thread: the hand-overs in order
    std::unique_lock<std::mutex> lk(bq_mu_);
    for (;;) {
      bq_cv_.wait(lk, [this] { return bq_stop_ || !bq_.empty(); });
      if (bq_.empty()) return;  // stopped and drained
      BkKf e = bq_.front();
      bq_.pop_front();
      lk.unlock();
      bk_process(e);
      lk.lock();
    }
  }
  // tracker: hand over the keyframes that left the refinement window (all of them at the end)
  void bk_handover(bool all) {
    const int upto = all || kp_.win <= 1 ? (int)kf_.size() : (int)kf_.size() - kp_.win;
    for (; hand_next_ < upto; ++hand_next_) {
      const int k = hand_next_;
      const BkKf e{k, kf_[k].pose, &kf_[k], std::binary_search(places_.begin(), places_.end(), k), seg_kf_ == k};
      if (!kp_.async) { bk_process(e); continue; }
      {
        std::lock_guard<std::mutex> lk(bq_mu_);
        bq_.push_back(e);
      }
      bq_cv_.notify_one();
      if (!bk_th_.joinable()) bk_th_ = std::thread([this] { bk_run(); });
    }
  }
  void bk_join() {
    if (!bk_th_.joinable()) return;
    {
      std::lock_guard<std::mutex> lk(bq_mu_);
      bq_stop_ = true;
    }
    bq_cv_.notify_one();
    bk_th_.join();
  }
  // tracker: the back end's statistics and step times into the totals
  void bk_merge_stats() {
    std::lock_guard<std::mutex> lk(bst_mu_);
    merge_stats(st_, bst_);
    bst_ = KfStats{};
    pf_step_s_ += bpf_step_s_, pf_step_max_s_ = std::max(pf_step_max_s_, bpf_step_max_s_), pf_steps_ += bpf_steps_;
    bpf_step_s_ = bpf_step_max_s_ = 0, bpf_steps_ = 0;
  }

  // a step's statistics into the totals (sums, and maxima where a maximum)
  static void merge_stats(KfStats& A, const KfStats& B) {
    A.loop_checks += B.loop_checks, A.loop_cands += B.loop_cands, A.loops += B.loops;
    A.rej_score += B.rej_score, A.rej_ambiguous += B.rej_ambiguous, A.rej_degenerate += B.rej_degenerate;
    A.rej_inlier += B.rej_inlier, A.rej_consistency += B.rej_consistency;
    A.optimisations += B.optimisations, A.loop_s += B.loop_s, A.lt_cloud += B.lt_cloud, A.lt_grid += B.lt_grid, A.lt_blur += B.lt_blur,
    A.lt_coarse += B.lt_coarse, A.lt_refine += B.lt_refine,
    A.lt_pyr += B.lt_pyr, A.lt_bnb += B.lt_bnb, A.bnb_nodes += B.bnb_nodes, A.bnb_nodes2 += B.bnb_nodes2, A.lt_bnb2 += B.lt_bnb2, A.pyr_built += B.pyr_built,
    A.pyr_hits += B.pyr_hits, A.opt_s += B.opt_s;
    A.pyr_mb_max = std::max(A.pyr_mb_max, B.pyr_mb_max);
    for (int q = 0; q < 5; ++q) A.loops_src[q] += B.loops_src[q];
    A.cand_sc += B.cand_sc, A.sc_queries += B.sc_queries;
    // the adaptive search's counters (places is counted by the tracker)
    A.cand_radius += B.cand_radius, A.cand_overlap += B.cand_overlap, A.cand_place += B.cand_place;
    A.wide_checks += B.wide_checks, A.big_held += B.big_held, A.big_confirmed += B.big_confirmed;
    A.big_expired += B.big_expired, A.big_rej_nb += B.big_rej_nb, A.degen_hidden += B.degen_hidden;
    A.degen_kept += B.degen_kept, A.ridge_kept += B.ridge_kept, A.rej_degen_big += B.rej_degen_big;
    A.max_win_t = std::max(A.max_win_t, B.max_win_t), A.max_win_r = std::max(A.max_win_r, B.max_win_r);
    A.max_big_t = std::max(A.max_big_t, B.max_big_t), A.max_big_r = std::max(A.max_big_r, B.max_big_r);
    A.max_opt_correction = std::max(A.max_opt_correction, B.max_opt_correction);
  }


  bool adaptive() const { return kp_.lc_adapt || kp_.lc_overlap || kp_.lc_places || kp_.lc_sc || !kp_.lc_radius_src; }

  // ---- adaptive search ---------------------------------------------------------------------------------------------
  // relative uncertainty (translation, heading sigma) between keyframes a and b along the chain: the front end's
  // translation variance plus the lateral error a heading error makes over the path between them (L sigma / sqrt 3)
  static void chain_unc(const Snap& sn, int a, int b, double& vt, double& vr) {
    if (a > b) std::swap(a, b);
    const KfRec& A = *sn.K[a];
    const KfRec& B = *sn.K[b];
    vr = std::max(B.uth - A.uth, 0.0);
    const double L = B.path - A.path;
    vt = std::max(B.ucum - A.ucum, 0.0) + L * L * vr / 3.0;
  }
  // the uncertainty between every submap origin and the current keyframe: a shortest path over the submap graph
  // (consecutive submaps along the chain, and every accepted loop: a well-closed area stays certain however long ago
  // it was seen). The path minimises the heading variance (it adds exactly along a path); the path length and the
  // front end's translation variance are carried along it, and the translation sigma is that variance plus the
  // lateral error the heading makes over the path: L^2 sigma_th^2 / 3.
  void submap_unc(const Snap& sn, int cur, std::vector<double>& UT, std::vector<double>& UR) const {
    const int nsub = (int)sn.starts.size();
    std::vector<double> vr(nsub, 1e300), L(nsub, 0), vu(nsub, 0);
    std::vector<std::vector<std::array<double, 4>>> adj(nsub);  // to, heading var, path length, translation var
    auto seg = [&](int a, int b, double& r, double& l, double& u) {
      const KfRec& A = *sn.K[std::min(a, b)];
      const KfRec& B = *sn.K[std::max(a, b)];
      r = std::max(B.uth - A.uth, 0.0), l = B.path - A.path, u = std::max(B.ucum - A.ucum, 0.0);
    };
    for (int q = 0; q + 1 < nsub; ++q) {
      double r, l, u;
      seg(sn.starts[q], sn.starts[q + 1], r, l, u);
      adj[q].push_back({(double)q + 1, r, l, u});
      adj[q + 1].push_back({(double)q, r, l, u});
    }
    const double lr = kp_.lc_sig_r * kp_.lc_sig_r, lt = kp_.lc_sig_t * kp_.lc_sig_t;
    for (const auto& [p, q] : sn.loops) {
      if (p > cur || q > cur) continue;
      const int a = sn.K[p]->submap, b = sn.K[q]->submap;
      if (a == b || a >= nsub || b >= nsub) continue;
      // the loop ties keyframe p (submap a's origin) to q; q is inside submap b: its offset to b's origin along the chain
      double r, l, u;
      seg(sn.starts[b], q, r, l, u);
      adj[a].push_back({(double)b, r + lr, l, u + lt});
      adj[b].push_back({(double)a, r + lr, l, u + lt});
    }
    const int sc = sn.K[cur]->submap;
    {
      double r, l, u;
      seg(sn.starts[sc], cur, r, l, u);
      vr[sc] = r, L[sc] = l, vu[sc] = u;
    }
    std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<>> pq;
    pq.push({vr[sc], sc});
    while (!pq.empty()) {
      const auto [d, v] = pq.top();
      pq.pop();
      if (d > vr[v]) continue;
      for (const auto& e : adj[v]) {
        const int w = (int)e[0];
        if (vr[v] + e[1] < vr[w]) {
          vr[w] = vr[v] + e[1], L[w] = L[v] + e[2], vu[w] = vu[v] + e[3];
          pq.push({vr[w], w});
        }
      }
    }
    UT.assign(nsub, 0), UR.assign(nsub, 0);
    for (int q = 0; q < nsub; ++q) {
      UR[q] = std::sqrt(vr[q]);
      UT[q] = std::sqrt(vu[q] + L[q] * L[q] * vr[q] / 3.0);
    }
  }

  // a submap's footprint: its occupied ov_cell cells in its origin's frame (sorted keys), made once it is closed
  const std::vector<int64_t>& footprint(const Snap& sn, int sm) const {
    if ((int)footprint_.size() <= sm) footprint_.resize(sm + 1);
    std::vector<int64_t>& F = footprint_[sm];
    if (F.empty()) {
      std::vector<float> X, Y;
      submap_cloud(sn, sm, X, Y);
      for (size_t i = 0; i < X.size(); ++i)
        F.push_back(cell_key((int)std::floor(X[i] / kp_.ov_cell), (int)std::floor(Y[i] / kp_.ov_cell)));
      std::sort(F.begin(), F.end());
      F.erase(std::unique(F.begin(), F.end()), F.end());
      if (F.empty()) F.push_back(INT64_MIN);
    }
    return F;
  }
  // (unsigned: shifting a negative value left is undefined in C++17)
  static int64_t cell_key(int i, int j) { return (int64_t)(((uint64_t)(uint32_t)i << 32) | (uint32_t)j); }
  // the fraction of the query points (current keyframe's frame) that fall on the submap's footprint (or next to it)
  double overlap(const Snap& sn, int sm, int cur, const std::vector<float>& qx, const std::vector<float>& qy) const {
    const std::vector<int64_t>& F = footprint(sn, sm);
    const Pose T = comp(inv(sn.P[sn.starts[sm]]), sn.P[cur]);
    const double c = std::cos(T.t), s = std::sin(T.t);
    int hit = 0;
    for (size_t i = 0; i < qx.size(); ++i) {
      const int ci = (int)std::floor((T.x + c * qx[i] - s * qy[i]) / kp_.ov_cell);
      const int cj = (int)std::floor((T.y + s * qx[i] + c * qy[i]) / kp_.ov_cell);
      bool on = false;
      for (int di = -1; di <= 1 && !on; ++di)
        for (int dj = -1; dj <= 1 && !on; ++dj) on = std::binary_search(F.begin(), F.end(), cell_key(ci + di, cj + dj));
      hit += on;
    }
    return qx.empty() ? 0.0 : (double)hit / qx.size();
  }

  // a place's descriptor: occupancy on a polar grid (10 rings to 12 m x 72 sectors of 5 degrees) around keyframe k,
  // from the keyframes within `back` m of path before it and `fwd` m after it, in k's frame
  static constexpr int kNr = 10, kNs = 72;
  using Desc = std::array<uint8_t, kNr * kNs>;
  static Desc place_desc(const Snap& sn, int k, double back, double fwd) {
    Desc D{};
    const double rmax = 12.0, p0 = sn.K[k]->path;
    int a = k, b = k;
    while (a > 0 && p0 - sn.K[a - 1]->path <= back) --a;
    while (b + 1 < (int)sn.K.size() && sn.K[b + 1]->path - p0 <= fwd) ++b;
    const Pose ik = inv(sn.P[k]);
    for (int j = a; j <= b; ++j) {
      const Pose T = comp(ik, sn.P[j]);
      const double c = std::cos(T.t), s = std::sin(T.t);
      const KfRec& R = *sn.K[j];
      for (size_t i = 0; i < R.px.size(); i += 2) {
        const double x = T.x + c * R.px[i] - s * R.py[i], y = T.y + s * R.px[i] + c * R.py[i], r = std::hypot(x, y);
        if (r < 0.3 || r >= rmax) continue;
        const int ring = (int)(r / rmax * kNr), sec = (int)((std::atan2(y, x) + M_PI) / (2 * M_PI) * kNs) % kNs;
        D[ring * kNs + sec] = 1;
      }
    }
    return D;
  }
  // the share of the query's cells found in the (dilated) database place under the best rotation; rot: the heading of
  // the query keyframe in the database keyframe's frame
  static double desc_match(const Desc& q, const Desc& dil, double& rot) {
    int nq = 0;
    for (uint8_t v : q) nq += v;
    if (nq < 25) return 0;
    double best = 0;
    for (int sh = 0; sh < kNs; ++sh) {
      int hit = 0;
      for (int r = 0; r < kNr; ++r)
        for (int a = 0; a < kNs; ++a) hit += q[r * kNs + (a + sh) % kNs] & dil[r * kNs + a];
      if (hit > best) best = hit, rot = -sh * 2 * M_PI / kNs;
    }
    rot = wrap(rot);
    return best / nq;
  }
  static Desc dilate(const Desc& d) {
    Desc o{};
    for (int r = 0; r < kNr; ++r)
      for (int a = 0; a < kNs; ++a)
        if (d[r * kNs + a])
          for (int dr = -1; dr <= 1; ++dr)
            for (int da = -1; da <= 1; ++da) {
              const int rr = r + dr;
              if (rr >= 0 && rr < kNr) o[rr * kNs + (a + da + kNs) % kNs] = 1;
            }
    return o;
  }

  // the recent stretch (keyframes within stretch_m of path before cur) against the older map (submaps before the
  // stretch, near either placement): the share of its points on occupied 0.1 m cells (dilated one cell), as it is
  // (s0) and moved by the correction D (sD)
  void neighbourhood_fit(const Snap& sn, int cur, const Pose& D, double& s0, double& sD) const {
    const double cs = 0.1;
    const bool sided = kp_.lc_free_side;  // cells keyed by orientation channel too: a wall fits only its own side
    int a = cur;
    while (a > 0 && sn.K[cur]->path - sn.K[a - 1]->path <= kp_.stretch_m) --a;
    std::vector<double> X, Y, A;
    for (int k = a; k <= cur; k += 2) {
      const Pose& T = sn.P[k];
      const double c = std::cos(T.t), s2 = std::sin(T.t);
      const KfRec& R = *sn.K[k];
      for (size_t j = 0; j < R.px.size(); j += 3) {
        X.push_back(T.x + c * R.px[j] - s2 * R.py[j]), Y.push_back(T.y + s2 * R.px[j] + c * R.py[j]);
        A.push_back(sided && j < R.na.size() ? R.na[j] + T.t : 0.0);
      }
    }
    const Pose Pc = sn.P[cur], Pd = comp(D, Pc);
    const int last_sm = sn.K[a]->submap - 1;  // older than the stretch
    auto key = [&](int i, int j, int b) {
      return ((int64_t)(i + (1 << 23)) << 27) | ((int64_t)(j + (1 << 23)) << 3) | (int64_t)b;
    };
    std::vector<int64_t> occ;
    for (int sm = 0; sm < last_sm; ++sm) {
      const Pose& O = sn.P[sn.starts[sm]];
      if (std::hypot(O.x - Pc.x, O.y - Pc.y) > kp_.stretch_m + 15 && std::hypot(O.x - Pd.x, O.y - Pd.y) > kp_.stretch_m + 15)
        continue;
      const int b = sm + 1 < (int)sn.starts.size() ? sn.starts[sm + 1] : (int)sn.K.size();
      for (int k = sn.starts[sm]; k < b; k += 2) {
        const Pose& T = sn.P[k];
        const double c = std::cos(T.t), s2 = std::sin(T.t);
        const KfRec& R = *sn.K[k];
        for (size_t j = 0; j < R.px.size(); j += 2) {
          const int ci = (int)std::floor((T.x + c * R.px[j] - s2 * R.py[j]) / cs);
          const int cj = (int)std::floor((T.y + s2 * R.px[j] + c * R.py[j]) / cs);
          occ.push_back(key(ci, cj, sided && j < R.na.size() ? side_bin(R.na[j] + T.t) : 0));
        }
      }
    }
    std::sort(occ.begin(), occ.end());
    occ.erase(std::unique(occ.begin(), occ.end()), occ.end());
    if (occ.empty() || X.empty()) { s0 = sD = 0; return; }
    auto on = [&](double x, double y, double ang) {
      const int ci = (int)std::floor(x / cs), cj = (int)std::floor(y / cs);
      const int b = sided ? side_bin(ang) : 0;
      const int bs[3] = {b, (b + 1) & 3, (b + 3) & 3};
      for (int q = 0; q < (sided ? 3 : 1); ++q)
        for (int di = -1; di <= 1; ++di)
          for (int dj = -1; dj <= 1; ++dj)
            if (std::binary_search(occ.begin(), occ.end(), key(ci + di, cj + dj, bs[q]))) return true;
      return false;
    };
    const double c = std::cos(D.t), s2 = std::sin(D.t);
    int h0 = 0, hD = 0;
    for (size_t i = 0; i < X.size(); ++i) {
      h0 += on(X[i], Y[i], A[i]);
      hD += on(D.x + c * X[i] - s2 * Y[i], D.y + s2 * X[i] + c * Y[i], A[i] + D.t);
    }
    s0 = (double)h0 / X.size(), sD = (double)hD / X.size();
  }

  // old enough in time, or far enough back along the path (from the submap's last keyframe)
  bool eligible(const Snap& sn, int sm, int cur) const {
    const int o = sn.starts[sm];
    if (sn.K[cur]->t - sn.K[o]->t >= kp_.lc_min_age) return true;
    const int last = (sm + 1 < (int)sn.starts.size() ? sn.starts[sm + 1] : (int)sn.K.size()) - 1;
    return sn.K[cur]->path - sn.K[last]->path >= kp_.lc_min_path;
  }

  struct Cand {
    int sm;
    Pose T0;  // the query keyframe in the submap origin's frame: the search centre
    double wt, wr;
    int src;  // 0 radius, 1 overlap, 2 place
    double key;
    bool wide;
  };

  // ---- Scan Context (planar): descriptors cached per keyframe (the worker owns the cache, as with places)
  static constexpr int kScR = 20, kScS = 60;
  struct ScDesc {
    std::array<uint8_t, kScR * kScS> d{};
    std::array<float, kScR> ring{};
    std::array<float, kScS> sec{};
    int n = 0;
  };
  ScDesc sc_desc(const Snap& sn, int k) const {
    ScDesc D;
    const double p0 = sn.K[k]->path;
    int a = k;
    while (a > 0 && p0 - sn.K[a - 1]->path <= kp_.sc_back) --a;
    const Pose ik = inv(sn.P[k]);
    for (int j = a; j <= k; ++j) {
      const Pose T = comp(ik, sn.P[j]);
      const double c = std::cos(T.t), s = std::sin(T.t);
      const KfRec& R = *sn.K[j];
      for (size_t i = 0; i < R.px.size(); i += 2) {
        const double x = T.x + c * R.px[i] - s * R.py[i], y = T.y + s * R.px[i] + c * R.py[i], r = std::hypot(x, y);
        if (r < 0.3 || r >= kp_.sc_rmax) continue;
        const int ring = std::min(kScR - 1, (int)(r / kp_.sc_rmax * kScR));
        const int sec = (int)((std::atan2(y, x) + M_PI) / (2 * M_PI) * kScS) % kScS;
        uint8_t& b = D.d[ring * kScS + sec];
        D.n += !b, b = 1;
      }
    }
    for (int r = 0; r < kScR; ++r)
      for (int a2 = 0; a2 < kScS; ++a2) D.ring[r] += D.d[r * kScS + a2] / (float)kScS, D.sec[a2] += D.d[r * kScS + a2] / (float)kScR;
    return D;
  }
  // 1 - mean cosine of the columns (sectors) both have, the query's turned by sh sectors
  static double sc_dist(const ScDesc& q, const ScDesc& d, int sh) {
    double sum = 0;
    int nc = 0;
    for (int a = 0; a < kScS; ++a) {
      const int qa = (a + sh) % kScS;
      double dot = 0, nq = 0, nd = 0;
      for (int r = 0; r < kScR; ++r) {
        const double u = q.d[r * kScS + qa], v = d.d[r * kScS + a];
        dot += u * v, nq += u * u, nd += v * v;
      }
      if (nq == 0 || nd == 0) continue;
      sum += dot / std::sqrt(nq * nd), ++nc;
    }
    return nc ? 1.0 - sum / nc : 2.0;
  }
  void sc_candidates(const Snap& sn, int cur, const std::vector<double>& UT, const std::vector<double>& UR,
                     std::vector<Cand>& out, KfStats& st) const {
    if ((int)sc_db_.size() < (int)sn.K.size()) sc_db_.resize(sn.K.size()), sc_ok_.resize(sn.K.size(), 0);
    const int nsub = (int)sn.starts.size();
    const ScDesc q = sc_desc(sn, cur);
    if (q.n < 30) return;
    st.sc_queries++;
    // ring-key nearest neighbours among eligible keyframes of closed submaps
    std::vector<std::pair<double, int>> nn;
    for (int m = 0; m < cur; ++m) {
      const int sm = sn.K[m]->submap;
      if (sm >= nsub - kp_.render_submaps - 1 || !eligible(sn, sm, cur)) continue;
      if (!sc_ok_[m]) sc_db_[m] = sc_desc(sn, m), sc_ok_[m] = 1;
      if (sc_db_[m].n < 30) continue;
      double d2 = 0;
      for (int r = 0; r < kScR; ++r) d2 += (q.ring[r] - sc_db_[m].ring[r]) * (q.ring[r] - sc_db_[m].ring[r]);
      nn.push_back({d2, m});
    }
    if ((int)nn.size() > kp_.sc_knn) std::partial_sort(nn.begin(), nn.begin() + kp_.sc_knn, nn.end()), nn.resize(kp_.sc_knn);
    std::vector<Cand> got;
    for (const auto& [d2, m] : nn) {
      const ScDesc& D = sc_db_[m];
      int best_sh = 0;
      double bk = 1e18;
      for (int sh = 0; sh < kScS; ++sh) {  // sector-key alignment
        double e = 0;
        for (int a = 0; a < kScS; ++a) e += (q.sec[(a + sh) % kScS] - D.sec[a]) * (q.sec[(a + sh) % kScS] - D.sec[a]);
        if (e < bk) bk = e, best_sh = sh;
      }
      double dist = 2;
      int sh_best = best_sh;
      for (int dsh = -3; dsh <= 3; ++dsh) {
        const int sh = (best_sh + dsh + kScS) % kScS;
        const double dd = sc_dist(q, D, sh);
        if (dd < dist) dist = dd, sh_best = sh;
      }
      if (dist > kp_.sc_thr) continue;
      const double rot = wrap(-sh_best * 2 * M_PI / kScS);
      const Pose target = comp(sn.P[m], Pose{0, 0, rot});
      const int sm = sn.K[m]->submap;
      if (kp_.sc_gate) {  // plausible given the uncertainty between the matched keyframe and now?
        double ut = UT[sm], ur = UR[sm];
        const KfRec& A = *sn.K[sn.starts[sm]];
        const KfRec& B = *sn.K[m];
        const double r2 = std::max(B.uth - A.uth, 0.0), l = B.path - A.path;
        ur = std::sqrt(ur * ur + r2), ut = std::sqrt(ut * ut + std::max(B.ucum - A.ucum, 0.0) + l * l * r2 / 3.0);
        const Pose& KP = sn.P[cur];
        if (std::hypot(target.x - KP.x, target.y - KP.y) > kp_.u_k * ut + kp_.sc_win_t + 1.0 ||
            std::fabs(wrap(target.t - KP.t)) > kp_.u_k * ur + kp_.sc_win_r + 0.17)
          continue;
      }
      if (cur - last_wide_[sm] < kp_.wide_recheck_kf) continue;
      bool dup = false;
      for (const Cand& g : got) dup |= g.sm == sm;
      if (dup) continue;
      got.push_back({sm, comp(inv(sn.P[sn.starts[sm]]), target), kp_.sc_win_t, kp_.sc_win_r, 4, dist, true});
    }
    std::sort(got.begin(), got.end(), [](const Cand& a, const Cand& b) { return a.key < b.key; });
    if ((int)got.size() > kp_.sc_max_cand) got.resize(kp_.sc_max_cand);
    out.insert(out.end(), got.begin(), got.end());
  }

  void search_adaptive(const Snap& sn, int cur, std::vector<GEdge>& found, KfStats& st, VoxelMap& scratch) const {
    const auto t0 = std::chrono::steady_clock::now();
    st.loop_checks++;
    const Pose& KP = sn.P[cur];
    const int nsub = (int)sn.starts.size();
    if ((int)last_wide_.size() < nsub) last_wide_.resize(nsub, -1000000);
    // the query: the current keyframe and a few before it, in the current keyframe's frame
    std::vector<float> QX, QY, QA, qx, qy;
    {
      const Pose ic = inv(KP);
      for (int k = std::max(0, cur - kp_.lc_query_kf); k <= cur; ++k) {
        const Pose T = comp(ic, sn.P[k]);
        const double c = std::cos(T.t), s = std::sin(T.t);
        const KfRec& R = *sn.K[k];
        for (size_t j = 0; j < R.px.size(); ++j) {
          QX.push_back((float)(T.x + c * R.px[j] - s * R.py[j]));
          QY.push_back((float)(T.y + s * R.px[j] + c * R.py[j]));
          if (kp_.lc_free_side) QA.push_back(j < R.na.size() ? (float)(R.na[j] + T.t) : 0.f);
        }
      }
      const size_t step = std::max<size_t>(1, QX.size() / 200);
      for (size_t i = 0; i < QX.size(); i += step) qx.push_back(QX[i]), qy.push_back(QY[i]);
    }
    std::vector<Cand> est, pl;
    std::vector<double> UT, UR;
    if (kp_.lc_adapt || kp_.lc_places || kp_.lc_sc) submap_unc(sn, cur, UT, UR);
    for (int sm = 0; sm < nsub - kp_.render_submaps - 1; ++sm) {  // closed submaps not in the local map
      const int o = sn.starts[sm];
      if (!eligible(sn, sm, cur)) continue;
      double ut = 0, ur = 0;
      if (kp_.lc_adapt) ut = UT[sm], ur = UR[sm];
      const double wt = kp_.lc_adapt ? std::clamp(kp_.u_k * ut, kp_.lc_win_t, kp_.lc_win_t_max) : kp_.lc_win_t;
      const double wr = kp_.lc_adapt ? std::clamp(kp_.u_k * ur, kp_.lc_win_r, kp_.lc_win_r_max) : kp_.lc_win_r;
      const double radius =
          kp_.lc_adapt ? std::clamp(kp_.lc_radius + kp_.u_k * ut, kp_.lc_radius, kp_.lc_radius_max) : kp_.lc_radius;
      const double d = std::hypot(KP.x - sn.P[o].x, KP.y - sn.P[o].y);
      int src = -1;
      double key = d;
      if (kp_.lc_radius_src && d < radius) src = 0;
      if (kp_.lc_overlap && d < radius + 60.0) {
        // the trajectory passes near the submap's keyframes, or the current scans fall on its footprint
        const int end = sm + 1 < nsub ? sn.starts[sm + 1] : (int)sn.K.size();
        double dmin = 1e18;
        for (int k = o; k < end; k += 2) dmin = std::min(dmin, std::hypot(KP.x - sn.P[k].x, KP.y - sn.P[k].y));
        const double reach = kp_.ov_dist + (kp_.lc_adapt ? kp_.u_k * ut : 0.0);
        if (dmin < reach) {
          key = std::min(key, dmin);
          if (src < 0) src = 1;
        } else if (src < 0 && dmin < reach + 15.0 && overlap(sn, sm, cur, qx, qy) >= kp_.ov_min) {
          src = 1;
          key = dmin;
        }
      }
      if (src < 0) continue;
      const bool wide = wt > kp_.lc_win_t * 1.001 || wr > kp_.lc_win_r * 1.001;
      if (wide && cur - last_wide_[sm] < kp_.wide_recheck_kf) continue;
      est.push_back({sm, comp(inv(sn.P[o]), KP), wt, wr, src, key, wide});
    }
    std::sort(est.begin(), est.end(), [](const Cand& a, const Cand& b) { return a.key < b.key; });
    const int ncand = kp_.lc_adapt ? kp_.lc_max_cand_adapt : kp_.lc_max_cand;
    if ((int)est.size() > ncand) est.resize(ncand);
    // places: when the current keyframe is (just after) a place, its descriptor against every older place
    if (kp_.lc_places && !sn.places.empty() && sn.places.back() > cur - kp_.lc_every) {
      const Desc q = place_desc(sn, cur, 8.0, 0.0);
      if ((int)place_desc_.size() < (int)sn.places.size()) place_desc_.resize(sn.places.size()), place_desc_ok_.resize(sn.places.size(), 0);
      for (size_t pi = 0; pi < sn.places.size(); ++pi) {
        const int p = sn.places[pi];
        if (p >= cur || (sn.K[cur]->t - sn.K[p]->t < kp_.lc_min_age && sn.K[cur]->path - sn.K[p]->path < kp_.lc_min_path))
          continue;
        const int sm = sn.K[p]->submap;
        if (sm >= nsub - kp_.render_submaps - 1) continue;
        if (!place_desc_ok_[pi]) {  // both sides of the place, once the path after it is there
          place_desc_[pi] = dilate(place_desc(sn, p, 8.0, 8.0));
          place_desc_ok_[pi] = sn.K.back()->path - sn.K[p]->path > 8.0;
        }
        double rot = 0;
        const double sim = desc_match(q, place_desc_[pi], rot);
        if (sim < kp_.pl_min_sim) continue;
        // plausible given the uncertainty between the place and now?
        const Pose target = comp(sn.P[p], Pose{0, 0, rot});
        double ut = UT[sm], ur = UR[sm];
        {  // from the submap's origin to the place along the chain
          const KfRec& A = *sn.K[sn.starts[sm]];
          const KfRec& B = *sn.K[p];
          const double r = std::max(B.uth - A.uth, 0.0), l = B.path - A.path;
          ur = std::sqrt(ur * ur + r);
          ut = std::sqrt(ut * ut + std::max(B.ucum - A.ucum, 0.0) + l * l * r / 3.0);
        }
        if (std::hypot(target.x - KP.x, target.y - KP.y) > kp_.u_k * ut + kp_.pl_win_t + 1.0 ||
            std::fabs(wrap(target.t - KP.t)) > kp_.u_k * ur + kp_.pl_win_r + 0.17)
          continue;
        if (cur - last_wide_[sm] < kp_.wide_recheck_kf) continue;
        pl.push_back({sm, comp(inv(sn.P[sn.starts[sm]]), target), kp_.pl_win_t, kp_.pl_win_r, 2, -sim, true});
      }
      std::sort(pl.begin(), pl.end(), [](const Cand& a, const Cand& b) { return a.key < b.key; });
      if ((int)pl.size() > kp_.pl_max_cand) pl.resize(kp_.pl_max_cand);
    }
    if (kp_.lc_sc) sc_candidates(sn, cur, UT, UR, pl, st);
    std::vector<Cand> all = est;
    for (const Cand& c : pl) {  // a place candidate for a submap already searched around the same pose is redundant
      bool dup = false;
      for (const Cand& e : est)
        dup |= e.sm == c.sm && std::hypot(e.T0.x - c.T0.x, e.T0.y - c.T0.y) < e.wt && std::fabs(wrap(e.T0.t - c.T0.t)) < e.wr;
      if (!dup) all.push_back(c);
    }
    for (const Cand& c : all) {
      struct Acc {  // the loops this candidate added, by its source (counted however the body ends)
        std::vector<GEdge>& f;
        size_t n0;
        int* by;
        ~Acc() { by[0] += (int)(f.size() - n0); }
      } acc{found, found.size(), &st.loops_src[c.src < 0 || c.src > 4 ? 3 : c.src]};
      st.loop_cands++;
      (c.src == 0 ? st.cand_radius : c.src == 1 ? st.cand_overlap : c.src == 4 ? st.cand_sc : st.cand_place)++;
      if (c.wide) st.wide_checks++, last_wide_[c.sm] = cur;
      st.max_win_t = std::max(st.max_win_t, c.wt), st.max_win_r = std::max(st.max_win_r, c.wr);
      GEdge e;
      if (!match_at(sn, c.sm, c.src == 2 || c.src == 4 ? 1 : 0, cur, c.T0, c.wt, c.wr, c.wide, QX, QY, e, st, scratch, QA)) continue;
      // the correction it implies for the query keyframe: small ones are loops as before; big ones wait for a second
      Pose target = comp(sn.P[e.a], e.z);
      double dt = std::hypot(target.x - KP.x, target.y - KP.y);
      const double dr = std::fabs(wrap(target.t - KP.t));
      if (e.degen) {  // a corridor match: only its sideways and heading correction count
        const double ax = sn.P[e.a].t + e.axis;
        const double lat = -std::sin(ax) * (target.x - KP.x) + std::cos(ax) * (target.y - KP.y);
        if (std::fabs(lat) <= kp_.big_t && dr <= kp_.big_r) {
          found.push_back(e), st.loops++, st.degen_kept++, ev_loop("degen", sn, cur, e, c.src, c.wt, c.wr);
          continue;
        }
        if (!kp_.lc_pair_info) {
          st.rej_degen_big++, ev_loop("degen_big", sn, cur, e, c.src, c.wt, c.wr);
          continue;
        }
        // corridor-aware: a big corridor correction waits for a partner like any big one, with its along-corridor
        // part (unknown) removed: the target moved across the corridor only
        target = {KP.x - std::sin(ax) * lat, KP.y + std::cos(ax) * lat, target.t};
        dt = std::fabs(lat);
      }
      if (dt <= kp_.big_t && dr <= kp_.big_r) {
        found.push_back(e);
        st.loops++;
        ev_loop("ok", sn, cur, e, c.src, c.wt, c.wr);
        continue;
      }
      const Pose D = comp(target, inv(KP));
      // does the correction explain the neighbourhood? the recent stretch on the older map, with and without it
      double s0 = 0, sD = 0;
      neighbourhood_fit(sn, cur, D, s0, sD);
      if (sD < kp_.nb_min || sD < s0 + kp_.nb_gain) {
        st.big_rej_nb++;
        ev_loop("nb", sn, cur, e, c.src, c.wt, c.wr);
        continue;
      }
      bool agreed = false;
      for (size_t h = 0; h < held_.size() && !agreed; ++h) {
        const Held& H = held_[h];
        const int dsub = std::abs(sn.K[H.e.a]->submap - sn.K[e.a]->submap);
        const bool independent = dsub >= 2 || sn.K[cur]->path - sn.K[H.cur]->path > 3.0 ||
                                 (kp_.lc_indep && (dsub >= 1 || std::fabs(wrap(sn.P[cur].t - sn.P[H.cur].t)) > 0.52));
        if (!independent || cur - H.cur < 3) continue;
        const Pose a1 = comp(D, KP), a2 = comp(H.D, KP);
        double ddx = a1.x - a2.x, ddy = a1.y - a2.y;
        if (kp_.lc_pair_info)  // a corridor member says nothing along its corridor: compare across it only
          for (const GEdge* g : std::initializer_list<const GEdge*>{&e, &H.e})
            if (g->degen) {
              const double w = sn.P[g->a].t + g->axis, ux = std::cos(w), uy = std::sin(w), al = ddx * ux + ddy * uy;
              ddx -= al * ux, ddy -= al * uy;
            }
        if (std::fabs(wrap(D.t - H.D.t)) > kp_.agree_r || std::hypot(ddx, ddy) > kp_.agree_t) continue;
        GEdge e1 = H.e, e2 = e;
        e1.trusted = e2.trusted = true;
        found.push_back(e1), found.push_back(e2);
        st.loops += 2, st.big_confirmed++;
        ev_loop("big", sn, cur, e, c.src, c.wt, c.wr);
        st.max_big_t = std::max(st.max_big_t, dt), st.max_big_r = std::max(st.max_big_r, dr);
        held_.erase(held_.begin() + (long)h);
        agreed = true;
      }
      if (!agreed) held_.push_back({e, D, cur}), st.big_held++, ev_loop("held", sn, cur, e, c.src, c.wt, c.wr);
    }
    for (size_t h = 0; h < held_.size();)
      if (cur - held_[h].cur > kp_.agree_kf) {
        if (ev_) {
          char buf[96];
          std::snprintf(buf, sizeof(buf), "{\"e\":\"expired\",\"i\":%d,\"of\":%d}\n", sn.K[cur]->scan, sn.K[held_[h].cur]->scan);
          ev_out(buf);
        }
        held_.erase(held_.begin() + (long)h), st.big_expired++;
      }
      else ++h;
    st.loop_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

  void search_loops(const Snap& sn, int cur, std::vector<GEdge>& found, KfStats& st, VoxelMap& scratch) const {
    if (adaptive()) {
      search_adaptive(sn, cur, found, st, scratch);
      return;
    }
    const auto t0 = std::chrono::steady_clock::now();
    st.loop_checks++;
    const Pose& KP = sn.P[cur];
    std::vector<std::pair<double, int>> cand;
    const int nsub = (int)sn.starts.size();
    for (int sm = 0; sm < nsub - kp_.render_submaps - 1; ++sm) {  // closed submaps not in the local map
      const int o = sn.starts[sm];
      if (sn.K[cur]->t - sn.K[o]->t < kp_.lc_min_age) continue;
      const double d = std::hypot(KP.x - sn.P[o].x, KP.y - sn.P[o].y);
      if (d < kp_.lc_radius) cand.push_back({d, sm});
    }
    std::sort(cand.begin(), cand.end());
    if (cand.size() > (size_t)kp_.lc_max_cand) cand.resize(kp_.lc_max_cand);
    if (!cand.empty()) {
      // query: the current keyframe and a few before it, in the current keyframe's frame
      std::vector<float> QX, QY;
      const Pose ic = inv(KP);
      for (int k = std::max(0, cur - kp_.lc_query_kf); k <= cur; ++k) {
        const Pose T = comp(ic, sn.P[k]);
        const double c = std::cos(T.t), s = std::sin(T.t);
        const KfRec& R = *sn.K[k];
        for (size_t j = 0; j < R.px.size(); ++j) {
          QX.push_back((float)(T.x + c * R.px[j] - s * R.py[j]));
          QY.push_back((float)(T.y + s * R.px[j] + c * R.py[j]));
        }
      }
      for (auto& c : cand) {
        st.loop_cands++;
        match_loop(sn, c.second, cur, QX, QY, found, st, scratch);
      }
    }
    st.loop_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

  static bool inv3(const double A[3][3], double B[3][3]) {
    const double c00 = A[1][1] * A[2][2] - A[1][2] * A[2][1], c01 = A[1][2] * A[2][0] - A[1][0] * A[2][2],
                 c02 = A[1][0] * A[2][1] - A[1][1] * A[2][0];
    const double det = A[0][0] * c00 + A[0][1] * c01 + A[0][2] * c02;
    if (std::fabs(det) < 1e-300) return false;
    const double id = 1.0 / det;
    B[0][0] = c00 * id, B[1][0] = c01 * id, B[2][0] = c02 * id;
    B[0][1] = (A[0][2] * A[2][1] - A[0][1] * A[2][2]) * id, B[1][1] = (A[0][0] * A[2][2] - A[0][2] * A[2][0]) * id;
    B[2][1] = (A[0][1] * A[2][0] - A[0][0] * A[2][1]) * id;
    B[0][2] = (A[0][1] * A[1][2] - A[0][2] * A[1][1]) * id, B[1][2] = (A[0][2] * A[1][0] - A[0][0] * A[1][2]) * id;
    B[2][2] = (A[0][0] * A[1][1] - A[0][1] * A[1][0]) * id;
    return true;
  }

  void match_loop(const Snap& sn, int sm, int cur, const std::vector<float>& QX, const std::vector<float>& QY,
                  std::vector<GEdge>& found, KfStats& st, VoxelMap& scratch) const {
    GEdge e;
    if (match_at(sn, sm, 0, cur, comp(inv(sn.P[sn.starts[sm]]), sn.P[cur]), kp_.lc_win_t, kp_.lc_win_r, false, QX, QY, e,
                 st, scratch)) {
      found.push_back(e);
      st.loops++;
      ev_loop("ok", sn, cur, e, 3, kp_.lc_win_t, kp_.lc_win_r);
    }
  }

  // the query (current keyframe's frame) against submap sm (span: with its neighbours each side) around T0 (the
  // query keyframe in the submap origin's frame), within +-wt / +-wr. Not wide: one correlative sweep then a finer one
  // (the fixed search). Wide: a coarse sweep on a blurred grid (steps a twelfth of the window), its best distinct
  // peaks refined as above, the ambiguity judged among the refined peaks; stricter score and uniqueness.
  bool match_at(const Snap& sn, int sm, int span, int cur, const Pose& T0in, double wt, double wr, bool wide,
                const std::vector<float>& QX, const std::vector<float>& QY, GEdge& out, KfStats& st,
                VoxelMap& scratch, const std::vector<float>& QA = {}) const {
    using clk = std::chrono::steady_clock;
    auto lap = [t = clk::now()](double& acc) mutable {
      const auto n = clk::now();
      acc += std::chrono::duration<double>(n - t).count();
      t = n;
    };
    std::vector<float> MX, MY, MA;  // MA: the map points' normals (free-side matching)
    const bool sided = kp_.lc_free_side && QA.size() == QX.size();
    if (span == 0 && kp_.lc_merge) {
      merged_cloud(sn, sm, MX, MY, sided ? &MA : nullptr);
    } else if (span == 0) {
      submap_cloud(sn, sm, MX, MY);
      if (sided) submap_normals(sn, sm, MA);
    } else {  // neighbouring submaps too, in sm's origin frame (a place at a submap's edge)
      const int nsub = (int)sn.starts.size();
      const Pose io = inv(sn.P[sn.starts[sm]]);
      for (int q = std::max(0, sm - span); q <= std::min(nsub - kp_.render_submaps - 2, sm + span); ++q) {
        const int a = sn.starts[q], b = q + 1 < nsub ? sn.starts[q + 1] : (int)sn.K.size();
        for (int k = a; k < b; ++k) {
          const Pose T = comp(io, sn.P[k]);
          const double c = std::cos(T.t), s2 = std::sin(T.t);
          const KfRec& R = *sn.K[k];
          for (size_t j = 0; j < R.px.size(); j += 2) {
            MX.push_back((float)(T.x + c * R.px[j] - s2 * R.py[j])), MY.push_back((float)(T.y + s2 * R.px[j] + c * R.py[j]));
            if (sided) MA.push_back(j < R.na.size() ? (float)(R.na[j] + T.t) : 0.f);
          }
        }
      }
    }
    lap(st.lt_cloud);
    if (MX.size() < 200 || QX.size() < 200) return false;
    // free-side matching: 4 orientation channels; a map point is written into its own and the two neighbouring
    // channels, a query point reads its own: only the opposite side (a wall seen from behind) scores nothing
    const int nch = sided && MA.size() == MX.size() ? 4 : 1;
    auto chans = [&](size_t i, int* c) {
      if (nch == 1) { c[0] = 0; return 1; }
      const int b = side_bin(MA[i]);
      c[0] = b, c[1] = (b + 1) & 3, c[2] = (b + 3) & 3;
      return 3;
    };
    // Gaussian likelihood grid of the submap
    const double res = 0.05, sig = 0.05, m = 3 * sig + wt;
    double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
    for (size_t i = 0; i < MX.size(); ++i)
      x0 = std::min(x0, (double)MX[i]), y0 = std::min(y0, (double)MY[i]), x1 = std::max(x1, (double)MX[i]),
      y1 = std::max(y1, (double)MY[i]);
    x0 -= m, y0 -= m;
    const int nx = (int)std::ceil((x1 - x0 + m) / res) + 1, ny = (int)std::ceil((y1 - y0 + m) / res) + 1;
    const bool use_bnb = wide && kp_.lc_bnb;
    std::vector<float> grid(use_bnb ? 0 : (size_t)nx * ny * nch, 0.f);
    const int R = (int)std::ceil(3 * sig / res);
    for (size_t i = 0; i < (use_bnb ? 0 : MX.size()); ++i) {
      const int ci = (int)std::floor((MX[i] - x0) / res), cj = (int)std::floor((MY[i] - y0) / res);
      int cs[3];
      const int ncs = chans(i, cs);
      for (int dj = -R; dj <= R; ++dj)
        for (int di = -R; di <= R; ++di) {
          const int ii = ci + di, jj = cj + dj;
          if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
          const double cx = x0 + (ii + 0.5) * res - MX[i], cy = y0 + (jj + 0.5) * res - MY[i];
          const float v = (float)std::exp(-0.5 * (cx * cx + cy * cy) / (sig * sig));
          for (int q = 0; q < ncs; ++q) {
            float& cell = grid[((size_t)jj * nx + ii) * nch + cs[q]];
            cell = std::max(cell, v);
          }
        }
    }
    lap(st.lt_grid);
    double gx0 = x0, gy0 = y0, gres = res;
    int gnx = nx, gny = ny;
    auto at = [&](double x, double y, int ch) {
      const int i = (int)std::floor((x - gx0) / gres), j = (int)std::floor((y - gy0) / gres);
      return (i < 0 || j < 0 || i >= gnx || j >= gny) ? 0.f : grid[((size_t)j * gnx + i) * nch + ch];
    };
    std::vector<float> sx, sy, sa;
    const size_t stride = std::max<size_t>(1, QX.size() / 600);
    for (size_t i = 0; i < QX.size(); i += stride) {
      sx.push_back(QX[i]), sy.push_back(QY[i]);
      if (nch > 1) sa.push_back(QA[i]);
    }
    const int o = sn.starts[sm];
    const Pose T0 = T0in;
    struct Hit { double s, x, y, t; };
    // correlative sweep; rotations are independent, so they run in parallel (OpenMP), each writing its own slots
    auto sweep = [&](double cx, double cy, double ct, double wt, double wr, double stt, double str, std::vector<Hit>& h) {
      const int na = (int)std::round(wr / str), nt = (int)std::round(wt / stt), side = 2 * nt + 1;
      h.assign((size_t)(2 * na + 1) * side * side, Hit{});
#pragma omp parallel for schedule(dynamic) if (kp_.omp)
      for (int ia = -na; ia <= na; ++ia) {
        const double th = ct + ia * str, cth = std::cos(th), sth = std::sin(th);
        std::vector<float> rx(sx.size()), ry(sx.size());
        std::vector<int> qc(sx.size(), 0);
        for (size_t i = 0; i < sx.size(); ++i) {
          rx[i] = (float)(cth * sx[i] - sth * sy[i]), ry[i] = (float)(sth * sx[i] + cth * sy[i]);
          if (nch > 1) qc[i] = side_bin(sa[i] + th);
        }
        for (int ix = -nt; ix <= nt; ++ix)
          for (int iy = -nt; iy <= nt; ++iy) {
            const double tx = cx + ix * stt, ty = cy + iy * stt;
            double sc = 0;
            for (size_t i = 0; i < rx.size(); ++i) sc += at(tx + rx[i], ty + ry[i], qc[i]);
            h[((size_t)(ia + na) * side + (ix + nt)) * side + (iy + nt)] = {sc / rx.size(), tx, ty, th};
          }
      }
    };
    auto top = [](const std::vector<Hit>& h) {
      return *std::max_element(h.begin(), h.end(), [](const Hit& a, const Hit& b) { return a.s < b.s; });
    };
    std::vector<Hit> coarse, fine, refined;
    Hit best{};
    double second = 0;
    if (!wide) {
      lap(st.lt_grid);
      sweep(T0.x, T0.y, T0.t, wt, wr, 2 * kp_.lc_step_t, 2 * kp_.lc_step_r, coarse);
      lap(st.lt_coarse);
      const Hit cb = top(coarse);
      sweep(cb.x, cb.y, cb.t, 2 * kp_.lc_step_t, 2 * kp_.lc_step_r, kp_.lc_step_t, kp_.lc_step_r, fine);
      best = top(fine);
      lap(st.lt_refine);
      for (const Hit& h : coarse)
        if (std::hypot(h.x - best.x, h.y - best.y) > 0.5 || std::fabs(wrap(h.t - best.t)) > 0.087) second = std::max(second, h.s);
    } else if (use_bnb) {
      std::shared_ptr<const Pyr> py = pyramid(sn, sm, span == 0 && kp_.lc_merge ? -1 : span, nch, MX, MY, MA, wt, st);
      lap(st.lt_pyr);
      bnb_search(*py, sx, sy, sa, T0, wt, wr, best, second, kp_.wide_min_score, kp_.wide_max_second, st);
      lap(st.lt_bnb);
    } else {
      // coarse: steps a twelfth of the window, scored on a grid blurred to the step (no peak falls between samples)
      const double sct = std::max(2 * kp_.lc_step_t, wt / 12), scr = std::max(2 * kp_.lc_step_r, wr / 12);
      const double sigc = std::max(sig, 0.6 * sct), resc = std::max(res, sct / 3);
      std::vector<float> fgrid;
      fgrid.swap(grid);
      const double fx0 = x0, fy0 = y0, fres = res;
      const int fnx = nx, fny = ny;
      // the blurred grid in place of the fine one while the coarse sweep runs
      double bx0 = fx0, by0 = fy0;
      const int bnx = (int)std::ceil(fnx * fres / resc) + 1, bny = (int)std::ceil(fny * fres / resc) + 1;
      grid.assign((size_t)bnx * bny * nch, 0.f);
      const int Rc = (int)std::ceil(3 * sigc / resc);
      for (size_t i = 0; i < MX.size(); i += 2) {
        const int ci = (int)std::floor((MX[i] - bx0) / resc), cj = (int)std::floor((MY[i] - by0) / resc);
        int cs[3];
        const int ncs = chans(i, cs);
        for (int dj = -Rc; dj <= Rc; ++dj)
          for (int di = -Rc; di <= Rc; ++di) {
            const int ii = ci + di, jj = cj + dj;
            if (ii < 0 || jj < 0 || ii >= bnx || jj >= bny) continue;
            const double cx = bx0 + (ii + 0.5) * resc - MX[i], cy = by0 + (jj + 0.5) * resc - MY[i];
            const float v = (float)std::exp(-0.5 * (cx * cx + cy * cy) / (sigc * sigc));
            for (int q = 0; q < ncs; ++q) {
              float& cell = grid[((size_t)jj * bnx + ii) * nch + cs[q]];
              cell = std::max(cell, v);
            }
          }
      }
      gx0 = bx0, gy0 = by0, gres = resc, gnx = bnx, gny = bny;
      lap(st.lt_blur);
      sweep(T0.x, T0.y, T0.t, wt, wr, sct, scr, coarse);
      lap(st.lt_coarse);
      // back to the fine grid
      grid.swap(fgrid);
      gx0 = fx0, gy0 = fy0, gres = fres, gnx = fnx, gny = fny;
      // the best distinct coarse peaks, each refined
      std::sort(coarse.begin(), coarse.end(), [](const Hit& a, const Hit& b) { return a.s > b.s; });
      std::vector<Hit> peaks;
      for (const Hit& h : coarse) {
        if (peaks.size() >= 4) break;
        bool near = false;
        for (const Hit& p2 : peaks) near |= std::hypot(h.x - p2.x, h.y - p2.y) < 1.5 * sct && std::fabs(wrap(h.t - p2.t)) < 1.5 * scr;
        if (!near) peaks.push_back(h);
      }
      for (const Hit& pk : peaks) {
        std::vector<Hit> mid;
        sweep(pk.x, pk.y, pk.t, sct, scr, 2 * kp_.lc_step_t, 2 * kp_.lc_step_r, mid);
        const Hit mb = top(mid);
        sweep(mb.x, mb.y, mb.t, 2 * kp_.lc_step_t, 2 * kp_.lc_step_r, kp_.lc_step_t, kp_.lc_step_r, fine);
        refined.push_back(top(fine));
      }
      best = *std::max_element(refined.begin(), refined.end(), [](const Hit& a, const Hit& b) { return a.s < b.s; });
      lap(st.lt_refine);
      for (const Hit& h : refined)
        if (std::hypot(h.x - best.x, h.y - best.y) > 0.5 || std::fabs(wrap(h.t - best.t)) > 0.087) second = std::max(second, h.s);
    }
    const double min_score = wide ? kp_.wide_min_score : kp_.lc_min_score;
    const double max_second = wide ? kp_.wide_max_second : kp_.lc_max_second;
    if (best.s < min_score) { st.rej_score++; return false; }
    bool degen = false;
    if (second > max_second * best.s) {
      // a ridge (corridor): every near-best pose at one heading, strung along one line -> sideways and heading are
      // pinned, along the line is not. Otherwise genuinely ambiguous.
      bool ridge = false;
      if (kp_.lc_keep_degen && !wide) {
        double mx = 0, my = 0, n = 0, dth = 0;
        for (const Hit& h : coarse)
          if (h.s >= max_second * best.s) mx += h.x, my += h.y, n += 1, dth = std::max(dth, std::fabs(wrap(h.t - best.t)));
        if (n >= 3 && dth <= 0.035) {
          mx /= n, my /= n;
          double cxx = 0, cxy = 0, cyy = 0;
          for (const Hit& h : coarse)
            if (h.s >= max_second * best.s) cxx += (h.x - mx) * (h.x - mx), cxy += (h.x - mx) * (h.y - my), cyy += (h.y - my) * (h.y - my);
          cxx /= n, cxy /= n, cyy /= n;
          const double tr = 0.5 * (cxx + cyy), d = std::sqrt(std::max(0.25 * (cxx - cyy) * (cxx - cyy) + cxy * cxy, 0.0));
          ridge = std::sqrt(std::max(tr - d, 0.0)) <= 0.15 && std::sqrt(tr + d) >= 0.3;
        }
      }
      if (!ridge) { st.rej_ambiguous++; return false; }
      st.ridge_kept++;
      degen = true;
    }
    // GICP refinement against the submap's voxel statistics
    scratch.reset();  // not clear(): the result must not depend on the scratch map's history
    for (size_t i = 0; i < MX.size(); ++i) scratch.add(MX[i], MY[i]);
    Pose T{best.x, best.y, best.t};
    double kappa = 0.05, tratio = 0, inl = 0;
    double Hfin[9] = {};
    double A11 = 0, A12 = 0, A22 = 0;  // the translation information of the last iteration (its weak axis: the corridor)
    double N11 = 0, N12 = 0, N22 = 0;  // the same from the matched blocks' line normals only (no regularisation)
    std::vector<double> absr;
    for (int it = 0; it < 12; ++it) {
      scratch.new_scan();
      double H[6][6] = {}, g[6] = {};
      absr.clear();
      int n = 0, ninl = 0;
      const double c = std::cos(T.t), s = std::sin(T.t);
      double T11 = 0, T12 = 0, T22 = 0;
      N11 = N12 = N22 = 0;
      for (size_t i = 0; i < QX.size(); ++i) {
        const double X = T.x + c * QX[i] - s * QY[i], Y = T.y + s * QX[i] + c * QY[i];
        const Line& L = scratch.line(X, Y);
        if (!L.cov) continue;
        const double k2 = kappa * kappa;
        const double a11 = L.cxx + k2, a12 = L.cxy, a22 = L.cyy + k2, det = a11 * a22 - a12 * a12;
        if (det <= 0) continue;
        const double o11 = a22 / det, o12 = -a12 / det, o22 = a11 / det;
        const double rx2 = X - L.mx, ry2 = Y - L.my;
        const double d2 = rx2 * (o11 * rx2 + o12 * ry2) + ry2 * (o12 * rx2 + o22 * ry2);
        if (d2 > 25.0) continue;
        absr.push_back(std::sqrt(d2) * kappa);
        ninl += std::sqrt(d2) * kappa < std::max(0.05, 2.5 * kappa);
        ++n;
        const double w = 1.0 / ((1.0 + d2 / 9.0) * (1.0 + d2 / 9.0));
        T11 += w * o11, T12 += w * o12, T22 += w * o22;
        if (L.ok) N11 += L.nx * L.nx, N12 += L.nx * L.ny, N22 += L.ny * L.ny;
        const double Jx[3] = {1, 0, -s * QX[i] - c * QY[i]}, Jy[3] = {0, 1, c * QX[i] - s * QY[i]};
        for (int a = 0; a < 3; ++a) {
          const double ox = o11 * Jx[a] + o12 * Jy[a], oy = o12 * Jx[a] + o22 * Jy[a];
          g[a] += w * (ox * rx2 + oy * ry2);
          for (int b = 0; b < 3; ++b) H[a][b] += w * (ox * Jx[b] + oy * Jy[b]);
        }
      }
      if (n < 100) return false;
      inl = (double)ninl / QX.size();
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) Hfin[3 * a + b] = H[a][b];
      const double dsc = std::sqrt(std::max(0.25 * (T11 - T22) * (T11 - T22) + T12 * T12, 0.0));
      tratio = (0.5 * (T11 + T22) - dsc) / std::max(0.5 * (T11 + T22) + dsc, 1e-12);
      A11 = T11, A12 = T12, A22 = T22;
      for (int r = 3; r < 6; ++r) H[r][r] = 1;
      for (int r = 0; r < 3; ++r) H[r][r] += 1e-9;
      double st[6];
      for (double& v : g) v = -v;
      if (!solve6(H, g, st)) return false;
      T = {T.x + st[0], T.y + st[1], wrap(T.t + st[2])};
      std::nth_element(absr.begin(), absr.begin() + absr.size() / 2, absr.end());
      kappa = std::max(1.4826 * absr[absr.size() / 2], 0.01);
      if (std::max({std::fabs(st[0]), std::fabs(st[1]), std::fabs(st[2])}) < 1e-5) break;
    }
    double trn = 1;
    {
      const double ntr = N11 + N22, nd = std::sqrt(std::max(0.25 * (N11 - N22) * (N11 - N22) + N12 * N12, 0.0));
      trn = (0.5 * ntr - nd) / std::max(0.5 * ntr + nd, 1e-12);
    }
    if ((kp_.lc_pair_info ? trn : tratio) < kp_.lc_min_tratio) {
      if (!kp_.lc_keep_degen) { st.rej_degenerate++; return false; }
      degen = true;
    }
    // the corridor direction: the weak direction of the normals (corridor-aware) or of the GICP information
    const double corridor_ax = kp_.lc_pair_info ? 0.5 * std::atan2(2 * N12, N11 - N22) + M_PI / 2
                                                : 0.5 * std::atan2(2 * A12, A11 - A22) + M_PI / 2;
    if (inl < kp_.lc_min_inlier) { st.rej_inlier++; return false; }
    // (a corridor match may slide along the corridor between the sweep and the refinement: judge across it only)
    {
      const double ax = corridor_ax;  // the weak direction
      const double dx = T.x - best.x, dy = T.y - best.y;
      const double off = degen ? std::fabs(-std::sin(ax) * dx + std::cos(ax) * dy) : std::hypot(dx, dy);
      if (off > 0.3 || std::fabs(wrap(T.t - best.t)) > 0.052) { st.rej_consistency++; return false; }
    }
    GEdge e{o, cur, T, 1 / (kp_.lc_sig_t * kp_.lc_sig_t), 1 / (kp_.lc_sig_r * kp_.lc_sig_r), true};
    for (int q = 0; q < 9; ++q) e.Hraw[q] = Hfin[q];
    e.tr = tratio, e.trn = trn;
    if (trn < kp_.lc_min_tratio && tratio >= kp_.lc_min_tratio) st.degen_hidden++;
    if (degen) {  // the match's own information: across the corridor and in heading, (almost) nothing along it
      e.degen = true;
      e.axis = corridor_ax;
      e.full = true;
      double Hs[3][3], S[3][3];
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) Hs[a][b] = kp_.lc_degen_scale * Hfin[3 * a + b];
      if (kp_.lc_pair_info) {  // none along the corridor: H <- Q H Q, Q = I - u u^T on the translation block
        const double ux = std::cos(e.axis), uy = std::sin(e.axis);
        double Q[3][3] = {{1 - ux * ux, -ux * uy, 0}, {-ux * uy, 1 - uy * uy, 0}, {0, 0, 1}}, QH[3][3] = {}, H2[3][3] = {};
        for (int a = 0; a < 3; ++a)
          for (int b = 0; b < 3; ++b)
            for (int k = 0; k < 3; ++k) QH[a][b] += Q[a][k] * Hs[k][b];
        for (int a = 0; a < 3; ++a)
          for (int b = 0; b < 3; ++b)
            for (int k = 0; k < 3; ++k) H2[a][b] += QH[a][k] * Q[k][b];
        std::memcpy(Hs, H2, sizeof(H2));
      }
      for (int a = 0; a < 3; ++a) Hs[a][a] += 1e-6;  // invertible; adds no information to speak of
      if (!inv3(Hs, S)) return false;
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) e.W[3 * a + b] = Hs[a][b];
    } else if (kp_.lc_info == 1) {  // the match's own information, scaled (calibrated by NEES in simulation), plus a floor
      e.full = true;
      double S[3][3], Hs[3][3], Wm[3][3];
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) Hs[a][b] = kp_.lc_info_scale * Hfin[3 * a + b];
      if (!inv3(Hs, S)) return false;
      S[0][0] += kp_.lc_floor_t * kp_.lc_floor_t, S[1][1] += kp_.lc_floor_t * kp_.lc_floor_t;
      S[2][2] += kp_.lc_floor_r * kp_.lc_floor_r;
      if (!inv3(S, Wm)) return false;
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) e.W[3 * a + b] = Wm[a][b];
    }
    out = e;
    return true;
  }

 public:
  // the back end's timing since the last call: time on the tracking thread (sum, worst single), step compute time
  // (sum, worst), steps applied
  void take_perf(double& block_s, double& block_max_s, double& step_s, double& step_max_s, int& steps) {
    block_s = pf_block_s_, block_max_s = pf_block_max_s_, step_s = pf_step_s_, step_max_s = pf_step_max_s_, steps = pf_steps_;
    pf_block_s_ = pf_block_max_s_ = pf_step_s_ = pf_step_max_s_ = 0, pf_steps_ = 0;
  }
  void finish() {
    bk_handover(true);
    bk_join();
    if (kp_.graph && std::any_of(gedges_.begin(), gedges_.end(), [](const GEdge& e) { return e.loop; })) {
      Snap sn = bk_snapshot();
      optimise(3 * kp_.gn_iters, sn.P, gedges_, bst_);
      std::lock_guard<std::mutex> lk(dc_mu_);
      dcor_.resize(sn.P.size());
      for (size_t k = 0; k < sn.P.size(); ++k) dcor_[k] = comp(sn.P[k], inv(sn.L[k]));
    }
    bk_merge_stats();
    if (kp_.graph)
      for (int it = 0; it < kp_.sub_align; ++it) submap_align();
    for (int it = 0; it < kp_.map_opt; ++it) map_optimise();
  }

  // --sub-align: one pass (see KfParams::sub_align)
  void submap_align() {
    const auto t0 = std::chrono::steady_clock::now();
    Snap sn = snapshot();
    const int ns = (int)starts_.size(), nk = (int)kf_.size();
    if (ns < 2) return;
    const double cell = 0.5;
    auto key = [cell](double x, double y) {
      return cell_key((int)std::floor(x / cell), (int)std::floor(y / cell));
    };
    struct SM {
      std::vector<float> x, y;  // every kept point, in the origin's frame
      std::unordered_set<int64_t> cells;
      double gx = 0, gy = 0, r = 0;  // footprint circle (world)
    };
    std::vector<SM> sm(ns);
    for (int s = 0; s < ns; ++s) {
      const int k0 = starts_[s], k1 = s + 1 < ns ? starts_[s + 1] : nk;
      const Pose iO = inv(sn.P[k0]);
      SM& m = sm[s];
      for (int k = k0; k < k1; ++k) {
        const KfRec& K = kf_[k];
        const Pose T = comp(iO, sn.P[k]);
        const double c = std::cos(T.t), si = std::sin(T.t);
        for (size_t j = 0; j < K.px.size(); ++j) {
          if (!K.gh.empty() && K.gh[j]) continue;  // --free-space ghosts stay out
          const double x = T.x + c * K.px[j] - si * K.py[j], y = T.y + si * K.px[j] + c * K.py[j];
          m.x.push_back((float)x), m.y.push_back((float)y), m.cells.insert(key(x, y));
        }
      }
      if (m.x.empty()) continue;
      double cx = 0, cy = 0;
      for (size_t j = 0; j < m.x.size(); ++j) cx += m.x[j], cy += m.y[j];
      cx /= m.x.size(), cy /= m.x.size();
      for (size_t j = 0; j < m.x.size(); ++j) m.r = std::max(m.r, std::hypot(m.x[j] - cx, m.y[j] - cy));
      const Pose& O = sn.P[k0];
      m.gx = O.x + std::cos(O.t) * cx - std::sin(O.t) * cy, m.gy = O.y + std::sin(O.t) * cx + std::cos(O.t) * cy;
    }
    // per target a (older), every source b > a that overlaps it; targets in parallel, edges kept in index order
    std::vector<std::vector<GEdge>> out(ns);
    std::vector<std::array<double, 6>> cnt(ns, std::array<double, 6>{});  // pairs, edges, rej_move, rej_reg, move sum, corridor
    Params gp = fp_;
    gp.nmax = 100000;
#pragma omp parallel for schedule(dynamic) if (kp_.omp)
    for (int a = 0; a < ns; ++a) {
      const SM& A = sm[a];
      if (A.x.empty()) continue;
      std::unique_ptr<VoxelMap> vm;
      const Pose iOa = inv(sn.P[starts_[a]]);
      for (int b = a + 1; b < ns; ++b) {
        const SM& B = sm[b];
        if (B.x.empty() || (!kp_.sa_adjacent && b == a + 1)) continue;
        if (std::hypot(A.gx - B.gx, A.gy - B.gy) > A.r + B.r) continue;
        const Pose T0 = comp(iOa, sn.P[starts_[b]]);  // b's origin in a's
        std::vector<float> px, py;
        int on = 0;
        const double c = std::cos(T0.t), si = std::sin(T0.t);
        for (size_t j = 0; j < B.x.size(); j += kp_.sa_stride) {
          px.push_back(B.x[j]), py.push_back(B.y[j]);
          if (A.cells.count(key(T0.x + c * B.x[j] - si * B.y[j], T0.y + si * B.x[j] + c * B.y[j]))) ++on;
        }
        if (px.empty() || on < kp_.sa_overlap * px.size()) continue;
        cnt[a][0]++;
        if (!vm) {
          vm = std::make_unique<VoxelMap>(gp);
          for (size_t j = 0; j < A.x.size(); ++j) vm->add(A.x[j], A.y[j]);
        }
        Pose T = T0;
        double I[3][3], Nn[3];
        if (!reg_pts(*vm, px, py, T, I, Nn)) { cnt[a][3]++; continue; }
        const double mv = std::hypot(T.x - T0.x, T.y - T0.y), mr = std::fabs(wrap(T.t - T0.t));
        if (mv > kp_.sa_max_t || mr > kp_.sa_max_r) { cnt[a][2]++; continue; }
        GEdge e{starts_[a], starts_[b], T, 0, 0, true};
        e.full = true;
        double Hs[3][3];
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j) Hs[i][j] = kp_.sa_info * I[i][j];
        if (kp_.sa_corridor) {
          const double tr = Nn[0] + Nn[2], nd = std::sqrt(std::max(0.25 * (Nn[0] - Nn[2]) * (Nn[0] - Nn[2]) + Nn[1] * Nn[1], 0.0));
          const double trn = (0.5 * tr - nd) / std::max(0.5 * tr + nd, 1e-12);
          if (trn < kp_.lc_min_tratio) {  // none along the corridor (the normals' weak direction)
            const double ax = 0.5 * std::atan2(2 * Nn[1], Nn[0] - Nn[2]) + M_PI / 2, ux = std::cos(ax), uy = std::sin(ax);
            const double Q[3][3] = {{1 - ux * ux, -ux * uy, 0}, {-ux * uy, 1 - uy * uy, 0}, {0, 0, 1}};
            double QH[3][3] = {}, H2[3][3] = {};
            for (int i = 0; i < 3; ++i)
              for (int j = 0; j < 3; ++j)
                for (int k = 0; k < 3; ++k) QH[i][j] += Q[i][k] * Hs[k][j];
            for (int i = 0; i < 3; ++i)
              for (int j = 0; j < 3; ++j)
                for (int k = 0; k < 3; ++k) H2[i][j] += QH[i][k] * Q[k][j];
            std::memcpy(Hs, H2, sizeof(H2));
            cnt[a][5]++;
          }
        }
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j) e.W[3 * i + j] = Hs[i][j] + (i == j ? 1e-6 : 0);
        {
          const double tr = Nn[0] + Nn[2], nd = std::sqrt(std::max(0.25 * (Nn[0] - Nn[2]) * (Nn[0] - Nn[2]) + Nn[1] * Nn[1], 0.0));
          e.trn = (0.5 * tr - nd) / std::max(0.5 * tr + nd, 1e-12);
          e.axis = 0.5 * std::atan2(2 * Nn[1], Nn[0] - Nn[2]) + M_PI / 2;
          e.Hraw[0] = T0.x, e.Hraw[1] = T0.y, e.Hraw[2] = T0.t;  // (the pose before the registration, for the dump)
        }
        out[a].push_back(e);
        cnt[a][1]++, cnt[a][4] += mv;
      }
    }
    std::vector<GEdge> E = gedges_;
    for (int a = 0; a < ns; ++a) {
      E.insert(E.end(), out[a].begin(), out[a].end());
      st_.sa_pairs += (int)cnt[a][0], st_.sa_edges += (int)cnt[a][1], st_.sa_rej_move += (int)cnt[a][2];
      st_.sa_rej_reg += (int)cnt[a][3], st_.sa_move_sum += cnt[a][4], st_.sa_corridor += (int)cnt[a][5];
    }
    if (!kp_.sa_dump.empty())
      if (FILE* f = std::fopen(kp_.sa_dump.c_str(), "w")) {
        std::fprintf(f, "# a b ta tb zx zy zt x0 y0 t0 W00 W01 W02 W11 W12 W22 trn axis\n");
        for (int a = 0; a < ns; ++a)
          for (const GEdge& e : out[a])
            std::fprintf(f, "%d %d %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6g %.6g %.6g %.6g %.6g %.6g %.4f %.4f\n", e.a, e.b,
                         kf_[e.a].t, kf_[e.b].t, e.z.x, e.z.y, e.z.t, e.Hraw[0], e.Hraw[1], e.Hraw[2], e.W[0], e.W[1], e.W[2],
                         e.W[4], e.W[5], e.W[8], e.trn, e.axis);
        std::fclose(f);
      }
    optimise(3 * kp_.gn_iters, sn.P, E, st_);
    {
      std::lock_guard<std::mutex> lk(dc_mu_);
      dcor_.resize(sn.P.size());
      for (size_t k = 0; k < sn.P.size(); ++k) dcor_[k] = comp(sn.P[k], inv(sn.L[k]));
    }
    st_.sa_passes++;
    st_.sa_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

  // Map optimisation (offline, after the run): every keyframe is registered (GICP) against a global map rendered
  // from all keyframes, revisits included; the observations enter the pose graph as unary factors next to the
  // intra-submap and loop edges (which keep the shape), and the graph is re-solved. Multi-view alignment in the
  // spirit of Lu and Milios: unlike the online window, it sees every overlapping keyframe.
  void map_optimise() {
    const auto t0 = std::chrono::steady_clock::now();
    Params gp = fp_;
    gp.nmax = 100000;  // the global map keeps every keyframe's points
    VoxelMap gm(gp);
    for (size_t k = 0; k < kf_.size(); ++k) {
      const KfRec& K = kf_[k];
      const Pose G = global_pose(k);
      const double c = std::cos(G.t), s = std::sin(G.t);
      for (size_t j = 0; j < K.px.size(); ++j) gm.add(G.x + c * K.px[j] - s * K.py[j], G.y + s * K.px[j] + c * K.py[j]);
    }
    const int n = (int)kf_.size();
    unary_obs_.assign(n, Pose{});
    unary_info_.assign(n, std::array<double, 9>{});
    unary_has_.assign(n, 0);
    for (int k = 0; k < n; ++k) {
      Pose T = global_pose(k);
      double I[3][3];
      if (!reg(gm, k, T, I)) continue;
      unary_obs_[k] = T;
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) unary_info_[k][3 * a + b] = I[a][b] * kp_.map_opt_info / 0.1;
      unary_has_[k] = 1;
    }
    use_unary_ = true;
    Snap sn = snapshot();
    optimise(3 * kp_.gn_iters, sn.P, gedges_, st_);
    {
      std::lock_guard<std::mutex> lk(dc_mu_);
      dcor_.resize(sn.P.size());
      for (size_t k = 0; k < sn.P.size(); ++k) dcor_[k] = comp(sn.P[k], inv(sn.L[k]));
    }
    use_unary_ = false;
    st_.map_opt_passes++;
    st_.map_opt_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

 private:
  // sparse Gauss-Newton on all keyframe poses: block-Jacobi preconditioned conjugate gradient, first keyframe fixed
  void optimise(int iters, std::vector<Pose>& X, const std::vector<GEdge>& E, KfStats& st) const {
    if (kp_.solver == 1) return optimise_lm(iters, X, E, st);
#ifdef CT_WITH_CERES
    if (kp_.solver == 2) return optimise_ceres(iters, X, E, st);
#endif
    const auto t0 = std::chrono::steady_clock::now();
    const int n = (int)X.size(), D = 3 * n;
    std::vector<std::array<double, 9>> diag(n);
    std::unordered_map<int64_t, std::array<double, 9>> off;  // key a*n+b, a<b
    std::vector<double> g(D), x(D), r(D), z(D), p(D), q(D);
    std::vector<std::array<double, 9>> pinv(n);
    std::vector<Pose> before(n);
    for (int k = 0; k < n; ++k) before[k] = X[k];
    for (int it = 0; it < iters; ++it) {
      for (auto& b : diag) b.fill(0.0);
      off.clear();
      std::fill(g.begin(), g.end(), 0.0);
      for (const GEdge& e : E) {
        if (e.a >= n || e.b >= n) continue;
        const Pose& A = X[e.a];
        const Pose& B = X[e.b];
        const double c = std::cos(A.t), s = std::sin(A.t), dx = B.x - A.x, dy = B.y - A.y;
        const double res[3] = {c * dx + s * dy - e.z.x, -s * dx + c * dy - e.z.y, wrap(B.t - A.t - e.z.t)};
        double W[3][3] = {{e.wt, 0, 0}, {0, e.wt, 0}, {0, 0, e.wr}};
        if (e.full)
          for (int i2 = 0; i2 < 3; ++i2)
            for (int j2 = 0; j2 < 3; ++j2) W[i2][j2] = e.W[3 * i2 + j2];
        if (e.loop && !e.trusted) {
          double chi2 = 0;
          for (int i2 = 0; i2 < 3; ++i2)
            for (int j2 = 0; j2 < 3; ++j2) chi2 += res[i2] * W[i2][j2] * res[j2];
          const double sc = 1.0 / (1.0 + chi2 / (kp_.lc_cauchy * kp_.lc_cauchy));
          for (auto& row : W)
            for (double& v : row) v *= sc;
        }
        const double Ja[3][3] = {{-c, -s, -s * dx + c * dy}, {s, -c, -c * dx - s * dy}, {0, 0, -1}};
        const double Jb[3][3] = {{c, s, 0}, {-s, c, 0}, {0, 0, 1}};
        const bool ab = e.a < e.b;
        auto& blk = off[(int64_t)std::min(e.a, e.b) * n + std::max(e.a, e.b)];
        // W J (3x3 each) and W res: then the blocks are J^T W J, the gradient J^T W res
        double WJa[3][3] = {}, WJb[3][3] = {}, Wr[3] = {};
        for (int i2 = 0; i2 < 3; ++i2)
          for (int k2 = 0; k2 < 3; ++k2) {
            Wr[i2] += W[i2][k2] * res[k2];
            for (int j2 = 0; j2 < 3; ++j2) WJa[i2][j2] += W[i2][k2] * Ja[k2][j2], WJb[i2][j2] += W[i2][k2] * Jb[k2][j2];
          }
        for (int kk = 0; kk < 3; ++kk)
          for (int p1 = 0; p1 < 3; ++p1) {
            g[3 * e.a + p1] += Ja[kk][p1] * Wr[kk];
            g[3 * e.b + p1] += Jb[kk][p1] * Wr[kk];
            for (int m = 0; m < 3; ++m) {
              diag[e.a][3 * p1 + m] += Ja[kk][p1] * WJa[kk][m];
              diag[e.b][3 * p1 + m] += Jb[kk][p1] * WJb[kk][m];
              // block (min,max): rows of the smaller index
              if (ab) blk[3 * p1 + m] += Ja[kk][p1] * WJb[kk][m];
              else blk[3 * p1 + m] += Jb[kk][p1] * WJa[kk][m];
            }
          }
      }
      if (use_unary_)  // map observations as unary factors
        for (int k = 0; k < n; ++k) {
          if (k >= (int)unary_has_.size() || !unary_has_[k]) continue;
          const Pose& Xk = X[k];
          const double r[3] = {Xk.x - unary_obs_[k].x, Xk.y - unary_obs_[k].y, wrap(Xk.t - unary_obs_[k].t)};
          for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b) {
              diag[k][3 * a + b] += unary_info_[k][3 * a + b];
              g[3 * k + a] += unary_info_[k][3 * a + b] * r[b];
            }
        }
      for (int p1 = 0; p1 < 3; ++p1) diag[0][3 * p1 + p1] += kp_.anchor_w;
      for (int k = 0; k < n; ++k)
        for (int p1 = 0; p1 < 3; ++p1) diag[k][3 * p1 + p1] += 1e-9;
      // block-Jacobi preconditioner: inverses of the 3x3 diagonal blocks
      for (int k = 0; k < n; ++k) {
        const auto& m = diag[k];
        const double a = m[0], b = m[1], c2 = m[2], d = m[3], e = m[4], f = m[5], gg = m[6], h = m[7], i = m[8];
        const double A = e * i - f * h, B = -(d * i - f * gg), C = d * h - e * gg;
        const double det = a * A + b * B + c2 * C;
        const double id = std::fabs(det) > 1e-300 ? 1.0 / det : 0.0;
        pinv[k] = {A * id, -(b * i - c2 * h) * id, (b * f - c2 * e) * id, B * id, (a * i - c2 * gg) * id,
                   -(a * f - c2 * d) * id, C * id, -(a * h - b * gg) * id, (a * e - b * d) * id};
      }
      auto matvec = [&](const std::vector<double>& v, std::vector<double>& out) {
        for (int k = 0; k < n; ++k)
          for (int p1 = 0; p1 < 3; ++p1) {
            double sum = 0;
            for (int m = 0; m < 3; ++m) sum += diag[k][3 * p1 + m] * v[3 * k + m];
            out[3 * k + p1] = sum;
          }
        for (const auto& [key, blk] : off) {
          const int a = (int)(key / n), b = (int)(key % n);
          for (int p1 = 0; p1 < 3; ++p1)
            for (int m = 0; m < 3; ++m) {
              out[3 * a + p1] += blk[3 * p1 + m] * v[3 * b + m];
              out[3 * b + m] += blk[3 * p1 + m] * v[3 * a + p1];
            }
        }
      };
      auto prec = [&](const std::vector<double>& v, std::vector<double>& out) {
        for (int k = 0; k < n; ++k)
          for (int p1 = 0; p1 < 3; ++p1) {
            double sum = 0;
            for (int m = 0; m < 3; ++m) sum += pinv[k][3 * p1 + m] * v[3 * k + m];
            out[3 * k + p1] = sum;
          }
      };
      // PCG on H x = -g
      std::fill(x.begin(), x.end(), 0.0);
      for (int k = 0; k < D; ++k) r[k] = -g[k];
      prec(r, z);
      p = z;
      double rz = 0, r0 = 0;
      for (int k = 0; k < D; ++k) rz += r[k] * z[k], r0 += r[k] * r[k];
      for (int cg = 0; cg < 500 && r0 > 0; ++cg) {
        matvec(p, q);
        double pq = 0;
        for (int k = 0; k < D; ++k) pq += p[k] * q[k];
        if (pq <= 0) break;
        const double alpha = rz / pq;
        double rr = 0;
        for (int k = 0; k < D; ++k) x[k] += alpha * p[k], r[k] -= alpha * q[k], rr += r[k] * r[k];
        if (rr < 1e-16 * r0) break;
        prec(r, z);
        double rz2 = 0;
        for (int k = 0; k < D; ++k) rz2 += r[k] * z[k];
        const double beta = rz2 / rz;
        rz = rz2;
        for (int k = 0; k < D; ++k) p[k] = z[k] + beta * p[k];
      }
      double mx = 0;
      for (int k = 0; k < n; ++k) {
        X[k] = {X[k].x + x[3 * k], X[k].y + x[3 * k + 1], wrap(X[k].t + x[3 * k + 2])};
        mx = std::max({mx, std::fabs(x[3 * k]), std::fabs(x[3 * k + 1])});
      }
      if (mx < 1e-5) break;
    }
    double mc = 0;
    for (int k = 0; k < n; ++k) mc = std::max(mc, std::hypot(X[k].x - before[k].x, X[k].y - before[k].y));
    st.max_opt_correction = std::max(st.max_opt_correction, mc);
    st.optimisations++;
    st.opt_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

  // ---- the graph model every solver shares: one edge's residual (in a's frame), its information (Cauchy-scaled for
  // untrusted loops: iteratively reweighted, as the Gauss-Newton solver does), Jacobians with respect to a and b
  void edge_model(const GEdge& e, const std::vector<Pose>& X, double res[3], double W[3][3], double Ja[3][3],
                  double Jb[3][3], double* robust_cost = nullptr) const {
    const Pose& A = X[e.a];
    const Pose& B = X[e.b];
    const double c = std::cos(A.t), s = std::sin(A.t), dx = B.x - A.x, dy = B.y - A.y;
    res[0] = c * dx + s * dy - e.z.x, res[1] = -s * dx + c * dy - e.z.y, res[2] = wrap(B.t - A.t - e.z.t);
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) W[i][j] = e.full ? e.W[3 * i + j] : (i != j ? 0 : i < 2 ? e.wt : e.wr);
    double chi2 = 0;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) chi2 += res[i] * W[i][j] * res[j];
    if (e.loop && !e.trusted) {
      const double c2 = kp_.lc_cauchy * kp_.lc_cauchy;
      if (robust_cost) *robust_cost += c2 * std::log1p(chi2 / c2);
      const double sc = 1.0 / (1.0 + chi2 / c2);
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) W[i][j] *= sc;
    } else if (robust_cost) {
      *robust_cost += chi2;
    }
    const double J1[3][3] = {{-c, -s, -s * dx + c * dy}, {s, -c, -c * dx - s * dy}, {0, 0, -1}};
    const double J2[3][3] = {{c, s, 0}, {-s, c, 0}, {0, 0, 1}};
    std::memcpy(Ja, J1, sizeof(J1)), std::memcpy(Jb, J2, sizeof(J2));
  }
  double graph_cost(const std::vector<Pose>& X, const std::vector<GEdge>& E, const Pose& X0) const {
    double cost = 0, res[3], W[3][3], Ja[3][3], Jb[3][3];
    const int n = (int)X.size();
    for (const GEdge& e : E)
      if (e.a < n && e.b < n) edge_model(e, X, res, W, Ja, Jb, &cost);
    if (use_unary_)
      for (int k = 0; k < n; ++k) {
        if (k >= (int)unary_has_.size() || !unary_has_[k]) continue;
        const double r[3] = {X[k].x - unary_obs_[k].x, X[k].y - unary_obs_[k].y, wrap(X[k].t - unary_obs_[k].t)};
        for (int a = 0; a < 3; ++a)
          for (int b = 0; b < 3; ++b) cost += r[a] * unary_info_[k][3 * a + b] * r[b];
      }
    const double d0[3] = {X[0].x - X0.x, X[0].y - X0.y, wrap(X[0].t - X0.t)};
    cost += kp_.anchor_w * (d0[0] * d0[0] + d0[1] * d0[1] + d0[2] * d0[2]);
    return cost;
  }

  // Levenberg-Marquardt on the shared model: normal equations as Gauss-Newton builds them, Marquardt damping
  // (lambda x the diagonal), solved by block-Jacobi PCG; a step is kept only when the robust cost falls
  void optimise_lm(int iters, std::vector<Pose>& X, const std::vector<GEdge>& E, KfStats& st) const {
    const auto t0 = std::chrono::steady_clock::now();
    const int n = (int)X.size(), D = 3 * n;
    const std::vector<Pose> before = X;
    const Pose X0 = X[0];
    std::vector<std::array<double, 9>> diag(n), dg(n), pinv(n);
    std::unordered_map<int64_t, std::array<double, 9>> off;
    std::vector<double> g(D), x(D), r(D), z(D), p(D), q(D);
    double lambda = 1e-4, cost = graph_cost(X, E, X0);
    for (int it = 0; it < iters; ++it) {
      for (auto& b : diag) b.fill(0.0);
      off.clear();
      std::fill(g.begin(), g.end(), 0.0);
      double res[3], W[3][3], Ja[3][3], Jb[3][3];
      for (const GEdge& e : E) {
        if (e.a >= n || e.b >= n) continue;
        edge_model(e, X, res, W, Ja, Jb);
        const bool ab = e.a < e.b;
        auto& blk = off[(int64_t)std::min(e.a, e.b) * n + std::max(e.a, e.b)];
        double WJa[3][3] = {}, WJb[3][3] = {}, Wr[3] = {};
        for (int i2 = 0; i2 < 3; ++i2)
          for (int k2 = 0; k2 < 3; ++k2) {
            Wr[i2] += W[i2][k2] * res[k2];
            for (int j2 = 0; j2 < 3; ++j2) WJa[i2][j2] += W[i2][k2] * Ja[k2][j2], WJb[i2][j2] += W[i2][k2] * Jb[k2][j2];
          }
        for (int kk = 0; kk < 3; ++kk)
          for (int p1 = 0; p1 < 3; ++p1) {
            g[3 * e.a + p1] += Ja[kk][p1] * Wr[kk];
            g[3 * e.b + p1] += Jb[kk][p1] * Wr[kk];
            for (int m = 0; m < 3; ++m) {
              diag[e.a][3 * p1 + m] += Ja[kk][p1] * WJa[kk][m];
              diag[e.b][3 * p1 + m] += Jb[kk][p1] * WJb[kk][m];
              if (ab) blk[3 * p1 + m] += Ja[kk][p1] * WJb[kk][m];
              else blk[3 * p1 + m] += Jb[kk][p1] * WJa[kk][m];
            }
          }
      }
      if (use_unary_)
        for (int k = 0; k < n; ++k) {
          if (k >= (int)unary_has_.size() || !unary_has_[k]) continue;
          const double rr[3] = {X[k].x - unary_obs_[k].x, X[k].y - unary_obs_[k].y, wrap(X[k].t - unary_obs_[k].t)};
          for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b) diag[k][3 * a + b] += unary_info_[k][3 * a + b], g[3 * k + a] += unary_info_[k][3 * a + b] * rr[b];
        }
      {
        const double d0[3] = {X[0].x - X0.x, X[0].y - X0.y, wrap(X[0].t - X0.t)};
        for (int p1 = 0; p1 < 3; ++p1) diag[0][3 * p1 + p1] += kp_.anchor_w, g[p1] += kp_.anchor_w * d0[p1];
      }
      bool accepted = false;
      for (int tries = 0; tries < 6 && !accepted; ++tries) {
        for (int k = 0; k < n; ++k) {
          dg[k] = diag[k];
          for (int p1 = 0; p1 < 3; ++p1) dg[k][3 * p1 + p1] += lambda * diag[k][3 * p1 + p1] + 1e-9;
          const auto& m = dg[k];
          const double a = m[0], b = m[1], c2 = m[2], d = m[3], ee = m[4], f = m[5], gg = m[6], h = m[7], i = m[8];
          const double A = ee * i - f * h, B = -(d * i - f * gg), C = d * h - ee * gg, det = a * A + b * B + c2 * C;
          const double id = std::fabs(det) > 1e-300 ? 1.0 / det : 0.0;
          pinv[k] = {A * id, -(b * i - c2 * h) * id, (b * f - c2 * ee) * id, B * id, (a * i - c2 * gg) * id,
                     -(a * f - c2 * d) * id, C * id, -(a * h - b * gg) * id, (a * ee - b * d) * id};
        }
        auto matvec = [&](const std::vector<double>& v, std::vector<double>& out) {
          for (int k = 0; k < n; ++k)
            for (int p1 = 0; p1 < 3; ++p1) {
              double sum = 0;
              for (int m = 0; m < 3; ++m) sum += dg[k][3 * p1 + m] * v[3 * k + m];
              out[3 * k + p1] = sum;
            }
          for (const auto& [key, blk] : off) {
            const int a = (int)(key / n), b = (int)(key % n);
            for (int p1 = 0; p1 < 3; ++p1)
              for (int m = 0; m < 3; ++m) out[3 * a + p1] += blk[3 * p1 + m] * v[3 * b + m], out[3 * b + m] += blk[3 * p1 + m] * v[3 * a + p1];
          }
        };
        auto prec = [&](const std::vector<double>& v, std::vector<double>& out) {
          for (int k = 0; k < n; ++k)
            for (int p1 = 0; p1 < 3; ++p1) {
              double sum = 0;
              for (int m = 0; m < 3; ++m) sum += pinv[k][3 * p1 + m] * v[3 * k + m];
              out[3 * k + p1] = sum;
            }
        };
        std::fill(x.begin(), x.end(), 0.0);
        for (int k = 0; k < D; ++k) r[k] = -g[k];
        prec(r, z);
        p = z;
        double rz = 0, r0 = 0;
        for (int k = 0; k < D; ++k) rz += r[k] * z[k], r0 += r[k] * r[k];
        for (int cg = 0; cg < 500 && r0 > 0; ++cg) {
          matvec(p, q);
          double pq = 0;
          for (int k = 0; k < D; ++k) pq += p[k] * q[k];
          if (pq <= 0) break;
          const double alpha = rz / pq;
          double rr2 = 0;
          for (int k = 0; k < D; ++k) x[k] += alpha * p[k], r[k] -= alpha * q[k], rr2 += r[k] * r[k];
          if (rr2 < 1e-16 * r0) break;
          prec(r, z);
          double rz2 = 0;
          for (int k = 0; k < D; ++k) rz2 += r[k] * z[k];
          const double beta = rz2 / rz;
          rz = rz2;
          for (int k = 0; k < D; ++k) p[k] = z[k] + beta * p[k];
        }
        std::vector<Pose> Y(X);
        for (int k = 0; k < n; ++k) Y[k] = {X[k].x + x[3 * k], X[k].y + x[3 * k + 1], wrap(X[k].t + x[3 * k + 2])};
        const double c1 = graph_cost(Y, E, X0);
        if (c1 < cost) X.swap(Y), cost = c1, lambda = std::max(lambda / 3, 1e-9), accepted = true;
        else lambda *= 4;
      }
      if (!accepted) break;
      double mx = 0;
      for (int k = 0; k < D; ++k) mx = std::max(mx, std::fabs(x[k]));
      if (mx < 1e-5) break;
    }
    double mc = 0;
    for (int k = 0; k < n; ++k) mc = std::max(mc, std::hypot(X[k].x - before[k].x, X[k].y - before[k].y));
    st.max_opt_correction = std::max(st.max_opt_correction, mc);
    st.optimisations++;
    st.opt_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }

#ifdef CT_WITH_CERES
  // Ceres on the shared model: whitened residuals (W = L L^T), Cauchy loss on untrusted loops, the first pose fixed
  struct CeEdge {
    Pose z;
    double L[9];  // the information's Cholesky factor, upper (residual' = L^T res)
    template <typename T>
    bool operator()(const T* a, const T* b, T* out) const {
      const T c = ceres::cos(a[2]), s = ceres::sin(a[2]), dx = b[0] - a[0], dy = b[1] - a[1];
      T r[3] = {c * dx + s * dy - T(z.x), -s * dx + c * dy - T(z.y), b[2] - a[2] - T(z.t)};
      r[2] = r[2] - T(2 * M_PI) * ceres::floor((r[2] + T(M_PI)) / T(2 * M_PI));
      for (int i = 0; i < 3; ++i) {
        out[i] = T(0);
        for (int j = 0; j < 3; ++j) out[i] += T(L[3 * i + j]) * r[j];
      }
      return true;
    }
  };
  struct CeUnary {
    Pose o;
    double L[9];
    template <typename T>
    bool operator()(const T* x, T* out) const {
      T r[3] = {x[0] - T(o.x), x[1] - T(o.y), x[2] - T(o.t)};
      r[2] = r[2] - T(2 * M_PI) * ceres::floor((r[2] + T(M_PI)) / T(2 * M_PI));
      for (int i = 0; i < 3; ++i) {
        out[i] = T(0);
        for (int j = 0; j < 3; ++j) out[i] += T(L[3 * i + j]) * r[j];
      }
      return true;
    }
  };
  static bool chol3(const double W[9], double L[9]) {  // W = U^T U, U upper: the residual is whitened by U
    const double u00 = W[0] > 0 ? std::sqrt(W[0]) : 0;
    if (u00 <= 0) return false;
    const double u01 = W[1] / u00, u02 = W[2] / u00, d11 = W[4] - u01 * u01;
    if (d11 <= 0) return false;
    const double u11 = std::sqrt(d11), u12 = (W[5] - u01 * u02) / u11, d22 = W[8] - u02 * u02 - u12 * u12;
    if (d22 <= 0) return false;
    const double L2[9] = {u00, u01, u02, 0, u11, u12, 0, 0, std::sqrt(d22)};
    std::memcpy(L, L2, sizeof(L2));
    return true;
  }
  void optimise_ceres(int iters, std::vector<Pose>& X, const std::vector<GEdge>& E, KfStats& st) const {
    const auto t0 = std::chrono::steady_clock::now();
    const int n = (int)X.size();
    const std::vector<Pose> before = X;
    std::vector<std::array<double, 3>> v(n);
    for (int k = 0; k < n; ++k) v[k] = {X[k].x, X[k].y, X[k].t};
    ceres::Problem::Options po;
    po.loss_function_ownership = ceres::TAKE_OWNERSHIP;
    ceres::Problem prob(po);
    for (const GEdge& e : E) {
      if (e.a >= n || e.b >= n) continue;
      double W[9];
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) W[3 * i + j] = e.full ? e.W[3 * i + j] : (i != j ? 0 : i < 2 ? e.wt : e.wr);
      CeEdge* f = new CeEdge{e.z, {}};
      if (!chol3(W, f->L)) {  // a degenerate (corridor) information: regularised a little
        for (int i = 0; i < 3; ++i) W[4 * i] += 1e-6;
        if (!chol3(W, f->L)) { delete f; continue; }
      }
      ceres::LossFunction* loss = e.loop && !e.trusted ? new ceres::CauchyLoss(kp_.lc_cauchy) : nullptr;
      prob.AddResidualBlock(new ceres::AutoDiffCostFunction<CeEdge, 3, 3, 3>(f), loss, v[e.a].data(), v[e.b].data());
    }
    if (use_unary_)
      for (int k = 0; k < n; ++k) {
        if (k >= (int)unary_has_.size() || !unary_has_[k]) continue;
        CeUnary* f = new CeUnary{unary_obs_[k], {}};
        if (!chol3(unary_info_[k].data(), f->L)) { delete f; continue; }
        prob.AddResidualBlock(new ceres::AutoDiffCostFunction<CeUnary, 3, 3>(f), nullptr, v[k].data());
      }
    if (prob.HasParameterBlock(v[0].data())) prob.SetParameterBlockConstant(v[0].data());
    ceres::Solver::Options opt;
    opt.linear_solver_type = ceres::IsSparseLinearAlgebraLibraryTypeAvailable(ceres::SUITE_SPARSE) ||
                                     ceres::IsSparseLinearAlgebraLibraryTypeAvailable(ceres::EIGEN_SPARSE)
                                 ? ceres::SPARSE_NORMAL_CHOLESKY
                                 : ceres::CGNR;
    opt.max_num_iterations = iters;
    opt.num_threads = 1;
    ceres::Solver::Summary sum;
    ceres::Solve(opt, &prob, &sum);
    for (int k = 0; k < n; ++k) X[k] = {v[k][0], v[k][1], wrap(v[k][2])};
    double mc = 0;
    for (int k = 0; k < n; ++k) mc = std::max(mc, std::hypot(X[k].x - before[k].x, X[k].y - before[k].y));
    st.max_opt_correction = std::max(st.max_opt_correction, mc);
    st.optimisations++;
    st.opt_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }
#endif

  KfParams kp_;
  const Params& fp_;
  VoxelMap vm_, tmp_;
  mutable VoxelMap wtmp_;  // the worker thread's scratch map (never touched by the tracker)
  std::deque<KfRec> kf_;
  std::vector<Pose> dcor_;  // --decouple: the back end's correction per keyframe (global = D_k o local)
  KfStats st_;
  int sub_first_ = 0, prev_first_ = 0, run_ = 0;
  std::deque<FsGrid> fs_;                // --free-space: each submap's grid (a deque: the worker holds pointers)
  std::vector<std::array<double, 4>> fs_box_;  // its cells' bounding box in the submap's frame (x0, y0, x1, y1)
  std::vector<int64_t> fs_miss_, fs_hit_;  // scratch
  std::set<int> fs_dirty_;               // submaps whose points changed since they were last sent
  // --segments: the next keyframe starts a segment after a gap (a new submap, the gap's odometry path in the
  // uncertainty, weak links across it)
  bool seg_break_ = false;
  double seg_gap_ = 0;
  int seg_kf_ = -1;
  // the live viewer
  FILE* ev_ = nullptr;      // the events file: on / off (everything is written through evw_)
  EvWriter* evw_ = nullptr;  // the writer thread
  size_t ev_traj_sent_ = 0;
  int ev_opts_seen_ = 0, ev_closed_ = 0;
  bool fs_pending_ = false;      // --free-space: an optimisation since the last global judgement
  int fs_global_kf_ = -1000000;  // the keyframe count at the last one
  // a submap's points in its origin's frame (centimetres; every 3rd of the matching cloud's)
  // a submap's points (ghosts left out) and clear area, in its origin's frame. The tracking thread takes what can
  // still change (the keyframes' poses relative to the origin, the ghost flags, the open submap's free-space grid);
  // the writer thread formats it. A closed submap's grid and the keyframes' points do not change (the deques keep
  // their elements in place), so the writer reads those directly.
  void ev_submap(int sm) const {
    if (!evw_) return;
    const int o = starts_[sm], end = sm + 1 < (int)starts_.size() ? starts_[sm + 1] : (int)kf_.size();
    struct Part { Pose T; const KfRec* R; std::vector<uint8_t> gh, gx; };
    auto parts = std::make_shared<std::vector<Part>>();
    parts->reserve((size_t)(end - o));
    const Pose io = inv(kf_[o].pose);
    for (int k = o; k < end; ++k) parts->push_back({comp(io, kf_[k].pose), &kf_[k], kf_[k].gh, kf_[k].gx});
    const Pose op = global_pose(o);
    std::shared_ptr<const FsGrid> grid;
    if (kp_.free_space && sm < (int)fs_.size()) {
      const bool open = sm + 1 >= (int)starts_.size();
      grid = open ? std::make_shared<const FsGrid>(fs_[sm]) : std::shared_ptr<const FsGrid>(std::shared_ptr<const FsGrid>(), &fs_[sm]);
    }
    const double res = kp_.fs_res;
    const int min_miss = kp_.fs_min_miss;
    evw_->push(sm, [sm, o, op, parts, grid, res, min_miss]() {
      std::string out;
      char b[64];
      char bo[160];  // with its origin's pose now: a viewer can place it before the next pose list arrives
      std::snprintf(bo, sizeof(bo), "{\"e\":\"sm\",\"id\":%d,\"o\":%d,\"op\":[%.3f,%.3f,%.5f],\"pts\":[", sm, o, op.x, op.y, op.t);
      out = bo;
      bool first = true;
      for (const Part& p : *parts) {
        const double c = std::cos(p.T.t), s2 = std::sin(p.T.t);
        const KfRec& R = *p.R;
        for (size_t j = 0; j < R.px.size(); j += 6) {
          if ((j < p.gh.size() && p.gh[j]) || (j < p.gx.size() && p.gx[j])) continue;  // --free-space: a ghost
          std::snprintf(b, sizeof(b), "%s%d,%d", first ? "" : ",", (int)std::lround(100 * (p.T.x + c * R.px[j] - s2 * R.py[j])),
                        (int)std::lround(100 * (p.T.y + s2 * R.px[j] + c * R.py[j])));
          out += b;
          first = false;
        }
      }
      out += "]";
      if (grid) {  // its clear area: cells seen through and never hit, at 20 cm
        std::unordered_set<int64_t> fr;
        const int f = std::max(1, (int)std::lround(0.2 / res));
        for (const auto& [q, v] : *grid)
          if ((v & 0xffff) == 0 && (v >> 16) >= (uint32_t)min_miss) {
            const int ix = (int)(q >> 32), iy = (int)(int32_t)(uint32_t)(q & 0xffffffff);
            fr.insert(fs_key((ix >= 0 ? ix : ix - f + 1) / f, (iy >= 0 ? iy : iy - f + 1) / f));
          }
        out += ",\"free\":[";
        bool f0 = true;
        for (int64_t q : fr) {
          const int ix = (int)(q >> 32), iy = (int)(int32_t)(uint32_t)(q & 0xffffffff);
          std::snprintf(b, sizeof(b), "%s%d,%d", f0 ? "" : ",", (int)std::lround(100 * (ix + 0.5) * f * res),
                        (int)std::lround(100 * (iy + 0.5) * f * res));
          out += b;
          f0 = false;
        }
        out += "]";
      }
      out += "}\n";
      return out;
    });
  }
  // submap origins (all), and the trajectory (every 4th keyframe: all after an optimisation, else the new ones)
  void ev_poses(bool all) {  // copies of the poses taken here, formatted on the writer thread
    if (!evw_) return;
    auto sm = std::make_shared<std::vector<Pose>>();
    sm->reserve(starts_.size());
    for (size_t q = 0; q < starts_.size(); ++q) sm->push_back(global_pose(starts_[q]));
    const size_t from = all ? 0 : ev_traj_sent_ - ev_traj_sent_ % 4;
    auto tr = std::make_shared<std::vector<std::pair<float, float>>>();
    for (size_t k = from; k < kf_.size(); k += 4) {
      const Pose g = global_pose(k);
      tr->push_back({(float)g.x, (float)g.y});
    }
    ev_traj_sent_ = kf_.size();
    evw_->push(-1, [sm, tr, from]() {
      std::string out = "{\"e\":\"poses\",\"sm\":[";
      char b[96];
      for (size_t q = 0; q < sm->size(); ++q) {
        std::snprintf(b, sizeof(b), "%s%.3f,%.3f,%.5f", q ? "," : "", (*sm)[q].x, (*sm)[q].y, (*sm)[q].t);
        out += b;
      }
      std::snprintf(b, sizeof(b), "],\"from\":%zu,\"traj\":[", from);
      out += b;
      for (size_t q = 0; q < tr->size(); ++q) {
        std::snprintf(b, sizeof(b), "%s%.2f,%.2f", q ? "," : "", (*tr)[q].first, (*tr)[q].second);
        out += b;
      }
      out += "]}\n";
      return out;
    });
  }
  void viewer_tick() {
    const int closed = (int)starts_.size() - 1;  // submaps before the open one
    if (kp_.free_space && kp_.async) {  // the cross judgement on the worker: queued here, applied when done
      // applied when done, never waited for, also with --async-delay: the cross judgement only marks ghosts for the
      // display (KfRec::gx; tracking and the loop search use the submap's own judgement, gh), so its timing cannot
      // change the trajectory. Waiting for it at a fixed keyframe cost mit-killian 125 s and 1.75 s frames.
      if (fs_job_.valid() && fs_job_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
        fs_apply(fs_job_.get(), closed);
      if (ev_closed_ < closed) {
        for (int sm = ev_closed_; sm < closed; ++sm) fs_queue_.insert(sm);
        for (int sm = 0; sm < ev_closed_; ++sm)
          for (int q = ev_closed_; q < closed; ++q)
            if (pose_dist(starts_[sm], starts_[q]) <=
                    kp_.fs_cross_r && fs_overlap(sm, q)) {
              fs_queue_.insert(sm);
              break;
            }
      }
      if (st_.optimisations > ev_opts_seen_) fs_pending_ = true;
      if (fs_pending_ && (int)kf_.size() - fs_global_kf_ >= kp_.fs_every) {
        for (int sm = 0; sm < closed; ++sm) fs_queue_.insert(sm);
        fs_pending_ = false, fs_global_kf_ = (int)kf_.size();
      }
      if (!fs_job_.valid() && !fs_queue_.empty()) fs_launch(closed);
    } else if (kp_.free_space && ev_closed_ < closed) {  // a submap closed: it and its neighbours judged on all their grids
      for (int sm = ev_closed_; sm < closed; ++sm) fs_classify(sm, true);
      // an earlier submap cleaned by the new one(s): only those within fs_cross_r of one can change
      for (int sm = 0; sm < ev_closed_; ++sm) {
        bool near = false;
        for (int q = ev_closed_; q < closed && !near; ++q)
          near = pose_dist(starts_[sm], starts_[q]) <=
                     kp_.fs_cross_r && fs_overlap(sm, q);
        if (near && fs_classify(sm, true)) ev_submap(sm);
      }
    }
    for (; ev_closed_ < closed; ++ev_closed_) ev_submap(ev_closed_);
    if (kf_.size() % 20 == 0 && !starts_.empty()) ev_submap((int)starts_.size() - 1);  // the open one, as it grows
    if (!kp_.async && st_.optimisations > ev_opts_seen_) fs_pending_ = kp_.free_space;
    if (!kp_.async && fs_pending_ && (int)kf_.size() - fs_global_kf_ >= kp_.fs_every) {
      // the poses changed: the global judgement again (rate-limited), changed submaps re-sent
      fs_global();
      for (int sm : fs_dirty_)
        if (sm < closed) ev_submap(sm);
      fs_dirty_.clear();
      fs_pending_ = false, fs_global_kf_ = (int)kf_.size();
    }
    if (st_.optimisations > ev_opts_seen_) {
      ev_opts_seen_ = st_.optimisations;
      ev_poses(true);
    } else if (kf_.size() % 10 == 0) {
      ev_poses(false);
    }
  }
  // a loop outcome. p: the query keyframe's pose (x y th) when it was matched; q: where the match puts it; o: the
  // matched submap's origin; sm: that submap; src: what made it a candidate (radius, overlap, place, fixed: the plain
  // search); w: the search window (m, rad); i, t: the keyframe's scan and time
  void ev_loop(const char* kind, const Snap& sn, int cur, const GEdge& e, int src, double wt, double wr) const {
    if (!ev_) return;
    static const char* SRC[] = {"radius", "overlap", "place", "fixed", "sc"};
    const Pose& P = sn.P[cur];
    const Pose& O = sn.P[e.a];
    const Pose q = comp(O, e.z);
    const int sm = (int)(std::upper_bound(sn.starts.begin(), sn.starts.end(), e.a) - sn.starts.begin()) - 1;
    char buf[1024];
    std::snprintf(buf, sizeof(buf),
                 "{\"e\":\"loop\",\"k\":\"%s\",\"i\":%d,\"t\":%.3f,\"p\":[%.3f,%.3f,%.4f],\"q\":[%.3f,%.3f,%.4f],"
                 "\"o\":[%.3f,%.3f,%.4f],\"oi\":%d,\"sm\":%d,\"src\":\"%s\",\"w\":[%.2f,%.3f],\"dg\":%d,\"ax\":%.4f,"
                 "\"H\":[%.4g,%.4g,%.4g,%.4g,%.4g,%.4g],\"tr\":%.4f,\"trn\":%.4f}\n",
                 kind, sn.K[cur]->scan, sn.K[cur]->t, P.x, P.y, P.t, q.x, q.y, q.t, O.x, O.y, O.t, sn.K[e.a]->scan, sm,
                 SRC[src < 0 || src > 4 ? 3 : src], wt, wr, (int)e.degen, e.axis, e.Hraw[0], e.Hraw[1], e.Hraw[2], e.Hraw[4],
                 e.Hraw[5], e.Hraw[8], e.tr, e.trn);
    ev_out(buf);
  }
  void ev_out(const char* line) const {  // the tracking thread writes; the worker collects (--async)
    if (kf_ev_buf) *kf_ev_buf += line;
    else if (evw_) evw_->line(line);
  }
  // adaptive search state (synchronous mode only: --async keeps the fixed search)
  double turn_acc_ = 0, since_turn_ = 0;
  std::vector<int> places_;                      // keyframes that are places
  std::vector<std::pair<int, int>> loop_pairs_;  // accepted loops (submap origin keyframe, query keyframe)
  struct Held {                                   // a big match waiting for a second that agrees
    GEdge e;
    Pose D;  // its correction: the global transform that moves the query keyframe onto the match
    int cur;
  };
  mutable std::vector<Held> held_;
  // ---- --lc-bnb: max-pooled grid pyramid of a submap's likelihood grid, and branch and bound over it
  struct Pyr {
    double x0 = 0, y0 = 0, res = 0.05;
    int nx = 0, ny = 0, nch = 1, H = 0;
    size_t bytes() const {
      size_t b = 0;
      for (const auto& v : L) b += v.size();
      return b;
    }
    // L[h](i, j, ch) = max of the fine grid over cells [i, i + 2^h) x [j, j + 2^h), as bytes (likelihood x 255,
    // rounded): the score bounds are exact for these values
    std::vector<std::vector<uint8_t>> L;
    inline uint8_t get(int h, int i, int j, int ch) const {
      const int pad = (1 << h) - 1, w = nx + pad, hh = ny + pad;
      i += pad, j += pad;
      if (i < 0 || j < 0 || i >= w || j >= hh) return 0;
      return L[h][((size_t)j * w + i) * nch + ch];
    }
  };
  struct PyrKey {
    int sm, span, nch, H;
    uint64_t fp;
    bool operator==(const PyrKey& o) const { return sm == o.sm && span == o.span && nch == o.nch && H >= o.H && fp == o.fp; }
  };
  mutable std::mutex pyr_mu_;
  mutable std::list<std::pair<PyrKey, std::shared_ptr<const Pyr>>> pyr_cache_;  // most recently used first

  // the keyframe poses a submap cloud is made of (sm with span neighbours), hashed: the cached pyramid is valid while
  // they have not moved
  uint64_t cloud_fp(const Snap& sn, int sm, int span) const {
    const int nsub = (int)sn.starts.size();
    const int q0 = span == 0 ? sm : span < 0 ? std::max(0, sm - 1) : std::max(0, sm - span),
              q1 = span <= 0 ? sm : std::min(nsub - kp_.render_submaps - 2, sm + span);
    uint64_t h = 1469598103934665603ull;
    auto mix = [&](uint64_t v) { h = (h ^ v) * 1099511628211ull; };
    for (int q = q0; q <= q1; ++q) {
      const int a = sn.starts[q], b = q + 1 < nsub ? sn.starts[q + 1] : (int)sn.K.size();
      mix((uint64_t)(b - a));
      for (int k = a; k < b; ++k)
        for (double v : {sn.P[k].x, sn.P[k].y, sn.P[k].t}) {
          uint64_t u;
          std::memcpy(&u, &v, 8);
          mix(u);
        }
    }
    return h;
  }

  std::shared_ptr<const Pyr> pyramid(const Snap& sn, int sm, int span, int nch, const std::vector<float>& MX,
                                     const std::vector<float>& MY, const std::vector<float>& MA, double wt,
                                     KfStats& st) const {
    const double res = 0.05, sig = 0.05;
    // deep enough for the widest window (lc_win_t_max): one pyramid per submap serves every window size
    int H = 0;
    while ((1 << H) < 2 * (int)std::round(std::max(wt, kp_.lc_win_t_max) / res) + 1 && H < kp_.lc_bnb_levels) ++H;
    const PyrKey key{sm, span, nch, H, cloud_fp(sn, sm, span)};
    {
      std::lock_guard<std::mutex> lk(pyr_mu_);
      for (auto it = pyr_cache_.begin(); it != pyr_cache_.end(); ++it)
        if (it->first == key) {
          pyr_cache_.splice(pyr_cache_.begin(), pyr_cache_, it);
          ++st.pyr_hits;
          return it->second;
        }
    }
    auto P = std::make_shared<Pyr>();
    const double m = 3 * sig;
    double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
    for (size_t i = 0; i < MX.size(); ++i)
      x0 = std::min(x0, (double)MX[i]), y0 = std::min(y0, (double)MY[i]), x1 = std::max(x1, (double)MX[i]),
      y1 = std::max(y1, (double)MY[i]);
    P->x0 = x0 - m, P->y0 = y0 - m, P->res = res, P->nch = nch, P->H = H;
    P->nx = (int)std::ceil((x1 - x0 + 2 * m) / res) + 1, P->ny = (int)std::ceil((y1 - y0 + 2 * m) / res) + 1;
    const int nx = P->nx, ny = P->ny;
    P->L.resize(H + 1);
    std::vector<uint8_t>& g = P->L[0];
    g.assign((size_t)nx * ny * nch, 0);
    const int R = (int)std::ceil(3 * sig / res);
    for (size_t i = 0; i < MX.size(); ++i) {  // the same Gaussian likelihood grid as the sweeps use
      const int ci = (int)std::floor((MX[i] - P->x0) / res), cj = (int)std::floor((MY[i] - P->y0) / res);
      int cs[3], ncs = 1;
      cs[0] = 0;
      if (nch > 1) {
        const int b = side_bin(MA[i]);
        cs[0] = b, cs[1] = (b + 1) & 3, cs[2] = (b + 3) & 3, ncs = 3;
      }
      for (int dj = -R; dj <= R; ++dj)
        for (int di = -R; di <= R; ++di) {
          const int ii = ci + di, jj = cj + dj;
          if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue;
          const double cx = P->x0 + (ii + 0.5) * res - MX[i], cy = P->y0 + (jj + 0.5) * res - MY[i];
          const uint8_t v = (uint8_t)std::lround(255.0 * std::exp(-0.5 * (cx * cx + cy * cy) / (sig * sig)));
          for (int q = 0; q < ncs; ++q) {
            uint8_t& cell = g[((size_t)jj * nx + ii) * nch + cs[q]];
            cell = std::max(cell, v);
          }
        }
    }
    for (int h = 1; h <= H; ++h) {  // L[h](i) = max(L[h-1](i), L[h-1](i + 2^(h-1))), in x then in y
      const int half = 1 << (h - 1), pad = (1 << h) - 1, w = nx + pad, hh = ny + pad, padp = half - 1, hp = ny + padp;
      std::vector<uint8_t> tx((size_t)w * hp * nch);  // x pass: rows of level h-1
      for (int j = -padp; j < ny; ++j)
        for (int i = -pad; i < nx; ++i)
          for (int c = 0; c < nch; ++c)
            tx[((size_t)(j + padp) * w + (i + pad)) * nch + c] = std::max(P->get(h - 1, i, j, c), P->get(h - 1, i + half, j, c));
      auto gx = [&](int i, int j, int c) {
        j += padp;
        return (j < 0 || j >= hp) ? (uint8_t)0 : tx[((size_t)j * w + (i + pad)) * nch + c];
      };
      std::vector<uint8_t>& Lh = P->L[h];
      Lh.assign((size_t)w * hh * nch, 0);
      for (int j = -pad; j < ny; ++j)
        for (int i = -pad; i < nx; ++i)
          for (int c = 0; c < nch; ++c)
            Lh[((size_t)(j + pad) * w + (i + pad)) * nch + c] = std::max(gx(i, j, c), gx(i, j + half, c));
    }
    ++st.pyr_built;
    st.pyr_mb_max = std::max(st.pyr_mb_max, P->bytes() / 1048576.0);
    std::lock_guard<std::mutex> lk(pyr_mu_);
    pyr_cache_.emplace_front(key, P);
    size_t total = 0;
    for (const auto& e : pyr_cache_) total += e.second->bytes();
    while (pyr_cache_.size() > 1 && total > kp_.lc_bnb_cache_mb * 1048576.0)
      total -= pyr_cache_.back().second->bytes(), pyr_cache_.pop_back();
    return P;
  }

  // Branch and bound over (heading, x, y) on the lattice res x lc_step_r, within +-wt / +-wr of T0: the best pose
  // (its fine-grid score, as the sweeps score) and whether another pose 0.5 m / 5 deg away scores above max_second x
  // the best (the search for it stops at the first one: only the ambiguity test needs it)
  template <class HitT>
  void bnb_search(const Pyr& py, const std::vector<float>& sx, const std::vector<float>& sy, const std::vector<float>& sa,
                  const Pose& T0, double wt, double wr, HitT& best, double& second, double min_score, double max_second,
                  KfStats& st) const {
    const double res = py.res, str = kp_.lc_step_r;
    const int nt = (int)std::round(wt / res), na = (int)std::round(wr / str), M = (int)sx.size();
    // per heading: each query point's cell at zero offset, and its channel
    const int NA = 2 * na + 1;
    std::vector<int> ci((size_t)NA * M), cj((size_t)NA * M), cc((size_t)NA * M, 0);
    for (int a = 0; a < NA; ++a) {
      const double th = T0.t + (a - na) * str, c = std::cos(th), s = std::sin(th);
      for (int k = 0; k < M; ++k) {
        const double X = T0.x + c * sx[k] - s * sy[k], Y = T0.y + s * sx[k] + c * sy[k];
        ci[(size_t)a * M + k] = (int)std::floor((X - py.x0) / res);
        cj[(size_t)a * M + k] = (int)std::floor((Y - py.y0) / res);
        if (py.nch > 1) cc[(size_t)a * M + k] = side_bin(sa[k] + th);
      }
    }
    struct Node { float s; int a, ix, iy, h; };
    long nodes = 0;
    auto bound = [&](int a, int ix, int iy, int h, long& cnt) {
      ++cnt;
      const int* I = &ci[(size_t)a * M];
      const int* J = &cj[(size_t)a * M];
      const int* C = &cc[(size_t)a * M];
      long sum = 0;
      for (int k = 0; k < M; ++k) sum += py.get(h, I[k] + ix, J[k] + iy, C[k]);
      return (float)(sum / (255.0 * M));
    };
    const int H = py.H;
    // excl: the second search skips the zone around the best; a region wholly inside it is pruned
    // the search: start cells bounded in parallel, then each explored depth-first by one thread (OpenMP); a region is
    // pruned only when its bound is strictly below the best so far, and equal scores go to the smaller (heading, x,
    // y) index, so the result does not depend on the threads' order
    auto search = [&](float thr, bool excl, int ba, int bx, int by, float stop_above) {
      Node out{-1.f, 0, 0, 0, 0};
      const int za = (int)std::floor(0.087 / str), zt = (int)std::floor(0.5 / res);
      auto inside = [&](const Node& n) {  // the whole region within the zone
        const int span = (1 << n.h) - 1;
        if (std::abs(n.a - ba) > za) return false;
        const int fx = std::max(std::abs(n.ix - bx), std::abs(n.ix + span - bx)),
                  fy = std::max(std::abs(n.iy - by), std::abs(n.iy + span - by));
        return (double)fx * fx + (double)fy * fy <= (double)zt * zt;
      };
      std::vector<Node> top;
      for (int a = 0; a < NA; ++a)
        for (int ix = -nt; ix <= nt; ix += 1 << H)
          for (int iy = -nt; iy <= nt; iy += 1 << H) {
            Node n{0.f, a, ix, iy, H};
            if (excl && inside(n)) continue;
            top.push_back(n);
          }
      long cnt0 = 0;
#pragma omp parallel for schedule(static) reduction(+ : cnt0) if (kp_.omp)
      for (long t = 0; t < (long)top.size(); ++t) top[t].s = bound(top[t].a, top[t].ix, top[t].iy, H, cnt0);
      nodes += cnt0;
      std::sort(top.begin(), top.end(), [](const Node& x, const Node& y) {
        return x.s > y.s || (x.s == y.s && std::tie(x.a, x.ix, x.iy) < std::tie(y.a, y.ix, y.iy));
      });
      std::atomic<float> best_s(thr);
      std::atomic<bool> done(false);
      std::mutex mu;
      auto better = [](const Node& x, const Node& y) {
        return x.s > y.s || (x.s == y.s && std::tie(x.a, x.ix, x.iy) < std::tie(y.a, y.ix, y.iy));
      };
      long cnt1 = 0;
#pragma omp parallel for schedule(dynamic, 1) reduction(+ : cnt1) if (kp_.omp)
      for (long t = 0; t < (long)top.size(); ++t) {
        if (done.load(std::memory_order_relaxed) || top[t].s < best_s.load(std::memory_order_relaxed)) continue;
        long cnt = 0;
        std::function<void(const Node&)> go = [&](const Node& n) {
          if (done.load(std::memory_order_relaxed) || n.s < best_s.load(std::memory_order_relaxed)) return;
          if (n.h == 0) {
            if (n.ix > nt || n.iy > nt) return;
            if (excl && inside(n)) return;
            std::lock_guard<std::mutex> lk(mu);
            if (out.s < 0 || better(n, out)) {
              out = n;
              if (n.s > best_s.load()) best_s.store(n.s);
              if (n.s > stop_above) done.store(true);
            }
            return;
          }
          const int half = 1 << (n.h - 1);
          Node ch[4];
          int m = 0;
          for (int dx = 0; dx < 2; ++dx)
            for (int dy = 0; dy < 2; ++dy) {
              Node c{0.f, n.a, n.ix + dx * half, n.iy + dy * half, n.h - 1};
              if (c.ix > nt || c.iy > nt) continue;
              if (excl && inside(c)) continue;
              c.s = bound(c.a, c.ix, c.iy, c.h, cnt);
              ch[m++] = c;
            }
          std::sort(ch, ch + m, [&](const Node& x, const Node& y) { return better(x, y); });
          for (int k = 0; k < m; ++k) go(ch[k]);
        };
        go(top[t]);
        cnt1 += cnt;
      }
      nodes += cnt1;
      if (out.s >= 0 && out.s <= thr) out.s = -1.f;  // only a pose above the threshold counts
      return out;
    };
    const auto t0 = std::chrono::steady_clock::now();
    // only poses scoring at least min_score can be accepted: nothing below it is explored (a candidate without one
    // returns score 0 and is rejected, as it would be anyway)
    Node b = search((float)min_score - 1e-6f, false, 0, 0, 0, 2.f);
    if (b.s < 0) b = Node{0.f, na, 0, 0, 0};
    best = HitT{(double)b.s, T0.x + b.ix * res, T0.y + b.iy * res, T0.t + (b.a - na) * str};
    const long n1 = nodes;
    const auto t1 = std::chrono::steady_clock::now();
    second = 0;
    if (b.s > 0) {
      const float thr = (float)(max_second * b.s);
      const Node s2 = search(thr, true, b.a, b.ix, b.iy, thr);
      if (s2.s > 0) second = s2.s;
    }
    st.bnb_nodes += nodes, st.bnb_nodes2 += nodes - n1;
    st.lt_bnb2 += std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
    (void)t0;
    static const bool check = std::getenv("CT_BNB_CHECK") != nullptr;
    if (check && nt <= 30) {  // the full lattice by brute force (small windows): the branch and bound must find its maximum
      float bf = -1;
      for (int a = 0; a < NA; ++a)
        for (int ix = -nt; ix <= nt; ++ix)
          for (int iy = -nt; iy <= nt; ++iy) bf = std::max(bf, bound(a, ix, iy, 0, nodes));
      static long n_chk = 0, n_bad = 0;
      ++n_chk;
      if (std::fabs(bf - b.s) > 1e-5f) ++n_bad, std::fprintf(stderr, "bnb check: brute force %.6f, bnb %.6f\n", bf, b.s);
      if (n_chk % 50 == 0) std::fprintf(stderr, "bnb check: %ld searches, %ld mismatches\n", n_chk, n_bad);
    }
  }

  mutable std::vector<int> last_wide_;                         // per submap: the keyframe of its last wide search
  mutable std::vector<std::vector<int64_t>> footprint_;        // per submap: occupied cells (sorted), its frame
  mutable std::vector<std::array<uint8_t, 720>> place_desc_;   // per place: descriptor (both sides), when known
  mutable std::vector<uint8_t> place_desc_ok_;
  mutable std::vector<ScDesc> sc_db_;  // --lc-detectors sc: per keyframe descriptor, when computed
  mutable std::vector<uint8_t> sc_ok_;
  std::vector<int> starts_;  // first keyframe of every submap
  bool sub_degen_ = false;
};
