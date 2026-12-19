// cad_cv: CAD walls from a SLAM run by computer vision, refined by the point cloud; every point labelled (none deleted).
//
//   cad_cv <scans.bin> <trajectory.tum> <out_prefix> [--res 0.05] [--rmax 15] [--png] [--chunk 15] [--arcs]
//          [--island-area 2.5] [--free-margin 0.25] [--thick]
//
// Lines are the default. --chunk L: walls extracted per stretch of L m of path (poses agree within a stretch),
// associated across stretches (witnesses) and refitted together. --arcs: circular arcs (opt-in; general curves need
// another model). Islands (clutter) are filled object outlines (faces and unseen inside), ringed by free space, smaller
// than --island-area: a larger box and a small closed room look the same to a 2-D scan.
//
// 1. Images (res): HIT = cells hit >= 2 times; FREE = cells crossed by beams (counted only up to `--free-margin` before
//    each beam's own hit, so grazing beams and the pose error do not see through wall faces); a hit cell is never free.
// 2. Point labels: transient (its cell was seen through >= 3x as often as it was hit, and >= 5 times: people, moved
//    objects; kept, not used for walls), clutter (on an island: a non-free component enclosed by free space, hit,
//    two-dimensional (minAreaRect's short side > 20 cm), smaller than 2.5 m2), structure (within 5 cm of a refined
//    wall), other.
// 3. Initial walls: cv::HoughLinesP on the structure candidates (hit, not transient, not island, next to free space),
//    gaps up to 0.5 m bridged, segments >= 0.5 m.
// 4. Refinement: overlapping detections clustered (angle 4 deg, offset 10 cm, overlap); per cluster the usable points in
//    a 10 cm band, cv::fitLine with the Huber loss, endpoints from the inliers' extent, split at gaps > 0.5 m (doors).
// 5. Arcs first (before lines, so lines do not cut them into chords): a normal-guided circle vote (normals across walls
//    from the Hessian of the blurred hit image), each candidate refitted to the points (Kasa, then geometric Gauss-Newton
//    with Huber weights), runs along the circle with gaps up to 0.3 m, each run kept only if long enough (0.5 m), curved
//    enough to tell (sagitta >= 5 cm), fitted clearly worse by one line (x2) and by a corner (two lines, x1.5); duplicates
//    (support already used) dropped; total >= 1.5 m. Their pixels are removed before HoughLinesP.
// 6. After the line clustering: collinear walls merged (overlap or touch); short pieces merged across gaps that are not
//    free (occlusions; a free gap is a door and stays open); `--thick` pairs parallel faces (off by default: the laser
//    sees faces, and localization was worse with centrelines); a final refinement of every wall and arc on the point
//    cloud (robust fit, extents from the points); endpoints snapped to the intersection with another wall's line within
//    0.35 m (L corners, T junctions).
// Output: <out>.json (walls, label counts, timings), <out>.labels (uint8 per point: 0 other, 1 structure, 2 clutter,
// 3 transient), <out>.pts (float32 x, y per point), <out>.png with --png.
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <numeric>
#include <set>
#include <map>
#include <climits>
#include <string>
#include <vector>

namespace {
struct Pose { double x, y, t; };
struct Seg { cv::Point2d n; double rho, u0, u1, rms = 0, thick = 0, half = 0; int support = 0, faces = 1, chunk = -1, wit = 1, dir_id = -1, vline = -1; };
struct Gap { double u0, u1; int type; };  // 0 door (seen through, <= 2.5 m), 1 occluded (never seen), 2 blocked (other hits), 3 opening (seen through, wider: a junction, an open side)
struct VLine { double theta, rho; std::vector<int> walls; std::vector<Gap> gaps; };  // half: faces at rho +- half
struct Arc { cv::Point2d c; double r = 0, rms = 0; std::vector<std::pair<double, double>> runs; int support = 0; };  // runs: radians

double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

bool read_bin(const std::string& p, int& n, int& nb, std::vector<double>& st, std::vector<double>& ang,
              std::vector<double>& bt, std::vector<float>& sc) {
  FILE* f = std::fopen(p.c_str(), "rb");
  if (!f) return false;
  int32_t h[2];
  double period;
  bool ok = std::fread(h, 4, 2, f) == 2 && std::fread(&period, 8, 1, f) == 1;
  n = h[0], nb = h[1];
  st.resize(n), ang.resize(nb), bt.resize(nb), sc.resize(size_t(n) * nb);
  ok = ok && std::fread(st.data(), 8, n, f) == size_t(n) && std::fread(ang.data(), 8, nb, f) == size_t(nb) &&
       std::fread(bt.data(), 8, nb, f) == size_t(nb) && std::fread(sc.data(), 4, sc.size(), f) == sc.size();
  std::fclose(f);
  return ok;
}

bool read_tum(const std::string& p, std::vector<double>& t, std::vector<Pose>& P) {
  std::ifstream f(p);
  double a[8];
  while (f >> a[0] >> a[1] >> a[2] >> a[3] >> a[4] >> a[5] >> a[6] >> a[7]) {
    t.push_back(a[0]);
    P.push_back({a[1], a[2], 2 * std::atan2(a[6], a[7])});
  }
  for (size_t i = 1; i < P.size(); ++i) P[i].t = P[i - 1].t + wrap(P[i].t - P[i - 1].t);  // unwrapped
  return !t.empty();
}

Pose interp(const std::vector<double>& t, const std::vector<Pose>& P, double q) {
  if (q <= t.front()) return P.front();
  if (q >= t.back()) return P.back();
  size_t k = std::upper_bound(t.begin(), t.end(), q) - t.begin();
  double w = (q - t[k - 1]) / std::max(t[k] - t[k - 1], 1e-9);
  return {P[k - 1].x + w * (P[k].x - P[k - 1].x), P[k - 1].y + w * (P[k].y - P[k - 1].y),
          P[k - 1].t + w * (P[k].t - P[k - 1].t)};
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) {
    std::fprintf(stderr, "usage: %s scans.bin trajectory.tum out_prefix [--res 0.05] [--rmax 15] [--free-margin 0.25] [--png]\n", argv[0]);
    return 2;
  }
  double RES = 0.05, RMAX = 15, MARGIN = 0.25, ISL_AREA = 2.5;
  bool png = false, THICK = false, ARCS = false, CONSTRAIN = true;
  double C_ANG = 2.0, C_OFF = 0.05;
  bool CORNER_EXCL = true, DMU = true;  // corner points left out of wall refits; Pottmann's d_mu for collinear groups  // constraint tolerances: degrees (parallel, perpendicular), metres (collinear)
  double CHUNK = 0;  // > 0: walls extracted per stretch of CHUNK m of path, then associated and merged across stretches
  for (int a = 4; a < argc; ++a) {
    std::string s = argv[a];
    if (s == "--res") RES = std::atof(argv[++a]);
    else if (s == "--rmax") RMAX = std::atof(argv[++a]);
    else if (s == "--free-margin") MARGIN = std::atof(argv[++a]);
    else if (s == "--island-area") ISL_AREA = std::atof(argv[++a]);
    else if (s == "--png") png = true;
    else if (s == "--thick") THICK = true;
    else if (s == "--arcs") ARCS = true;
    else if (s == "--no-constraints") CONSTRAIN = false;
    else if (s == "--no-corner-excl") CORNER_EXCL = false;
    else if (s == "--collinear") DMU = std::string(argv[++a]) == "dmu";
    else if (s == "--c-ang") C_ANG = std::atof(argv[++a]);
    else if (s == "--c-off") C_OFF = std::atof(argv[++a]);
    else if (s == "--chunk") CHUNK = std::atof(argv[++a]);
  }
  auto T0 = std::chrono::steady_clock::now();
  auto secs = [&]() { return std::chrono::duration<double>(std::chrono::steady_clock::now() - T0).count(); };
  int n, nb;
  std::vector<double> st, ang, bt, tt;
  std::vector<float> sc;
  std::vector<Pose> P;
  if (!read_bin(argv[1], n, nb, st, ang, bt, sc) || !read_tum(argv[2], tt, P)) {
    std::fprintf(stderr, "cannot read the inputs\n");
    return 1;
  }
  // ---- points (deskewed: each beam at the trajectory's pose at its own time) and beam origins
  std::vector<cv::Point2d> pts;
  std::vector<cv::Point2d> org;  // the beam's origin (for free space)
  std::vector<int> pscan;        // the point's scan
  pts.reserve(size_t(n) * nb / 2), org.reserve(size_t(n) * nb / 2);
  for (int i = 0; i < n; ++i) {
    if (st[i] < tt.front() || st[i] > tt.back()) continue;
    for (int j = 0; j < nb; ++j) {
      double r = sc[size_t(i) * nb + j];
      if (!std::isfinite(r) || r < 0.1 || r > RMAX) continue;
      Pose q = interp(tt, P, st[i] + bt[j]);
      double a = q.t + ang[j];
      pts.push_back({q.x + r * std::cos(a), q.y + r * std::sin(a)});
      pscan.push_back(i);
      org.push_back({q.x, q.y});
    }
  }
  double xmin = 1e18, ymin = 1e18, xmax = -1e18, ymax = -1e18;
  for (auto& p : pts) xmin = std::min(xmin, p.x), ymin = std::min(ymin, p.y), xmax = std::max(xmax, p.x), ymax = std::max(ymax, p.y);
  const double lx = xmin - 2, ly = ymin - 2;
  const int NX = int(std::ceil((xmax - xmin + 4) / RES)), NY = int(std::ceil((ymax - ymin + 4) / RES));
  auto cx = [&](double x) { return int((x - lx) / RES); };
  auto cy = [&](double y) { return int((y - ly) / RES); };
  // ---- images
  // two free images: `free` stops MARGIN before each hit (for the transient test: grazing beams and the pose error must
  // not see through wall faces); `free10` stops 10 cm before (for islands: the free space around an object)
  cv::Mat hit = cv::Mat::zeros(NY, NX, CV_32S), free = cv::Mat::zeros(NY, NX, CV_32S), free10 = cv::Mat::zeros(NY, NX, CV_32S);
  for (auto& p : pts) hit.at<int>(cy(p.y), cx(p.x))++;
#pragma omp parallel
  {
    cv::Mat fl = cv::Mat::zeros(NY, NX, CV_32S), fl10 = cv::Mat::zeros(NY, NX, CV_32S);
#pragma omp for schedule(static)
    for (long k = 0; k < long(pts.size()); ++k) {
      const double dx = pts[k].x - org[k].x, dy = pts[k].y - org[k].y, L = std::hypot(dx, dy);
      const double end = L - MARGIN, end10 = L - 0.10;
      int last = -1;
      for (double s = 0; s < end10; s += 0.4 * RES) {
        const int ix = cx(org[k].x + dx * s / L), iy = cy(org[k].y + dy * s / L);
        if (ix < 0 || iy < 0 || ix >= NX || iy >= NY) break;
        const int id = iy * NX + ix;
        if (id != last) {  // each cell once per beam
          fl10.at<int>(iy, ix)++, last = id;
          if (s < end) fl.at<int>(iy, ix)++;
        }
      }
    }
#pragma omp critical
    { free += fl; free10 += fl10; }
  }
  const double t_img = secs();
  cv::Mat HIT = hit >= 2;                               // 8U masks (255 / 0)
  cv::Mat TRANS = (free >= 5) & (free >= 3 * hit) & (hit > 0);
  cv::Mat F = (free >= 2) & ~HIT;
  // ---- islands: non-free components enclosed by free space, hit, two-dimensional, small
  cv::Mat F10 = (free10 >= 2) & ~HIT;  // islands: the free space right up to the objects
  // ---- islands: an object's OUTLINE (its faces and its unseen inside together) enclosed by free space: outer contours of
  // the non-free area, filled; small (< ISL_AREA), two-dimensional (minAreaRect's short side > 20 cm), hit, and ringed by
  // free space (>= 80 % of a 2-cell ring around the filled outline is free)
  cv::Mat ISL = cv::Mat::zeros(NY, NX, CV_8U);
  int n_islands = 0;
  {
    std::vector<std::vector<cv::Point>> cs;
    cv::Mat nonfree = ~F10;
    std::vector<cv::Vec4i> hier;
    // CCOMP: every component's outer boundary (objects inside the free space are themselves inside a hole)
    cv::findContours(nonfree, cs, hier, cv::RETR_CCOMP, cv::CHAIN_APPROX_NONE);
    for (size_t ci = 0; ci < cs.size(); ++ci) {
      if (hier[ci][3] != -1) continue;  // a hole's boundary, not an outline
      auto& c = cs[ci];
      const double area = cv::contourArea(c) * RES * RES;
      if (area < 0.04 || area >= ISL_AREA || c.size() < 4) continue;
      const cv::RotatedRect rr = cv::minAreaRect(c);
      if ((std::min(rr.size.width, rr.size.height) + 1) * RES <= 0.20) continue;
      const cv::Rect bb = cv::boundingRect(c) & cv::Rect(0, 0, NX, NY);
      const cv::Rect big = cv::Rect(bb.x - 3, bb.y - 3, bb.width + 6, bb.height + 6) & cv::Rect(0, 0, NX, NY);
      if (std::getenv("CAD_CV_DEBUG")) std::fprintf(stderr, "contour: area %.2f m2, short side %.2f m, bbox %dx%d at %d,%d\n", area, (std::min(rr.size.width, rr.size.height) + 1) * RES, bb.width, bb.height, bb.x, bb.y);
      if (big.x == 0 || big.y == 0 || big.x + big.width == NX || big.y + big.height == NY) continue;  // touches the border
      cv::Mat fill = cv::Mat::zeros(big.size(), CV_8U), ring;
      std::vector<std::vector<cv::Point>> one{c};
      cv::drawContours(fill, one, 0, cv::Scalar(255), cv::FILLED, cv::LINE_8, cv::noArray(), INT_MAX, -big.tl());
      cv::dilate(fill, ring, cv::Mat::ones(5, 5, CV_8U));
      ring &= ~fill;
      const int nring = cv::countNonZero(ring), nfree = cv::countNonZero(ring & F10(big));
      const int nhit = cv::countNonZero(fill & HIT(big));
      if (std::getenv("CAD_CV_DEBUG")) std::fprintf(stderr, "outline: area %.2f m2, ring %d free %d, hits %d\n", area, nring, nfree, nhit);
      if (nring == 0 || nfree < 0.8 * nring || nhit < 10) continue;
      ISL(big) |= fill;
      ++n_islands;
    }
  }
  // ---- point labels (first pass): transient, clutter
  std::vector<uint8_t> label(pts.size(), 0);
  for (size_t k = 0; k < pts.size(); ++k) {
    const int ix = cx(pts[k].x), iy = cy(pts[k].y);
    if (TRANS.at<uchar>(iy, ix)) label[k] = 3;
    else if (ISL.at<uchar>(iy, ix)) label[k] = 2;
  }
  // ---- initial walls: HoughLinesP on the structure candidates
  cv::Mat nearF;
  {  // "next to free space": within the free-space margin (free stops MARGIN before each hit) plus 10 cm
    const int r = int(std::ceil((MARGIN + 0.10) / RES));
    cv::dilate(F, nearF, cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(2 * r + 1, 2 * r + 1)));
  }
  cv::Mat cand = HIT & ~TRANS & ~ISL & nearF;
  // usable points for fitting: not transient, not clutter; a grid index for band queries
  std::vector<int> usable;
  for (size_t k = 0; k < pts.size(); ++k)
    if (label[k] == 0) usable.push_back(int(k));
  std::vector<std::vector<int>> grid(size_t(NX) * NY);
  for (int k : usable) grid[size_t(cy(pts[k].y)) * NX + cx(pts[k].x)].push_back(k);

  // ---- ARCS first (so lines do not chop them into chords): normal-guided circle vote on the candidate pixels.
  // Normals across walls from the Hessian of the blurred hit image; each pixel votes for centres c = p +- r n.
  std::vector<Arc> arcs;
  if (ARCS) {  // circular arcs: opt-in (--arcs); general curves need another model (later)
    cv::Mat Hf, Hxx, Hyy, Hxy;
    cv::Mat hf;
    hit.convertTo(hf, CV_32F);
    cv::GaussianBlur(hf, Hf, cv::Size(0, 0), 1.5);
    cv::Sobel(Hf, Hxx, CV_32F, 2, 0, 5), cv::Sobel(Hf, Hyy, CV_32F, 0, 2, 5), cv::Sobel(Hf, Hxy, CV_32F, 1, 1, 5);
    std::vector<cv::Point> px;
    std::vector<cv::Point2d> pn;
    for (int y = 1; y < NY - 1; ++y)
      for (int x = 1; x < NX - 1; ++x) {
        if (!cand.at<uchar>(y, x)) continue;
        const double a = Hxx.at<float>(y, x), c = Hyy.at<float>(y, x), b = Hxy.at<float>(y, x);
        const double l1 = 0.5 * (a + c) - std::sqrt(0.25 * (a - c) * (a - c) + b * b);  // most negative: across
        cv::Point2d v(b, l1 - a);
        if (std::hypot(v.x, v.y) < 1e-9) v = {l1 - c, b};
        const double vn = std::hypot(v.x, v.y);
        if (vn < 1e-9) continue;
        px.push_back({x, y}), pn.push_back(v / vn);
      }
    struct Cand { double votes, x, y, r; };
    std::vector<Cand> cands;
    cv::Mat acc(NY, NX, CV_32F);
    for (double r = 0.8; r <= 15.0; r += 2 * RES) {
      acc.setTo(0);
      const double rp = r / RES;
      for (size_t i = 0; i < px.size(); ++i)
        for (int sgn : {1, -1}) {
          const int X = int(std::lround(px[i].x + sgn * rp * pn[i].x)), Y = int(std::lround(px[i].y + sgn * rp * pn[i].y));
          if (X >= 0 && Y >= 0 && X < NX && Y < NY) acc.at<float>(Y, X) += 1;
        }
      cv::Mat sm;
      cv::boxFilter(acc, sm, -1, cv::Size(7, 7), cv::Point(-1, -1), false);  // 35 cm: normals are noisy at large radii
      for (int k = 0; k < 3; ++k) {
        double mx;
        cv::Point at;
        cv::minMaxLoc(sm, nullptr, &mx, nullptr, &at);
        if (mx < 30) break;
        cands.push_back({mx, lx + (at.x + 0.5) * RES, ly + (at.y + 0.5) * RES, r});
        cv::circle(sm, at, 10, cv::Scalar(0), -1);
      }
    }
    std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.votes > b.votes; });
    // verification: refit to the points; support in runs across gaps; normals radial; clearly better than a line
    std::vector<char> used_px(px.size(), 0);
    for (const Cand& cd : cands) {
      if (arcs.size() >= 30) break;
      bool dup = false;
      for (const Arc& a : arcs) dup |= std::hypot(a.c.x - cd.x, a.c.y - cd.y) < 0.5 && std::fabs(a.r - cd.r) < 0.5;
      if (dup) continue;
      cv::Point2d c(cd.x, cd.y);
      double r = cd.r;
      std::vector<cv::Point2d> Q;
      for (int it = 0; it < 4; ++it) {
        const double band = it == 0 ? 0.15 : 0.05;
        Q.clear();
        const int x0 = std::max(0, cx(c.x - r - band)), x1 = std::min(NX - 1, cx(c.x + r + band));
        const int y0 = std::max(0, cy(c.y - r - band)), y1 = std::min(NY - 1, cy(c.y + r + band));
        for (int y = y0; y <= y1; ++y)
          for (int x = x0; x <= x1; ++x) {
            const double gx = lx + (x + 0.5) * RES - c.x, gy = ly + (y + 0.5) * RES - c.y;
            if (std::fabs(std::hypot(gx, gy) - r) > band + RES) continue;
            for (int k : grid[size_t(y) * NX + x])
              if (std::fabs(std::hypot(pts[k].x - c.x, pts[k].y - c.y) - r) < band) Q.push_back(pts[k]);
          }
        if (Q.size() < 30) break;
        // algebraic (Kasa) fit, then geometric Gauss-Newton with Huber weights
        cv::Mat A(int(Q.size()), 3, CV_64F), bb(int(Q.size()), 1, CV_64F), sol;
        for (int i = 0; i < int(Q.size()); ++i)
          A.at<double>(i, 0) = 2 * Q[i].x, A.at<double>(i, 1) = 2 * Q[i].y, A.at<double>(i, 2) = 1, bb.at<double>(i) = Q[i].x * Q[i].x + Q[i].y * Q[i].y;
        if (it == 0 && cv::solve(A, bb, sol, cv::DECOMP_SVD)) {
          c = {sol.at<double>(0), sol.at<double>(1)};
          r = std::sqrt(std::max(sol.at<double>(2) + c.x * c.x + c.y * c.y, 1e-9));
        }
        for (int g = 0; g < 5; ++g) {
          cv::Matx33d H = cv::Matx33d::zeros();
          cv::Vec3d gv(0, 0, 0);
          for (auto& q : Q) {
            const double dx = q.x - c.x, dy = q.y - c.y, d = std::hypot(dx, dy) + 1e-12, e = d - r;
            const double w = std::fabs(e) < 0.02 ? 1.0 : 0.02 / std::fabs(e);
            const cv::Vec3d J(-dx / d, -dy / d, -1);
            H += w * J * J.t(), gv += w * e * J;
          }
          const cv::Vec3d st = -(H.inv(cv::DECOMP_SVD) * gv);
          c.x += st[0], c.y += st[1], r += st[2];
        }
      }
      if (Q.size() < 30 || r < 0.8 || r > 15) continue;
      // support with radial normals only (clutter crossing the circle is not a curved wall)
      std::vector<double> ang_s;
      std::vector<size_t> sup_px;
      double ss = 0;
      int nshared = 0;
      for (size_t i = 0; i < px.size(); ++i) {
        const double gx = lx + (px[i].x + 0.5) * RES - c.x, gy = ly + (px[i].y + 0.5) * RES - c.y, d = std::hypot(gx, gy);
        if (std::fabs(d - r) > 0.05) continue;
        if (std::fabs((gx * pn[i].x + gy * pn[i].y) / d) < 0.95) continue;
        sup_px.push_back(i), nshared += used_px[i];
      }
      if (sup_px.size() < 30 || nshared > 0.5 * sup_px.size()) continue;  // a duplicate of an accepted arc
      std::vector<std::pair<double, size_t>> as;
      for (size_t i : sup_px) as.push_back({std::atan2(ly + (px[i].y + 0.5) * RES - c.y, lx + (px[i].x + 0.5) * RES - c.x), i});
      std::sort(as.begin(), as.end());
      for (auto& q : as) ang_s.push_back(q.first);
      for (auto& q : Q) { const double e = std::hypot(q.x - c.x, q.y - c.y) - r; ss += e * e; }
      const double arms = std::sqrt(ss / Q.size());
      if (ang_s.size() < 30) continue;
      // runs along the circle (gaps up to 0.3 m of arc); each run validated on its own: long enough, curved enough
      // to be seen (sagitta >= 5 cm), and fitted clearly worse by one straight line than by the circle
      Arc arc;
      arc.c = c, arc.r = r, arc.rms = arms, arc.support = int(Q.size());
      const double gap = 0.3 / r;
      std::vector<std::pair<size_t, size_t>> runs_ix;
      size_t s0 = 0;
      for (size_t k = 1; k <= as.size(); ++k)
        if (k == as.size() || as[k].first - as[k - 1].first > gap) runs_ix.push_back({s0, k - 1}), s0 = k;
      double total = 0;
      std::vector<size_t> acc_px;
      for (auto& ri : runs_ix) {
        const double a0 = as[ri.first].first, a1 = as[ri.second].first, span = a1 - a0, len = span * r;
        if (len < 0.5 || ri.second - ri.first + 1 < 10) continue;
        if (r * (1 - std::cos(0.5 * span)) < 0.05) continue;                       // too flat to tell from a line
        std::vector<cv::Point2f> L;
        double ass = 0;
        for (size_t k = ri.first; k <= ri.second; ++k) {
          const size_t i = as[k].second;
          const cv::Point2d g(lx + (px[i].x + 0.5) * RES, ly + (px[i].y + 0.5) * RES);
          L.push_back(cv::Point2f(float(g.x), float(g.y)));
          const double e = std::hypot(g.x - c.x, g.y - c.y) - r;
          ass += e * e;
        }
        cv::Vec4f fl;
        cv::fitLine(L, fl, cv::DIST_L2, 0, 0.01, 0.01);
        double lss = 0;
        for (auto& q : L) { const double e = (q.x - fl[2]) * fl[1] - (q.y - fl[3]) * fl[0]; lss += e * e; }
        const double arc_rms = std::max(std::sqrt(ass / L.size()), 0.01);
        if (std::sqrt(lss / L.size()) < 2.0 * arc_rms) continue;
        {  // a corner (two lines meeting) must not explain it as well: split at the point farthest from the chord
          const cv::Point2f A = L.front(), B = L.back();
          const cv::Point2f ch = B - A;
          const double chn = std::hypot(ch.x, ch.y) + 1e-9;
          size_t kb = 0;
          double db = -1;
          for (size_t k = 0; k < L.size(); ++k) {
            const double d = std::fabs((L[k].x - A.x) * ch.y - (L[k].y - A.y) * ch.x) / chn;
            if (d > db) db = d, kb = k;
          }
          if (kb < 5 || kb + 5 > L.size()) { /* the bend at an end: not a corner */ }
          else {
            double css = 0;
            for (int h = 0; h < 2; ++h) {
              std::vector<cv::Point2f> Hh(L.begin() + (h ? kb : 0), h ? L.end() : L.begin() + kb + 1);
              cv::Vec4f f2;
              cv::fitLine(Hh, f2, cv::DIST_L2, 0, 0.01, 0.01);
              for (auto& q : Hh) { const double e = (q.x - f2[2]) * f2[1] - (q.y - f2[3]) * f2[0]; css += e * e; }
            }
            if (std::sqrt(css / (L.size() + 1)) < 1.5 * arc_rms) continue;  // a corner, not a curve
          }
        }
        arc.runs.push_back({a0, a1}), total += len;
        for (size_t k = ri.first; k <= ri.second; ++k) acc_px.push_back(as[k].second);
      }
      if (total < 1.5) continue;
      for (size_t i : acc_px) used_px[i] = 1;
      arcs.push_back(arc);
    }
    // the arcs' pixels are not offered to the line detector
    for (const Arc& a : arcs)
      for (size_t i = 0; i < px.size(); ++i) {
        const double gx = lx + (px[i].x + 0.5) * RES - a.c.x, gy = ly + (px[i].y + 0.5) * RES - a.c.y;
        if (std::fabs(std::hypot(gx, gy) - a.r) > 0.08) continue;
        double an = std::atan2(gy, gx);
        for (auto& rn : a.runs) {
          double aa = an;
          if (aa < rn.first) aa += 2 * CV_PI;
          if (aa >= rn.first - 0.05 && aa <= rn.second + 0.05) cand.at<uchar>(px[i].y, px[i].x) = 0;
        }
      }
  }
  const double t_arcs = secs();
  int n_clusters = 0, n_fail0 = 0, n_q_total = 0;
  size_t n_det = 0;
  // ---- line extraction from a candidate image, refined with the points indexed in G
  auto extract = [&](const cv::Mat& candImg, const std::vector<std::vector<int>>& G) {
  std::vector<cv::Vec4i> hl;
  cv::theRNG().state = 12345;
  cv::HoughLinesP(candImg, hl, 1, CV_PI / 360, 15, 0.5 / RES, 0.5 / RES);
  // detections -> (normal, rho, u0, u1) in metres
  std::vector<Seg> det;
  for (auto& l : hl) {
    cv::Point2d a(lx + (l[0] + 0.5) * RES, ly + (l[1] + 0.5) * RES), b(lx + (l[2] + 0.5) * RES, ly + (l[3] + 0.5) * RES);
    cv::Point2d d = b - a;
    const double L = std::hypot(d.x, d.y);
    if (L < 0.5) continue;
    d /= L;
    Seg s;
    s.n = {d.y, -d.x};  // convention: dir(n) = (-n.y, n.x) = d
    s.rho = s.n.dot(a);
    s.u0 = std::min(d.dot(a), d.dot(b)), s.u1 = std::max(d.dot(a), d.dot(b));
    det.push_back(s);
  }
  n_det += det.size();
  // ---- cluster overlapping detections (union-find): angle <= 4 deg, offset <= 10 cm, overlap or gap <= 0.3 m
  std::vector<int> par(det.size());
  std::iota(par.begin(), par.end(), 0);
  std::function<int(int)> fnd = [&](int i) { return par[i] == i ? i : par[i] = fnd(par[i]); };
  for (size_t i = 0; i < det.size(); ++i)
    for (size_t j = i + 1; j < det.size(); ++j) {
      const double c = std::fabs(det[i].n.dot(det[j].n));
      if (c < std::cos(4 * CV_PI / 180)) continue;
      cv::Point2d ni = det[i].n, di(-ni.y, ni.x);
      cv::Point2d pj0 = det[j].n * det[j].rho + cv::Point2d(-det[j].n.y, det[j].n.x) * det[j].u0;
      cv::Point2d pj1 = det[j].n * det[j].rho + cv::Point2d(-det[j].n.y, det[j].n.x) * det[j].u1;
      if (std::max(std::fabs(ni.dot(pj0) - det[i].rho), std::fabs(ni.dot(pj1) - det[i].rho)) > 0.10) continue;
      const double a0 = std::min(di.dot(pj0), di.dot(pj1)), a1 = std::max(di.dot(pj0), di.dot(pj1));
      if (a0 > det[i].u1 + 0.3 || a1 < det[i].u0 - 0.3) continue;
      par[fnd(int(i))] = fnd(int(j));
    }
  // ---- refine each cluster with the points
  std::vector<Seg> walls;
  std::vector<std::vector<int>> members(det.size());
  for (size_t i = 0; i < det.size(); ++i) members[fnd(int(i))].push_back(int(i));
  for (auto& mem : members) {
    if (mem.empty()) continue;
    ++n_clusters;
    // the cluster's line: the longest member; extent: union of members (+0.3 m)
    int best = mem[0];
    for (int m : mem) if (det[m].u1 - det[m].u0 > det[best].u1 - det[best].u0) best = m;
    cv::Point2d nrm = det[best].n, dir(-nrm.y, nrm.x);
    double rho = det[best].rho, u0 = 1e18, u1 = -1e18;
    for (int m : mem) {
      for (double u : {det[m].u0, det[m].u1}) {
        cv::Point2d p = det[m].n * det[m].rho + cv::Point2d(-det[m].n.y, det[m].n.x) * u;
        u0 = std::min(u0, dir.dot(p)), u1 = std::max(u1, dir.dot(p));
      }
    }
    for (int pass = 0; pass < 2; ++pass) {
      // band query through the grid cells along the segment
      std::vector<cv::Point2f> Q;
      std::vector<double> U;
      const double ext = 0.3, band = 0.10;
      cv::Point2d A = nrm * rho + dir * (u0 - ext), B = nrm * rho + dir * (u1 + ext);
      const int x0 = std::max(0, cx(std::min(A.x, B.x)) - 3), x1 = std::min(NX - 1, cx(std::max(A.x, B.x)) + 3);
      const int y0 = std::max(0, cy(std::min(A.y, B.y)) - 3), y1 = std::min(NY - 1, cy(std::max(A.y, B.y)) + 3);
      for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x)
          for (int k : G[size_t(y) * NX + x]) {
            const double r = nrm.dot(pts[k]) - rho, u = dir.dot(pts[k]);
            if (std::fabs(r) < band && u > u0 - ext && u < u1 + ext) Q.push_back(cv::Point2f(float(pts[k].x), float(pts[k].y))), U.push_back(u);
          }
      if (pass == 0) n_q_total += int(Q.size());
      if (Q.size() < 10) { if (pass == 0) ++n_fail0; u1 = u0 - 1; break; }
      cv::Vec4f fl;
      cv::fitLine(Q, fl, cv::DIST_HUBER, 0, 0.01, 0.01);
      dir = {fl[0], fl[1]};
      nrm = {dir.y, -dir.x};  // dir(nrm) = dir
      rho = nrm.dot(cv::Point2d(fl[2], fl[3]));
      std::vector<double> uu;
      for (auto& q : Q) uu.push_back(dir.dot(cv::Point2d(q)));
      std::sort(uu.begin(), uu.end());
      u0 = uu[size_t(0.01 * uu.size())], u1 = uu[size_t(0.99 * (uu.size() - 1))];
      if (pass == 1) {
        // split at gaps > 0.5 m (doors); each run a wall
        std::vector<double> res;
        size_t s0 = 0;
        for (size_t k = 1; k <= uu.size(); ++k) {
          if (k == uu.size() || uu[k] - uu[k - 1] > 0.5) {
            if (uu[k - 1] - uu[s0] >= 0.4 && k - s0 >= 10) {
              Seg w;
              w.n = nrm, w.rho = rho, w.u0 = uu[s0], w.u1 = uu[k - 1], w.support = int(k - s0);
              std::vector<double> rr;
              for (auto& q : Q) {
                const double u = dir.dot(cv::Point2d(q)), r = nrm.dot(cv::Point2d(q)) - rho;
                if (u >= w.u0 && u <= w.u1 && std::fabs(r) < 0.05) rr.push_back(r);
              }
              if (rr.size() > 5) {
                double ss = 0;
                for (double r : rr) ss += r * r;
                w.rms = std::sqrt(ss / rr.size());
                std::sort(rr.begin(), rr.end());
                w.thick = rr[size_t(0.95 * (rr.size() - 1))] - rr[size_t(0.05 * (rr.size() - 1))];
              }
              walls.push_back(w);
            }
            s0 = k;
          }
        }
      }
    }
  }
  // ---- final merge: refined walls on the same line (3 deg, 5 cm) that overlap or touch (gap <= 0.1 m) become one
  for (bool changed = true; changed;) {
    changed = false;
    std::sort(walls.begin(), walls.end(), [](const Seg& a, const Seg& b) { return a.u1 - a.u0 > b.u1 - b.u0; });
    for (size_t i = 0; i < walls.size() && !changed; ++i)
      for (size_t j = i + 1; j < walls.size(); ++j) {
        Seg &A = walls[i], &B = walls[j];
        if (std::fabs(A.n.dot(B.n)) < std::cos(3 * CV_PI / 180)) continue;
        cv::Point2d dA(-A.n.y, A.n.x), dB(-B.n.y, B.n.x);
        cv::Point2d b0 = B.n * B.rho + dB * B.u0, b1 = B.n * B.rho + dB * B.u1;
        if (std::max(std::fabs(A.n.dot(b0) - A.rho), std::fabs(A.n.dot(b1) - A.rho)) > 0.05) continue;
        const double v0 = std::min(dA.dot(b0), dA.dot(b1)), v1 = std::max(dA.dot(b0), dA.dot(b1));
        if (v0 > A.u1 + 0.1 || v1 < A.u0 - 0.1) continue;
        const double wa = A.support, wb = B.support;
        A.u0 = std::min(A.u0, v0), A.u1 = std::max(A.u1, v1);
        A.rms = (A.rms * wa + B.rms * wb) / std::max(wa + wb, 1.0), A.thick = std::max(A.thick, B.thick);
        A.support += B.support;
        walls.erase(walls.begin() + j);
        changed = true;
        break;
      }
  }
    return walls;
  };
  std::vector<Seg> walls;
  int n_chunks = 0;
  if (CHUNK <= 0) {
    walls = extract(cand, grid);
  } else {
    // stretches of CHUNK m of path; each stretch's walls from its own hits (its poses agree with each other)
    std::vector<double> path(n, 0.0);
    {
      double acc_len = 0;
      Pose prev = interp(tt, P, st[0]);
      for (int i = 0; i < n; ++i) {
        const Pose q = interp(tt, P, st[i]);
        acc_len += std::hypot(q.x - prev.x, q.y - prev.y), prev = q, path[i] = acc_len;
      }
    }
    std::vector<int> pch(pts.size());
    for (size_t k = 0; k < pts.size(); ++k) pch[k] = int(path[pscan[k]] / CHUNK);
    n_chunks = *std::max_element(pch.begin(), pch.end()) + 1;
    std::vector<Seg> all;
    for (int c = 0; c < n_chunks; ++c) {
      cv::Mat hc = cv::Mat::zeros(NY, NX, CV_32S);
      std::vector<std::vector<int>> Gc(size_t(NX) * NY);
      size_t npc = 0;
      for (size_t k = 0; k < pts.size(); ++k) {
        if (pch[k] != c) continue;
        ++npc;
        hc.at<int>(cy(pts[k].y), cx(pts[k].x))++;
        if (label[k] == 0) Gc[size_t(cy(pts[k].y)) * NX + cx(pts[k].x)].push_back(int(k));
      }
      if (npc < 500) continue;
      cv::Mat candC = (hc >= 2) & ~TRANS & ~ISL & nearF;
      for (Seg w : extract(candC, Gc)) { w.chunk = c; all.push_back(w); }
    }
    // association across stretches: same direction (4 deg), offset <= 15 cm, overlapping by >= 0.2 m
    std::vector<int> pa(all.size());
    std::iota(pa.begin(), pa.end(), 0);
    std::function<int(int)> fa = [&](int i) { return pa[i] == i ? i : pa[i] = fa(pa[i]); };
    for (size_t i = 0; i < all.size(); ++i)
      for (size_t j = i + 1; j < all.size(); ++j) {
        const Seg &A = all[i], &B = all[j];
        if (A.chunk == B.chunk || std::fabs(A.n.dot(B.n)) < std::cos(4 * CV_PI / 180)) continue;
        const cv::Point2d dA(-A.n.y, A.n.x), dB(-B.n.y, B.n.x), b0 = B.n * B.rho + dB * B.u0, b1 = B.n * B.rho + dB * B.u1;
        if (std::max(std::fabs(A.n.dot(b0) - A.rho), std::fabs(A.n.dot(b1) - A.rho)) > 0.15) continue;
        const double v0 = std::min(dA.dot(b0), dA.dot(b1)), v1 = std::max(dA.dot(b0), dA.dot(b1));
        if (std::min(A.u1, v1) - std::max(A.u0, v0) < 0.2) continue;
        pa[fa(int(i))] = fa(int(j));
      }
    std::vector<std::vector<int>> cl(all.size());
    for (size_t i = 0; i < all.size(); ++i) cl[fa(int(i))].push_back(int(i));
    for (auto& mem : cl) {
      if (mem.empty()) continue;
      // merged: the members' supporting points (each from its own stretch), one robust line, the union of extents
      std::vector<cv::Point2f> Q;
      std::set<int> chunks;
      int best = mem[0];
      for (int m : mem) { chunks.insert(all[m].chunk); if (all[m].u1 - all[m].u0 > all[best].u1 - all[best].u0) best = m; }
      for (int m : mem) {
        const Seg& w = all[m];
        const cv::Point2d d(-w.n.y, w.n.x), A = w.n * w.rho + d * w.u0, B = w.n * w.rho + d * w.u1;
        const int x0 = std::max(0, cx(std::min(A.x, B.x)) - 2), x1 = std::min(NX - 1, cx(std::max(A.x, B.x)) + 2);
        const int y0 = std::max(0, cy(std::min(A.y, B.y)) - 2), y1 = std::min(NY - 1, cy(std::max(A.y, B.y)) + 2);
        for (int y = y0; y <= y1; ++y)
          for (int x = x0; x <= x1; ++x)
            for (int k : grid[size_t(y) * NX + x]) {
              if (pch[k] != w.chunk) continue;
              const double u = d.dot(pts[k]);
              if (u >= w.u0 && u <= w.u1 && std::fabs(w.n.dot(pts[k]) - w.rho) < 0.05) Q.push_back(cv::Point2f(float(pts[k].x), float(pts[k].y)));
            }
      }
      Seg M = all[best];
      if (Q.size() >= 10) {
        cv::Vec4f fl;
        cv::fitLine(Q, fl, cv::DIST_HUBER, 0, 0.01, 0.01);
        cv::Point2d nd(fl[0], fl[1]);
        const cv::Point2d db(-M.n.y, M.n.x);
        if (nd.dot(db) < 0) nd = -nd;
        M.n = {nd.y, -nd.x}, M.rho = M.n.dot(cv::Point2d(fl[2], fl[3]));
        double u0 = 1e18, u1 = -1e18;
        for (int m : mem) {
          const Seg& w = all[m];
          const cv::Point2d d(-w.n.y, w.n.x);
          for (double u : {w.u0, w.u1}) { const double v = nd.dot(w.n * w.rho + d * u); u0 = std::min(u0, v), u1 = std::max(u1, v); }
        }
        M.u0 = u0, M.u1 = u1, M.support = int(Q.size());
      }
      M.wit = int(chunks.size()), M.chunk = -1;
      walls.push_back(M);
    }
  }
  const double t_hough = secs();
  auto freeAt = [&](cv::Point2d p) {
    const int ix = cx(p.x), iy = cy(p.y);
    return ix >= 0 && iy >= 0 && ix < NX && iy < NY && F.at<uchar>(iy, ix) != 0;
  };
  auto dirOf = [](const Seg& w) { return cv::Point2d(-w.n.y, w.n.x); };
  auto ptOf = [&](const Seg& w, double u) { return w.n * w.rho + dirOf(w) * u; };
  // ---- short pieces merged across a gap that is NOT free (an occlusion); a free gap is a door and stays open
  int n_gap_merged = 0;
  for (bool changed = true; changed;) {
    changed = false;
    std::sort(walls.begin(), walls.end(), [](const Seg& a, const Seg& b) { return a.u1 - a.u0 > b.u1 - b.u0; });
    for (size_t i = 0; i < walls.size() && !changed; ++i)
      for (size_t j = i + 1; j < walls.size(); ++j) {
        Seg &A = walls[i], &B = walls[j];
        if (std::fabs(A.n.dot(B.n)) < std::cos(3 * CV_PI / 180)) continue;
        const cv::Point2d dA = dirOf(A), b0 = ptOf(B, B.u0), b1 = ptOf(B, B.u1);
        if (std::max(std::fabs(A.n.dot(b0) - A.rho), std::fabs(A.n.dot(b1) - A.rho)) > 0.05) continue;
        const double v0 = std::min(dA.dot(b0), dA.dot(b1)), v1 = std::max(dA.dot(b0), dA.dot(b1));
        const double g0 = v0 > A.u1 ? A.u1 : v1, g1 = v0 > A.u1 ? v0 : A.u0;  // the gap between them
        const double gap = g1 - g0;
        if (gap <= 0 || gap > 1.0) continue;
        int nf = 0, ns = 0;
        for (double u = g0; u <= g1; u += RES, ++ns) nf += freeAt(ptOf(A, u));
        if (ns && double(nf) / ns > 0.3) continue;  // seen through: a door
        A.u0 = std::min(A.u0, v0), A.u1 = std::max(A.u1, v1), A.support += B.support;
        walls.erase(walls.begin() + j);
        changed = true, ++n_gap_merged;
        break;
      }
  }
  // ---- thick walls: two parallel faces 6-50 cm apart, overlapping, with no free space between them -> one wall at
  // the midline with that thickness (a wall seen from both sides)
  int n_thick = 0;
  for (bool changed = THICK; changed;) {  // off by default: the laser sees faces, and localization needs them
    changed = false;
    double best = 1e9;
    size_t bi = 0, bj = 0;
    for (size_t i = 0; i < walls.size(); ++i)
      for (size_t j = i + 1; j < walls.size(); ++j) {
        const Seg &A = walls[i], &B = walls[j];
        if (A.faces > 1 || B.faces > 1) continue;
        const double c = A.n.dot(B.n);
        if (std::fabs(c) < std::cos(3 * CV_PI / 180)) continue;
        const cv::Point2d dA = dirOf(A), b0 = ptOf(B, B.u0), b1 = ptOf(B, B.u1);
        const double off = 0.5 * ((A.n.dot(b0) - A.rho) + (A.n.dot(b1) - A.rho));
        if (std::fabs(off) < 0.06 || std::fabs(off) > 0.50) continue;
        const double v0 = std::min(dA.dot(b0), dA.dot(b1)), v1 = std::max(dA.dot(b0), dA.dot(b1));
        const double ov = std::min(A.u1, v1) - std::max(A.u0, v0);
        if (ov < 0.5 * std::min(A.u1 - A.u0, v1 - v0)) continue;
        int nf = 0, ns = 0;  // the midline must be solid (not seen through)
        for (double u = std::max(A.u0, v0); u <= std::min(A.u1, v1); u += RES, ++ns) nf += freeAt(ptOf(A, u) + A.n * (0.5 * off));
        if (!ns || double(nf) / ns > 0.1) continue;
        if (std::fabs(off) < best) best = std::fabs(off), bi = i, bj = j;
      }
    if (best < 1e9) {
      Seg &A = walls[bi], &B = walls[bj];
      const cv::Point2d dA = dirOf(A), b0 = ptOf(B, B.u0), b1 = ptOf(B, B.u1);
      const double off = 0.5 * ((A.n.dot(b0) - A.rho) + (A.n.dot(b1) - A.rho));
      A.rho += 0.5 * off;
      A.u0 = std::min({A.u0, dA.dot(b0), dA.dot(b1)}), A.u1 = std::max({A.u1, dA.dot(b0), dA.dot(b1)});
      A.thick = std::fabs(off) + 0.5 * (A.thick + B.thick), A.faces = 2, A.half = 0.5 * std::fabs(off), A.support += B.support;
      walls.erase(walls.begin() + bj);
      changed = true, ++n_thick;
    }
  }
  // ---- final refinement with the point cloud (after merging; before snapping): every wall and arc refitted to the
  // structure-candidate points near it (robust), extents from the points
  // a point near another, non-parallel wall's line (within its extent): a corner point, shared by two walls; left out of
  // each wall's refit so neither is biased by the other (as Sorensen et al. drop points at plane intersections)
  // a spatial index of the walls (1 m cells; each wall listed in the cells its box, grown by 0.4 m, covers), rebuilt
  // when the walls have moved: the corner test only looks at walls near the point
  const double WG = 1.0;
  const int WX = int(std::ceil(NX * RES / WG)) + 1, WY = int(std::ceil(NY * RES / WG)) + 1;
  std::vector<std::vector<int>> wgrid;
  auto buildWallGrid = [&]() {
    wgrid.assign(size_t(WX) * WY, {});
    for (size_t j = 0; j < walls.size(); ++j) {
      const cv::Point2d A = ptOf(walls[j], walls[j].u0), B = ptOf(walls[j], walls[j].u1);
      const int gx0 = std::max(0, int((std::min(A.x, B.x) - 0.4 - lx) / WG)), gx1 = std::min(WX - 1, int((std::max(A.x, B.x) + 0.4 - lx) / WG));
      const int gy0 = std::max(0, int((std::min(A.y, B.y) - 0.4 - ly) / WG)), gy1 = std::min(WY - 1, int((std::max(A.y, B.y) + 0.4 - ly) / WG));
      for (int gy = gy0; gy <= gy1; ++gy)
        for (int gx = gx0; gx <= gx1; ++gx) wgrid[size_t(gy) * WX + gx].push_back(int(j));
    }
  };
  auto cornerPt = [&](const cv::Point2d& p, size_t self) {
    if (!CORNER_EXCL) return false;
    const Seg& S = walls[self];
    const int gx = std::clamp(int((p.x - lx) / WG), 0, WX - 1), gy = std::clamp(int((p.y - ly) / WG), 0, WY - 1);
    for (int jj : wgrid[size_t(gy) * WX + gx]) {
      const size_t j = size_t(jj);
      if (j == self) continue;
      const Seg& O = walls[j];
      if (std::fabs(S.n.dot(O.n)) > std::cos(20 * CV_PI / 180)) continue;
      if (std::fabs(O.n.dot(p) - O.rho) > 0.10) continue;
      const double u = dirOf(O).dot(p);
      if (u > O.u0 - 0.3 && u < O.u1 + 0.3) return true;
    }
    return false;
  };
  buildWallGrid();
  for (size_t wi = 0; wi < walls.size(); ++wi) {
    Seg& w = walls[wi];
    std::vector<cv::Point2f> Q, Qall;  // Q: the fit (corner points left out); Qall: the extent (every point)
    const cv::Point2d d = dirOf(w), A = ptOf(w, w.u0 - 0.1), B = ptOf(w, w.u1 + 0.1);
    const int x0 = std::max(0, cx(std::min(A.x, B.x)) - 2), x1 = std::min(NX - 1, cx(std::max(A.x, B.x)) + 2);
    const int y0 = std::max(0, cy(std::min(A.y, B.y)) - 2), y1 = std::min(NY - 1, cy(std::max(A.y, B.y)) + 2);
    for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x)
        for (int k : grid[size_t(y) * NX + x]) {
          const double u = d.dot(pts[k]);
          if (u >= w.u0 - 0.1 && u <= w.u1 + 0.1 && std::fabs(w.n.dot(pts[k]) - w.rho) < 0.05) {
            Qall.push_back(cv::Point2f(float(pts[k].x), float(pts[k].y)));
            if (!cornerPt(pts[k], wi)) Q.push_back(Qall.back());
          }
        }
    if (Q.size() < 10) continue;
    cv::Vec4f fl;
    cv::fitLine(Q, fl, cv::DIST_HUBER, 0, 0.01, 0.01);
    cv::Point2d nd(fl[0], fl[1]);
    if (nd.dot(d) < 0) nd = -nd;
    w.n = {nd.y, -nd.x}, w.rho = w.n.dot(cv::Point2d(fl[2], fl[3]));
    std::vector<double> uu, rr;
    for (auto& q : Qall) uu.push_back(nd.dot(cv::Point2d(q)));
    for (auto& q : Q) rr.push_back(w.n.dot(cv::Point2d(q)) - w.rho);
    std::sort(uu.begin(), uu.end());
    w.u0 = uu[size_t(0.005 * (uu.size() - 1))], w.u1 = uu[size_t(0.995 * (uu.size() - 1))];
    double ss = 0;
    for (double r : rr) ss += r * r;
    w.rms = std::sqrt(ss / rr.size()), w.support = int(Q.size());
    std::sort(rr.begin(), rr.end());
    w.thick = rr[size_t(0.95 * (rr.size() - 1))] - rr[size_t(0.05 * (rr.size() - 1))];
  }
  for (Arc& a : arcs) {
    for (int pass = 0; pass < 2; ++pass) {
      std::vector<cv::Point2d> Q;
      std::vector<double> qa;
      const int x0 = std::max(0, cx(a.c.x - a.r) - 2), x1 = std::min(NX - 1, cx(a.c.x + a.r) + 2);
      const int y0 = std::max(0, cy(a.c.y - a.r) - 2), y1 = std::min(NY - 1, cy(a.c.y + a.r) + 2);
      for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x)
          for (int k : grid[size_t(y) * NX + x]) {
            if (std::fabs(std::hypot(pts[k].x - a.c.x, pts[k].y - a.c.y) - a.r) > 0.05) continue;
            const double an = std::atan2(pts[k].y - a.c.y, pts[k].x - a.c.x);
            for (auto& rn : a.runs) {
              double aa = an;
              if (aa < rn.first - 0.05) aa += 2 * CV_PI;
              if (aa >= rn.first - 0.05 && aa <= rn.second + 0.05) { Q.push_back(pts[k]), qa.push_back(aa); break; }
            }
          }
      if (Q.size() < 30) break;
      for (int g = 0; g < 6; ++g) {  // geometric fit, Huber
        cv::Matx33d H = cv::Matx33d::zeros();
        cv::Vec3d gv(0, 0, 0);
        for (auto& q : Q) {
          const double dx = q.x - a.c.x, dy = q.y - a.c.y, dd = std::hypot(dx, dy) + 1e-12, e = dd - a.r;
          const double wgt = std::fabs(e) < 0.02 ? 1.0 : 0.02 / std::fabs(e);
          const cv::Vec3d J(-dx / dd, -dy / dd, -1);
          H += wgt * J * J.t(), gv += wgt * e * J;
        }
        const cv::Vec3d st = -(H.inv(cv::DECOMP_SVD) * gv);
        a.c.x += st[0], a.c.y += st[1], a.r += st[2];
      }
      double ss = 0;
      for (auto& q : Q) { const double e = std::hypot(q.x - a.c.x, q.y - a.c.y) - a.r; ss += e * e; }
      a.rms = std::sqrt(ss / Q.size()), a.support = int(Q.size());
      if (pass == 1) {  // the runs' extents from the points
        for (auto& rn : a.runs) {
          double lo_ = 1e9, hi_ = -1e9;
          for (double an : qa) {
            double aa = an;
            if (aa < rn.first - 0.05) aa += 2 * CV_PI;
            if (aa >= rn.first - 0.05 && aa <= rn.second + 0.05) lo_ = std::min(lo_, aa), hi_ = std::max(hi_, aa);
          }
          if (lo_ < hi_) rn = {lo_, hi_};
        }
      }
    }
  }
  // ---- CAD constraints (applied only where a relation already nearly holds, like a CAD snap):
  //   parallel: directions within C_ANG share one exact direction (length-weighted clusters);
  //   perpendicular: clusters within C_ANG of 90 deg apart are made exactly perpendicular;
  //   collinear: walls on one direction with offsets within C_OFF share one infinite line (a "virtual line"), however far
  //   apart (a corridor wall split by doors); each wall's offset is refitted to its own points with the direction fixed;
  //   the gaps between a virtual line's walls are classified: door (seen through), occluded (never seen), blocked.
  std::vector<VLine> vlines;
  std::vector<double> dir_theta;
  int n_parallel = 0, n_perp = 0;
  auto wallPoints = [&](size_t wi, double band) {
    const Seg& w = walls[wi];
    std::vector<cv::Point2d> Q;
    const cv::Point2d d = dirOf(w), A = ptOf(w, w.u0), B = ptOf(w, w.u1);
    const int x0 = std::max(0, cx(std::min(A.x, B.x)) - 2), x1 = std::min(NX - 1, cx(std::max(A.x, B.x)) + 2);
    const int y0 = std::max(0, cy(std::min(A.y, B.y)) - 2), y1 = std::min(NY - 1, cy(std::max(A.y, B.y)) + 2);
    for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x)
        for (int k : grid[size_t(y) * NX + x]) {
          const double u = d.dot(pts[k]);
          if (u >= w.u0 && u <= w.u1 && std::fabs(w.n.dot(pts[k]) - w.rho) < band && !cornerPt(pts[k], wi)) Q.push_back(pts[k]);
        }
    return Q;
  };
  if (CONSTRAIN && !walls.empty()) {
    const double tol = C_ANG * CV_PI / 180;
    // 1. direction clusters (angles mod pi, length-weighted), greedy from the longest wall
    std::vector<size_t> order(walls.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return walls[a].u1 - walls[a].u0 > walls[b].u1 - walls[b].u0; });
    auto ang = [&](const Seg& w) { double t = std::atan2(dirOf(w).y, dirOf(w).x); t = std::fmod(t + CV_PI, CV_PI); return t; };
    auto adiff = [](double a, double b) { double d = std::fmod(std::fabs(a - b), CV_PI); return std::min(d, CV_PI - d); };
    for (size_t o : order) {
      Seg& w = walls[o];
      const double t = ang(w);
      int best = -1;
      for (size_t k = 0; k < dir_theta.size(); ++k) if (adiff(t, dir_theta[k]) <= tol) { best = int(k); break; }
      if (best < 0) best = int(dir_theta.size()), dir_theta.push_back(t);
      w.dir_id = best;
    }
    // weighted circular mean per cluster (angles doubled: mod pi)
    std::vector<double> sx(dir_theta.size(), 0), sy(dir_theta.size(), 0);
    for (const Seg& w : walls) { const double t = ang(w), L = w.u1 - w.u0; sx[w.dir_id] += L * std::cos(2 * t), sy[w.dir_id] += L * std::sin(2 * t); }
    for (size_t k = 0; k < dir_theta.size(); ++k) dir_theta[k] = std::fmod(0.5 * std::atan2(sy[k], sx[k]) + CV_PI, CV_PI);
    // 2. perpendicular pairs: the weaker cluster set exactly 90 deg from the stronger
    std::vector<double> wsum(dir_theta.size(), 0);
    for (const Seg& w : walls) wsum[w.dir_id] += w.u1 - w.u0;
    std::vector<size_t> dorder(dir_theta.size());
    std::iota(dorder.begin(), dorder.end(), 0);
    std::sort(dorder.begin(), dorder.end(), [&](size_t a, size_t b) { return wsum[a] > wsum[b]; });
    std::vector<char> fixedd(dir_theta.size(), 0);
    for (size_t i = 0; i < dorder.size(); ++i) {
      const size_t a = dorder[i];
      for (size_t j = i + 1; j < dorder.size(); ++j) {
        const size_t b = dorder[j];
        if (fixedd[b]) continue;
        if (std::fabs(adiff(dir_theta[a], dir_theta[b]) - CV_PI / 2) <= tol) {
          dir_theta[b] = std::fmod(dir_theta[a] + CV_PI / 2, CV_PI), fixedd[b] = 1, ++n_perp;
        }
      }
      fixedd[a] = 1;
    }
    // 3. each wall onto its cluster's direction; offset refitted to its points (direction fixed)
    const std::vector<Seg> orig = walls;  // the refined lines before the parallel snap (for d_mu)
    buildWallGrid();  // the walls moved in the final refinement
    for (size_t wi = 0; wi < walls.size(); ++wi) {
      Seg& w = walls[wi];
      const std::vector<cv::Point2d> Q = wallPoints(wi, 0.05);
      const double t = dir_theta[w.dir_id];
      cv::Point2d d(std::cos(t), std::sin(t));
      if (d.dot(dirOf(w)) < 0) d = -d;
      const cv::Point2d A = ptOf(w, w.u0), B = ptOf(w, w.u1);
      const cv::Point2d nn(d.y, -d.x);
      double rho = 0;
      if (Q.size() >= 5) { for (auto& q : Q) rho += nn.dot(q); rho /= Q.size(); }
      else rho = nn.dot(0.5 * (A + B));
      w.n = nn, w.rho = rho, w.u0 = std::min(d.dot(A), d.dot(B)), w.u1 = std::max(d.dot(A), d.dot(B));
      w.support = std::max(w.support, int(Q.size()));
      if (adiff(ang(w), t) < 1e-9) ++n_parallel;
    }
    // 4. collinear groups per direction: offsets within C_OFF (single linkage on the sorted offsets)
    for (size_t k = 0; k < dir_theta.size(); ++k) {
      std::vector<int> ids;
      for (size_t i = 0; i < walls.size(); ++i) if (walls[i].dir_id == int(k)) ids.push_back(int(i));
      // a common orientation for the offsets
      const cv::Point2d nk(std::sin(dir_theta[k]), -std::cos(dir_theta[k]));
      auto off = [&](int i) { return walls[i].n.dot(nk) > 0 ? walls[i].rho : -walls[i].rho; };
      std::sort(ids.begin(), ids.end(), [&](int a, int b) { return off(a) < off(b); });
      std::vector<std::vector<int>> groups;
      if (!DMU) {  // offsets within C_OFF, single linkage on the sorted offsets
        for (size_t s0 = 0; s0 < ids.size();) {
          size_t e = s0 + 1;
          while (e < ids.size() && off(ids[e]) - off(ids[e - 1]) <= C_OFF) ++e;
          groups.push_back(std::vector<int>(ids.begin() + s0, ids.begin() + e));
          s0 = e;
        }
      } else {
        // Pottmann's d_mu: the RMS distance between the two ORIGINAL lines over the walls' combined extent (an angle
        // difference counts more on long walls), within C_OFF; single linkage
        std::vector<int> pr(ids.size());
        std::iota(pr.begin(), pr.end(), 0);
        std::function<int(int)> fr = [&](int i) { return pr[i] == i ? i : pr[i] = fr(pr[i]); };
        const cv::Point2d dk0(-nk.y, nk.x);
        for (size_t i = 0; i < ids.size(); ++i)
          for (size_t j = i + 1; j < ids.size(); ++j) {
            if (std::fabs(off(ids[j]) - off(ids[i])) > 3 * C_OFF) continue;  // cheap reject (snapped offsets)
            const Seg &A = orig[ids[i]], &B = orig[ids[j]];
            double lo_ = 1e18, hi_ = -1e18;
            for (const Seg* S : {&A, &B})
              for (double u : {S->u0, S->u1}) { const double v = dk0.dot(S->n * S->rho + cv::Point2d(-S->n.y, S->n.x) * u); lo_ = std::min(lo_, v), hi_ = std::max(hi_, v); }
            double ss = 0;
            const int NS = 21;
            for (int q = 0; q < NS; ++q) {  // distance of B's line to A's line, sampled along the combined extent
              const double v = lo_ + (hi_ - lo_) * q / (NS - 1);
              const cv::Point2d pa = nk * (A.n.dot(nk) > 0 ? A.rho : -A.rho) + dk0 * v;  // a point near A's line
              const double da = A.n.dot(pa) - A.rho;  // ~0 (A's line through pa, small-angle)
              const double db = B.n.dot(pa - A.n * da) - B.rho;
              ss += db * db;
            }
            if (std::sqrt(ss / NS) <= C_OFF) pr[fr(int(i))] = fr(int(j));
          }
        std::map<int, std::vector<int>> gm;
        for (size_t i = 0; i < ids.size(); ++i) gm[fr(int(i))].push_back(ids[i]);
        for (auto& kv : gm) groups.push_back(kv.second);
      }
      for (const auto& grp : groups) {
        if (grp.size() >= 2) {
          double num = 0, den = 0;
          for (int g : grp) { const double wgt = std::max(1, walls[g].support); num += wgt * off(g), den += wgt; }
          const double rho_k = num / den;
          VLine vl;
          vl.theta = dir_theta[k], vl.rho = rho_k;
          for (int g : grp) {
            Seg& w = walls[g];
            const double sgn = w.n.dot(nk) > 0 ? 1.0 : -1.0;
            const cv::Point2d d = dirOf(w), A = ptOf(w, w.u0), B = ptOf(w, w.u1);
            w.rho = sgn * rho_k;
            w.u0 = std::min(d.dot(A), d.dot(B)), w.u1 = std::max(d.dot(A), d.dot(B));
            w.vline = int(vlines.size()), vl.walls.push_back(g);
          }
          // gaps along the virtual line, in the line's own coordinate
          const cv::Point2d dk(-nk.y, nk.x);
          std::vector<std::pair<double, double>> iv;
          for (int i : vl.walls) {
            const Seg& w = walls[i];
            const double a0 = dk.dot(ptOf(w, w.u0)), a1 = dk.dot(ptOf(w, w.u1));
            iv.push_back({std::min(a0, a1), std::max(a0, a1)});
          }
          std::sort(iv.begin(), iv.end());
          double reach = iv[0].second;
          for (size_t i = 1; i < iv.size(); ++i) {
            if (iv[i].first > reach + 0.05) {
              int nf = 0, nh = 0, ns = 0;
              for (double u = reach; u <= iv[i].first; u += RES, ++ns) {
                const cv::Point2d q = nk * rho_k + dk * u;
                const int ix = cx(q.x), iy = cy(q.y);
                if (ix < 0 || iy < 0 || ix >= NX || iy >= NY) continue;
                nf += F.at<uchar>(iy, ix) != 0, nh += HIT.at<uchar>(iy, ix) != 0;
              }
              const double glen = iv[i].first - reach;
              const int type = ns && nf > 0.5 * ns ? (glen <= 2.5 ? 0 : 3) : (ns && nh > 0.3 * ns ? 2 : 1);
              vl.gaps.push_back({reach, iv[i].first, type});
            }
            reach = std::max(reach, iv[i].second);
          }
          vlines.push_back(vl);
        }
      }
    }
  }
  // ---- endpoint snapping: an end within 0.35 m of another wall's line (at > 20 deg), near that wall's extent, moves to
  // the intersection (L corners, T junctions)
  int n_snap = 0;
  for (size_t i = 0; i < walls.size(); ++i)
    for (int end = 0; end < 2; ++end) {
      Seg& A = walls[i];
      const cv::Point2d e = ptOf(A, end ? A.u1 : A.u0), dA = dirOf(A);
      double bestd = 0.35, bestu = 0;
      bool found = false;
      for (size_t j = 0; j < walls.size(); ++j) {
        if (j == i) continue;
        const Seg& B = walls[j];
        const double cs = std::fabs(A.n.dot(B.n));
        if (cs > std::cos(20 * CV_PI / 180)) continue;  // nearly parallel: no corner
        // intersection of A's line with B's line: along A, u such that B.n . (A.n rho_A + dA u) = rho_B
        const double den = B.n.dot(dA);
        if (std::fabs(den) < 1e-9) continue;
        const double u = (B.rho - B.n.dot(A.n * A.rho)) / den;
        const cv::Point2d X = ptOf(A, u);
        const double d = std::hypot(X.x - e.x, X.y - e.y);
        const double ub = dirOf(B).dot(X);
        if (d < bestd && ub > B.u0 - 0.35 && ub < B.u1 + 0.35) bestd = d, bestu = u, found = true;
      }
      if (found) {
        if (end) A.u1 = std::max(bestu, A.u0 + 0.05); else A.u0 = std::min(bestu, A.u1 - 0.05);
        ++n_snap;
      }
    }
  const double t_fit = secs();
  if (std::getenv("CAD_CV_DEBUG")) std::fprintf(stderr, "clusters %d, failed (< 10 points) %d, points in bands %d, walls %zu\n", n_clusters, n_fail0, n_q_total, walls.size());
  // ---- structure labels: within 5 cm of a wall
  size_t nstruct = 0;
  for (auto& w : walls) {
    cv::Point2d dir(-w.n.y, w.n.x), A = w.n * w.rho + dir * w.u0, B = w.n * w.rho + dir * w.u1;
    const int x0 = std::max(0, cx(std::min(A.x, B.x)) - 2), x1 = std::min(NX - 1, cx(std::max(A.x, B.x)) + 2);
    const int y0 = std::max(0, cy(std::min(A.y, B.y)) - 2), y1 = std::min(NY - 1, cy(std::max(A.y, B.y)) + 2);
    for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x)
        for (int k : grid[size_t(y) * NX + x]) {
          const double u = dir.dot(pts[k]);
          if (label[k] == 0 && u >= w.u0 - 0.05 && u <= w.u1 + 0.05 && std::fabs(w.n.dot(pts[k]) - w.rho) < 0.05) label[k] = 1;
        }
  }
  for (const Arc& a : arcs) {
    const int x0 = std::max(0, cx(a.c.x - a.r) - 2), x1 = std::min(NX - 1, cx(a.c.x + a.r) + 2);
    const int y0 = std::max(0, cy(a.c.y - a.r) - 2), y1 = std::min(NY - 1, cy(a.c.y + a.r) + 2);
    for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x)
        for (int k : grid[size_t(y) * NX + x]) {
          if (label[k] != 0 || std::fabs(std::hypot(pts[k].x - a.c.x, pts[k].y - a.c.y) - a.r) > 0.05) continue;
          double an = std::atan2(pts[k].y - a.c.y, pts[k].x - a.c.x);
          for (auto& rn : a.runs) { double aa = an; if (aa < rn.first) aa += 2 * CV_PI; if (aa >= rn.first && aa <= rn.second) label[k] = 1; }
        }
  }
  size_t cnt[4] = {0, 0, 0, 0};
  for (auto l : label) cnt[l]++;
  nstruct = cnt[1];
  // ---- outputs
  const std::string out = argv[3];
  {
    std::ofstream f(out + ".json");
    f << "{\"walls\": [";
    double total = 0;
    for (size_t i = 0; i < walls.size(); ++i) {
      auto& w = walls[i];
      cv::Point2d dir(-w.n.y, w.n.x), A = w.n * w.rho + dir * w.u0, B = w.n * w.rho + dir * w.u1;
      total += w.u1 - w.u0;
      char b[600];
      std::snprintf(b, sizeof b, "%s{\"p0\": [%.4f, %.4f], \"p1\": [%.4f, %.4f], \"len\": %.4f, \"angle\": %.6f, \"rms\": %.4f, \"thickness\": %.4f, \"support\": %d, \"faces\": %d, \"face_offset\": %.4f, \"normal\": [%.6f, %.6f], \"witnesses\": %d, \"direction\": %d, \"vline\": %d}",
                    i ? ", " : "", A.x, A.y, B.x, B.y, w.u1 - w.u0, std::atan2(dir.y, dir.x), w.rms, w.thick, w.support, w.faces,
                    w.half, w.n.x, w.n.y, w.wit, w.dir_id, w.vline);
      f << b;
    }
    f << "], \"arcs\": [";
    int na = 0;
    for (const Arc& a : arcs)
      for (auto& rn : a.runs) {
        char ab[300];
        std::snprintf(ab, sizeof ab, "%s{\"c\": [%.4f, %.4f], \"r\": %.4f, \"a0\": %.3f, \"a1\": %.3f, \"len\": %.4f, \"rms\": %.4f, \"thickness\": %.4f, \"support\": %d}",
                      na++ ? ", " : "", a.c.x, a.c.y, a.r, rn.first * 180 / CV_PI, rn.second * 180 / CV_PI, (rn.second - rn.first) * a.r, a.rms, 4 * a.rms, a.support);
        f << ab;
      }
    f << "], \"directions_deg\": [";
    for (size_t k = 0; k < dir_theta.size(); ++k) f << (k ? ", " : "") << dir_theta[k] * 180 / CV_PI;
    f << "], \"perpendicular_pairs\": " << n_perp << ", \"virtual_lines\": [";
    int nd = 0, no = 0, nb = 0, nop = 0;
    for (size_t v = 0; v < vlines.size(); ++v) {
      f << (v ? ", " : "") << "{\"theta_deg\": " << vlines[v].theta * 180 / CV_PI << ", \"rho\": " << vlines[v].rho << ", \"walls\": [";
      for (size_t i = 0; i < vlines[v].walls.size(); ++i) f << (i ? ", " : "") << vlines[v].walls[i];
      f << "], \"gaps\": [";
      for (size_t g = 0; g < vlines[v].gaps.size(); ++g) {
        const Gap& G = vlines[v].gaps[g];
        static const char* GT[4] = {"door", "occluded", "blocked", "opening"};
        f << (g ? ", " : "") << "{\"u0\": " << G.u0 << ", \"u1\": " << G.u1 << ", \"type\": \"" << GT[G.type] << "\"}";
        (G.type == 0 ? nd : G.type == 1 ? no : G.type == 2 ? nb : nop)++;
      }
      f << "]}";
    }
    f << "], \"gaps\": {\"door\": " << nd << ", \"opening\": " << nop << ", \"occluded\": " << no << ", \"blocked\": " << nb << "}";
    f << ", \"chunks\": " << n_chunks << ", \"circles\": " << arcs.size() << ", \"gap_merged\": " << n_gap_merged << ", \"thick_walls\": " << n_thick << ", \"snapped_ends\": " << n_snap << ", \"t_arcs_s\": " << t_arcs;
    char b[600];
    std::snprintf(b, sizeof b, ", \"n_walls\": %zu, \"length_m\": %.2f, \"hough_detections\": %zu, \"points\": %zu, "
                  "\"labels\": {\"other\": %zu, \"structure\": %zu, \"clutter\": %zu, \"transient\": %zu}, \"islands\": %d, "
                  "\"grid\": [%d, %d], \"res\": %.3f, \"t_images_s\": %.2f, \"t_hough_s\": %.2f, \"t_total_s\": %.2f}\n",
                  walls.size(), total, n_det, pts.size(), cnt[0], cnt[1], cnt[2], cnt[3],
                  n_islands, NX, NY, RES, t_img, t_hough - t_img, t_fit);
    f << b;
  }
  {
    std::ofstream f(out + ".labels", std::ios::binary);
    f.write(reinterpret_cast<const char*>(label.data()), label.size());
    std::ofstream g(out + ".pts", std::ios::binary);
    for (auto& p : pts) { float v[2] = {float(p.x), float(p.y)}; g.write(reinterpret_cast<const char*>(v), 8); }
  }
  if (png) {
    cv::Mat img(NY, NX, CV_8UC3, cv::Scalar(255, 255, 255));
    img.setTo(cv::Scalar(250, 232, 215), F);
    const cv::Scalar col[4] = {cv::Scalar(250, 165, 96), cv::Scalar(175, 163, 156), cv::Scalar(11, 158, 245), cv::Scalar(68, 68, 239)};
    for (size_t k = 0; k < pts.size(); ++k) img.at<cv::Vec3b>(cy(pts[k].y), cx(pts[k].x)) = cv::Vec3b(col[label[k]][0], col[label[k]][1], col[label[k]][2]);
    for (auto& w : walls) {
      cv::Point2d dir(-w.n.y, w.n.x), A = w.n * w.rho + dir * w.u0, B = w.n * w.rho + dir * w.u1;
      cv::line(img, {cx(A.x), cy(A.y)}, {cx(B.x), cy(B.y)}, cv::Scalar(237, 58, 124), 2);
    }
    for (const Arc& a : arcs)
      for (auto& rn : a.runs)
        cv::ellipse(img, cv::Point(cx(a.c.x), cy(a.c.y)), cv::Size(int(a.r / RES), int(a.r / RES)), 0, rn.first * 180 / CV_PI,
                    rn.second * 180 / CV_PI, cv::Scalar(74, 163, 22), 3);
    cv::flip(img, img, 0);
    cv::imwrite(out + ".png", img);
  }
  std::printf("{\"walls\": %zu, \"structure_pts\": %zu, \"clutter_pts\": %zu, \"transient_pts\": %zu, \"other_pts\": %zu, \"t_total_s\": %.2f}\n",
              walls.size(), nstruct, cnt[2], cnt[3], cnt[0], t_fit);
  return 0;
}
