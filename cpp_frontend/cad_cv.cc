// cad_cv: CAD walls from a SLAM run by computer vision, refined by the point cloud; every point labelled (none deleted).
//
//   cad_cv <scans.bin> <trajectory.tum> <out_prefix> [--res 0.05] [--rmax 15] [--png]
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
#include <string>
#include <vector>

namespace {
struct Pose { double x, y, t; };
struct Seg { cv::Point2d n; double rho, u0, u1, rms = 0, thick = 0; int support = 0; };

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
  bool png = false;
  for (int a = 4; a < argc; ++a) {
    std::string s = argv[a];
    if (s == "--res") RES = std::atof(argv[++a]);
    else if (s == "--rmax") RMAX = std::atof(argv[++a]);
    else if (s == "--free-margin") MARGIN = std::atof(argv[++a]);
    else if (s == "--island-area") ISL_AREA = std::atof(argv[++a]);
    else if (s == "--png") png = true;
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
  pts.reserve(size_t(n) * nb / 2), org.reserve(size_t(n) * nb / 2);
  for (int i = 0; i < n; ++i) {
    if (st[i] < tt.front() || st[i] > tt.back()) continue;
    for (int j = 0; j < nb; ++j) {
      double r = sc[size_t(i) * nb + j];
      if (!std::isfinite(r) || r < 0.1 || r > RMAX) continue;
      Pose q = interp(tt, P, st[i] + bt[j]);
      double a = q.t + ang[j];
      pts.push_back({q.x + r * std::cos(a), q.y + r * std::sin(a)});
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
  cv::Mat hit = cv::Mat::zeros(NY, NX, CV_32S), free = cv::Mat::zeros(NY, NX, CV_32S);
  for (auto& p : pts) hit.at<int>(cy(p.y), cx(p.x))++;
#pragma omp parallel
  {
    cv::Mat fl = cv::Mat::zeros(NY, NX, CV_32S);
#pragma omp for schedule(static)
    for (long k = 0; k < long(pts.size()); ++k) {
      const double dx = pts[k].x - org[k].x, dy = pts[k].y - org[k].y, L = std::hypot(dx, dy);
      const double end = L - MARGIN;
      int last = -1;
      for (double s = 0; s < end; s += 0.4 * RES) {
        const int ix = cx(org[k].x + dx * s / L), iy = cy(org[k].y + dy * s / L);
        if (ix < 0 || iy < 0 || ix >= NX || iy >= NY) break;
        const int id = iy * NX + ix;
        if (id != last) fl.at<int>(iy, ix)++, last = id;  // each cell once per beam
      }
    }
#pragma omp critical
    free += fl;
  }
  const double t_img = secs();
  cv::Mat HIT = hit >= 2;                               // 8U masks (255 / 0)
  cv::Mat TRANS = (free >= 5) & (free >= 3 * hit) & (hit > 0);
  cv::Mat F = (free >= 2) & ~HIT;
  // ---- islands: non-free components enclosed by free space, hit, two-dimensional, small
  cv::Mat nonfree = ~F, lab, stats, cents;
  int ncomp = cv::connectedComponentsWithStats(nonfree, lab, stats, cents, 8, CV_32S);
  std::vector<char> island(ncomp, 0);
  {
    std::vector<char> border(ncomp, 0);
    for (int x = 0; x < NX; ++x) border[lab.at<int>(0, x)] = border[lab.at<int>(NY - 1, x)] = 1;
    for (int y = 0; y < NY; ++y) border[lab.at<int>(y, 0)] = border[lab.at<int>(y, NX - 1)] = 1;
    std::vector<std::vector<cv::Point>> cells(ncomp);
    std::vector<int> hits(ncomp, 0);
    for (int y = 0; y < NY; ++y)
      for (int x = 0; x < NX; ++x) {
        const int c = lab.at<int>(y, x);
        if (c == 0 || border[c] || stats.at<int>(c, cv::CC_STAT_AREA) * RES * RES >= ISL_AREA) continue;
        cells[c].push_back({x, y});
        hits[c] += HIT.at<uchar>(y, x) != 0;
      }
    for (int c = 1; c < ncomp; ++c) {
      if (cells[c].size() < 4 || hits[c] < 10) continue;
      cv::RotatedRect rr = cv::minAreaRect(cells[c]);
      island[c] = (std::min(rr.size.width, rr.size.height) + 1) * RES > 0.20;
    }
  }
  cv::Mat ISL(NY, NX, CV_8U);
  for (int y = 0; y < NY; ++y)
    for (int x = 0; x < NX; ++x) ISL.at<uchar>(y, x) = island[lab.at<int>(y, x)] ? 255 : 0;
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
  std::vector<cv::Vec4i> hl;
  cv::theRNG().state = 12345;
  cv::HoughLinesP(cand, hl, 1, CV_PI / 360, 15, 0.5 / RES, 0.5 / RES);
  const double t_hough = secs();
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
  // usable points for fitting: not transient, not clutter; a grid index for band queries
  std::vector<int> usable;
  for (size_t k = 0; k < pts.size(); ++k)
    if (label[k] == 0) usable.push_back(int(k));
  std::vector<std::vector<int>> grid(size_t(NX) * NY);
  for (int k : usable) grid[size_t(cy(pts[k].y)) * NX + cx(pts[k].x)].push_back(k);
  // ---- refine each cluster with the points
  std::vector<Seg> walls;
  std::vector<std::vector<int>> members(det.size());
  for (size_t i = 0; i < det.size(); ++i) members[fnd(int(i))].push_back(int(i));
  int n_clusters = 0, n_fail0 = 0, n_q_total = 0;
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
          for (int k : grid[size_t(y) * NX + x]) {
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
      char b[400];
      std::snprintf(b, sizeof b, "%s{\"p0\": [%.4f, %.4f], \"p1\": [%.4f, %.4f], \"len\": %.4f, \"angle\": %.6f, \"rms\": %.4f, \"thickness\": %.4f, \"support\": %d}",
                    i ? ", " : "", A.x, A.y, B.x, B.y, w.u1 - w.u0, std::atan2(dir.y, dir.x), w.rms, w.thick, w.support);
      f << b;
    }
    char b[600];
    std::snprintf(b, sizeof b, "], \"n_walls\": %zu, \"length_m\": %.2f, \"hough_detections\": %zu, \"points\": %zu, "
                  "\"labels\": {\"other\": %zu, \"structure\": %zu, \"clutter\": %zu, \"transient\": %zu}, \"islands\": %d, "
                  "\"grid\": [%d, %d], \"res\": %.3f, \"t_images_s\": %.2f, \"t_hough_s\": %.2f, \"t_total_s\": %.2f}\n",
                  walls.size(), total, det.size(), pts.size(), cnt[0], cnt[1], cnt[2], cnt[3],
                  int(std::count(island.begin(), island.end(), 1)), NX, NY, RES, t_img, t_hough - t_img, t_fit);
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
    cv::flip(img, img, 0);
    cv::imwrite(out + ".png", img);
  }
  std::printf("{\"walls\": %zu, \"structure_pts\": %zu, \"clutter_pts\": %zu, \"transient_pts\": %zu, \"other_pts\": %zu, \"t_total_s\": %.2f}\n",
              walls.size(), nstruct, cnt[2], cnt[3], cnt[0], t_fit);
  return 0;
}
