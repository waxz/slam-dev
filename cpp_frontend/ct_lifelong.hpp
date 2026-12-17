// Lifelong map maintenance in localization mode (ct_frontend --loc-map <stored> --lifelong <updated.f32>).
//
// The stored map's points are kept per 5 cm cell next to the matcher's VoxelMap. While the robot localizes:
//   removal   every beam (stride 2) is traced from its sensor position to its return; a cell counts as seen through
//             only if the beam crosses its surface line inside the extent of its points (cells without a line: passes
//             within pass_tol of a point), so wall ends and corners next to free space are safe. Only crossings
//             before the last `margin` cells of the beam count as free-space evidence ("miss", once per scan). A cell with >= min_miss scans
//             of misses and misses > ratio x hits is gone: its points leave the matcher's map (VoxelMap::sub) and
//             the stored map. Localizability guard as map_clean: a beam within graze_deg of the cell's surface
//             direction is no evidence (grazing beams fake see-throughs on walls the localizer needs).
//   addition  a return in a cell with no map point within one cell is pending; once >= promote scans have hit it
//             (and only scans with a good registration count), its points join the matcher's map and the stored map.
// Same rules as map_clean.cc (offline), applied online and to both directions of change. Ground truth is not used.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <unordered_map>
#include <vector>

struct LifelongParams {
  double res = 0.05;
  int min_miss = 3, margin = 8, promote = 5, max_pts = 30, stride = 2;
  double ratio = 4.0, graze_deg = 20.0, max_range = 12.0;
  double unc_k = 2.0;  // map-uncertainty tolerance: k sigma (when per-point covariances are loaded)
  double pass_tol = 0.01;  // non-line cells: a miss needs the ray this close to one of the cell's points
};

class LifelongMap {
 public:
  struct Cell {
    std::vector<float> xy;
    int hits = 0, miss = 0, last_hit = -1, last_miss = -1;
    float dx = 0, dy = 0;  // surface direction (unit), 0 if unknown
    float mx = 0, my = 0, smin = 0, smax = 0;
    float cxx = 0, cxy = 0, cyy = 0;  // mean covariance of the cell's points (map uncertainty), 0 if none
    float miss_w = 0;                // uncertainty-weighted misses
    float dbg[6] = {0, 0, 0, 0, 0, 0};  // last miss: sensor x, y, crossing range, return range, sin(angle), line?  // line cells: a point on the line, extent of own points along it
    uint8_t state = 0;     // 0 none, 1 active (in the map), 2 pending, 3 removed
    bool stored = false;   // came from the stored map
  };

  explicit LifelongMap(const LifelongParams& p) : p_(p), min_sin_(std::sin(p.graze_deg * M_PI / 180.0)) {}

  static int64_t ck(int ix, int iy) {
    return static_cast<int64_t>((static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) | static_cast<uint32_t>(iy));
  }
  int ci(double v) const { return static_cast<int>(std::floor(v / p_.res)); }

  void load(float x, float y, const float* cov = nullptr) {
    Cell& c = cells_[ck(ci(x), ci(y))];
    c.state = 1, c.stored = true;
    c.xy.push_back(x), c.xy.push_back(y);
    if (cov) {  // running mean of the points' covariances
      const float m = (float)(c.xy.size() / 2);
      c.cxx += (cov[0] - c.cxx) / m, c.cxy += (cov[1] - c.cxy) / m, c.cyy += (cov[2] - c.cyy) / m;
    }
  }
  // surface direction per active cell from its 3x3 neighbourhood (after loading)
  void finish_load() {
    for (auto& kv : cells_) direction(kv.first, kv.second);
    for (auto& kv : cells_) n_stored_pts_ += kv.second.xy.size() / 2;
  }

  // one beam of scan i: sensor at (sx, sy), return at (ex, ey)
  void beam(int i, double sx, double sy, double ex, double ey, bool good) {
    const double rx = ex - sx, ry = ey - sy, rr = std::hypot(rx, ry);
    if (rr < 0.2 || rr > p_.max_range) return;
    const double ux = rx / rr, uy = ry / rr;
    // misses: cells crossed before the return (sampled at res / 2), minus the margin
    const int steps = static_cast<int>(rr / (0.5 * p_.res)) - 2 * p_.margin;
    int64_t lastk = 0;
    for (int s = 1; s < steps; ++s) {
      const double px = sx + ux * s * 0.5 * p_.res, py = sy + uy * s * 0.5 * p_.res;
      const int64_t k = ck(ci(px), ci(py));
      if (k == lastk) continue;
      lastk = k;
      auto f = cells_.find(k);
      if (f == cells_.end() || f->second.state != 1 || f->second.last_miss == i) continue;
      Cell& c = f->second;
      if ((c.dx != 0 || c.dy != 0) && std::fabs(ux * c.dy - uy * c.dx) < min_sin_) continue;  // grazing: no evidence
      // evidence only if the ray goes through the cell's content, not beside it (wall ends, door frames, corners and
      // thin objects share a cell with free space). Line cells: the ray must cross the surface line inside the extent
      // of the cell's points. Other cells: within pass_tol of one of the points (up to 16 sampled).
      // map uncertainty: sigma of the cell along the ray and across it; the evidence must clear k sigma
      const double s_al = std::sqrt(std::max(ux * ux * c.cxx + 2 * ux * uy * c.cxy + uy * uy * c.cyy, 0.0));
      const double s_ac = std::sqrt(std::max(uy * uy * c.cxx - 2 * ux * uy * c.cxy + ux * ux * c.cyy, 0.0));
      const double gap = std::max(p_.margin * p_.res, p_.unc_k * s_al);  // the beam may have hit this object, displaced
      double wgt = 1.0;
      bool through = false;
      if (c.dx != 0 || c.dy != 0) {
        const double den = ux * c.dy - uy * c.dx;  // sin of the crossing angle (not grazing here)
        const double wx = c.mx - sx, wy = c.my - sy;
        const double tr = (wx * c.dy - wy * c.dx) / den;   // along the ray
        const double sl = (wx * uy - wy * ux) / den;       // along the line, from (mx, my)
        const double shrink = p_.unc_k * s_ac * std::fabs(den);  // across-ray sigma, along the line
        through = tr > 0 && tr < rr - gap && sl > c.smin + shrink && sl < c.smax - shrink;
      } else {
        const size_t np = c.xy.size() / 2, st = std::max<size_t>(1, np / 16);
        for (size_t q = 0; q < np && !through; q += st) {
          const double qx = c.xy[2 * q] - sx, qy = c.xy[2 * q + 1] - sy, along = qx * ux + qy * uy;
          through = along > 0 && along < rr - gap && std::fabs(qx * uy - qy * ux) < p_.pass_tol;
        }
        if (s_ac > 0) wgt = std::min(1.0, p_.pass_tol / (p_.unc_k * s_ac));  // where the point really is: uncertain
      }
      if (!through) continue;
      c.last_miss = i, c.miss++, c.miss_w += (float)wgt;
      {
        const double tcx = (c.dx != 0 || c.dy != 0)
                               ? ((c.mx - sx) * c.dy - (c.my - sy) * c.dx) / (ux * c.dy - uy * c.dx)
                               : (c.xy[0] - sx) * ux + (c.xy[1] - sy) * uy;
        c.dbg[0] = (float)sx, c.dbg[1] = (float)sy, c.dbg[2] = (float)tcx, c.dbg[3] = (float)rr;
        c.dbg[4] = (float)std::fabs(ux * c.dy - uy * c.dx), c.dbg[5] = (c.dx != 0 || c.dy != 0);
      }
      touched_.push_back(k);
    }
    // the return
    const int ix = ci(ex), iy = ci(ey);
    const int64_t k = ck(ix, iy);
    Cell& c = cells_[k];
    if (c.last_hit != i) c.hits++, c.last_hit = i;
    if (c.state == 1 || c.state == 2) {
      if (c.state == 2 && good && (int)c.xy.size() < 2 * p_.max_pts) c.xy.push_back((float)ex), c.xy.push_back((float)ey);
      if (c.state == 2) touched_.push_back(k);
      return;
    }
    // unexplained return: pending if no active cell within one cell
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy) {
        auto f = cells_.find(ck(ix + dx, iy + dy));
        if (f != cells_.end() && f->second.state == 1) return;
      }
    if (!good) return;
    c.state = 2, c.hits = 1, c.miss = 0, c.miss_w = 0;
    c.xy.clear();
    c.xy.push_back((float)ex), c.xy.push_back((float)ey);
    touched_.push_back(k);
  }

  // end of scan: apply decisions to the matcher's map
  template <class Map>
  void end_scan(Map& M) {
    for (int64_t k : touched_) {
      auto f = cells_.find(k);
      if (f == cells_.end()) continue;
      Cell& c = f->second;
      if (c.state == 1 && c.miss_w >= p_.min_miss && c.miss_w > p_.ratio * c.hits) {
        for (size_t q = 0; q < c.xy.size(); q += 2) M.sub(c.xy[q], c.xy[q + 1]);
        c.state = 3;
        (c.stored ? n_removed_ : n_removed_new_)++;
        n_removed_pts_ += c.stored ? c.xy.size() / 2 : 0;
      } else if (c.state == 2 && c.hits >= p_.promote) {
        for (size_t q = 0; q < c.xy.size(); q += 2) M.add(c.xy[q], c.xy[q + 1]);
        c.state = 1, c.miss = 0, c.miss_w = 0;
        direction(k, c);
        n_added_++;
      }
    }
    touched_.clear();
  }

  // the updated map (active cells' points) and the change log (cell centres: R removed stored, A added)
  bool write(const char* path, const char* log) const {
    FILE* f = std::fopen(path, "wb");
    if (!f) return false;
    for (const auto& kv : cells_)
      if (kv.second.state == 1) std::fwrite(kv.second.xy.data(), 4, kv.second.xy.size(), f);
    std::fclose(f);
    FILE* g = log ? std::fopen(log, "w") : nullptr;
    if (g) {
      for (const auto& kv : cells_) {
        const Cell& c = kv.second;
        if (c.xy.empty()) continue;
        if (c.state == 3 && c.stored)
          std::fprintf(g, "R %.3f %.3f %zu %d %d %.3f %.3f %.3f %.3f %.3f %.0f\n", c.xy[0], c.xy[1], c.xy.size() / 2, c.miss,
                       c.hits, c.dbg[0], c.dbg[1], c.dbg[2], c.dbg[3], c.dbg[4], c.dbg[5]);
        if (c.state == 1 && !c.stored) std::fprintf(g, "A %.3f %.3f %zu\n", c.xy[0], c.xy[1], c.xy.size() / 2);
      }
      std::fclose(g);
    }
    return true;
  }
  void stats(FILE* f) const {
    std::fprintf(f, "\"ll_removed_cells\": %zu, \"ll_removed_pts_pct\": %.3f, \"ll_added_cells\": %zu, \"ll_removed_new\": %zu",
                 n_removed_, 100.0 * n_removed_pts_ / std::max<size_t>(n_stored_pts_, 1), n_added_, n_removed_new_);
  }

 private:
  void direction(int64_t, Cell& c) {
    if (c.xy.empty()) return;
    const int ix = ci(c.xy[0]), iy = ci(c.xy[1]);
    double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy) {
        auto f = cells_.find(ck(ix + dx, iy + dy));
        if (f == cells_.end() || f->second.state != 1) continue;
        const auto& v = f->second.xy;
        for (size_t q = 0; q < v.size(); q += 2)
          n += 1, sx += v[q], sy += v[q + 1], sxx += v[q] * v[q], sxy += v[q] * v[q + 1], syy += v[q + 1] * v[q + 1];
      }
    if (n < 4) return;
    const double mx = sx / n, my = sy / n, cxx = sxx / n - mx * mx, cxy = sxy / n - mx * my, cyy = syy / n - my * my;
    const double tr = cxx + cyy, ds = std::sqrt(std::max(0.25 * (cxx - cyy) * (cxx - cyy) + cxy * cxy, 0.0));
    const double l1 = 0.5 * tr + ds, l0 = 0.5 * tr - ds;
    if (l0 > 0.2 * l1) return;  // not a line: no direction, no guard
    double vx = cxy, vy = l1 - cxx;  // eigenvector of l1 = surface direction
    if (std::hypot(vx, vy) < 1e-12) vx = l1 - cyy, vy = cxy;
    const double vn = std::hypot(vx, vy);
    if (vn <= 1e-12) return;
    c.dx = (float)(vx / vn), c.dy = (float)(vy / vn);
    // the cell's own points: a point on the line (their mean) and their extent along it
    double ox = 0, oy = 0;
    const size_t np = c.xy.size() / 2;
    for (size_t q = 0; q < np; ++q) ox += c.xy[2 * q], oy += c.xy[2 * q + 1];
    c.mx = (float)(ox / np), c.my = (float)(oy / np);
    double lo = 1e9, hi = -1e9;
    for (size_t q = 0; q < np; ++q) {
      const double sv = (c.xy[2 * q] - c.mx) * c.dx + (c.xy[2 * q + 1] - c.my) * c.dy;
      lo = std::min(lo, sv), hi = std::max(hi, sv);
    }
    c.smin = (float)lo, c.smax = (float)hi;
  }

  LifelongParams p_;
  double min_sin_;
  std::unordered_map<int64_t, Cell> cells_;
  std::vector<int64_t> touched_;
  size_t n_stored_pts_ = 0, n_removed_ = 0, n_removed_pts_ = 0, n_added_ = 0, n_removed_new_ = 0;
};
