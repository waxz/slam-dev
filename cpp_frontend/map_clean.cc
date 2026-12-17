// Map cleaning by free-space evidence, for maps used to localize.
//
//   map_clean <bench.bin from bench_prep.py --traj <est.tum> --all> <out_clean.bin> [--labels points.txt]
//             [--res 0.05] [--min-miss 3] [--ratio 4.0] [--margin 8]
//
// Every scan (placed at the trajectory's poses) casts its beams: the cells a beam passes through before its return
// are free-space evidence ("miss"), the cell of the return is a "hit". Counts are per scan (a scan counts once per
// cell). Points of the map scans (bench_prep --all: the even scans; test scans are left untouched so loc_eval can
// measure the effect on localization) are classified:
//   dynamic / ghost  its cell was seen through by >= min_miss scans and misses > ratio x hits: something that is
//                    not there in most views (moving objects, ghosts of pose errors, glass reflections)
//   isolated         its cell and the 8 around it were hit by a single scan (spikes, mixed pixels)
// Localizability guard (--graze 20): a beam crossing a cell within graze_deg of that cell's surface direction is not
// counted as a miss. Long walls seen at grazing angles are what localization needs most, and grazing beams are where
// a few cm of pose or range error fake a see-through.
// The last `margin` cells before each return are not counted as misses, so a beam that grazes a wall near its own
// return does not carve the wall (range noise and discretisation).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace {

struct Pose {
  double x, y, t;
};
struct Scan {
  Pose p;
  int test;
  std::vector<float> xy;
};

std::vector<Scan> load(const char* path) {
  std::vector<Scan> v;
  FILE* f = std::fopen(path, "rb");
  int32_t n = 0;
  if (!f || std::fread(&n, 4, 1, f) != 1) return v;
  for (int i = 0; i < n; ++i) {
    Scan s;
    double q[3];
    int32_t tm[2];
    if (std::fread(q, 8, 3, f) != 3 || std::fread(tm, 4, 2, f) != 2) break;
    s.p = {q[0], q[1], q[2]};
    s.test = tm[0];
    s.xy.resize(2 * (size_t)tm[1]);
    if (std::fread(s.xy.data(), 4, s.xy.size(), f) != s.xy.size()) break;
    v.push_back(std::move(s));
  }
  std::fclose(f);
  return v;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s in.bin out.bin [--labels f] [--res r] [--min-miss m] [--ratio k] [--margin c]\n", argv[0]);
    return 2;
  }
  double res = 0.05, ratio = 4.0;
  int min_miss = 3, margin = 8;
  double graze_deg = 20.0;  // default: localizability guard on
  std::string labels;
  for (int a = 3; a + 1 < argc; a += 2) {
    const std::string s = argv[a];
    if (s == "--res") res = std::atof(argv[a + 1]);
    else if (s == "--min-miss") min_miss = std::atoi(argv[a + 1]);
    else if (s == "--ratio") ratio = std::atof(argv[a + 1]);
    else if (s == "--margin") margin = std::atoi(argv[a + 1]);
    else if (s == "--labels") labels = argv[a + 1];
    else if (s == "--graze") graze_deg = std::atof(argv[a + 1]);
  }
  auto scans = load(argv[1]);
  // world points and bounds
  double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
  std::vector<std::vector<float>> W(scans.size());
  for (size_t i = 0; i < scans.size(); ++i) {
    const Pose& p = scans[i].p;
    const double c = std::cos(p.t), s = std::sin(p.t);
    W[i].resize(scans[i].xy.size());
    for (size_t k = 0; k < scans[i].xy.size(); k += 2) {
      const double X = p.x + c * scans[i].xy[k] - s * scans[i].xy[k + 1], Y = p.y + s * scans[i].xy[k] + c * scans[i].xy[k + 1];
      W[i][k] = (float)X, W[i][k + 1] = (float)Y;
      x0 = std::min(x0, X), y0 = std::min(y0, Y), x1 = std::max(x1, X), y1 = std::max(y1, Y);
    }
    x0 = std::min(x0, p.x), y0 = std::min(y0, p.y), x1 = std::max(x1, p.x), y1 = std::max(y1, p.y);
  }
  x0 -= 1, y0 -= 1, x1 += 1, y1 += 1;
  const int nx = (int)std::ceil((x1 - x0) / res) + 1, ny = (int)std::ceil((y1 - y0) / res) + 1;
  std::vector<uint32_t> hits((size_t)nx * ny, 0), miss((size_t)nx * ny, 0), last((size_t)nx * ny, UINT32_MAX),
      lastm((size_t)nx * ny, UINT32_MAX);
  auto cell = [&](double x, double y) { return (size_t)((int)((y - y0) / res)) * nx + (size_t)((int)((x - x0) / res)); };
  // pass 1: hits (once per scan and cell) and the points' local surface direction per cell (3x3 neighbourhood)
  std::vector<float> sxx((size_t)nx * ny, 0), sxy((size_t)nx * ny, 0), syy((size_t)nx * ny, 0), sx_((size_t)nx * ny, 0),
      sy_((size_t)nx * ny, 0), sn((size_t)nx * ny, 0);
  for (size_t i = 0; i < scans.size(); ++i)
    for (size_t k = 0; k < W[i].size(); k += 2) {
      const int ex = (int)((W[i][k] - x0) / res), ey = (int)((W[i][k + 1] - y0) / res);
      const size_t ce = (size_t)ey * nx + ex;
      if (last[ce] != (uint32_t)i) last[ce] = (uint32_t)i, hits[ce]++;
      const double X = W[i][k], Y = W[i][k + 1];
      sn[ce] += 1, sx_[ce] += X, sy_[ce] += Y, sxx[ce] += X * X, sxy[ce] += X * Y, syy[ce] += Y * Y;
    }
  // unit direction of the surface in each cell with enough points (0,0 = unknown)
  std::vector<float> dirx((size_t)nx * ny, 0), diry((size_t)nx * ny, 0);
  for (int cy = 1; cy + 1 < ny; ++cy)
    for (int cx = 1; cx + 1 < nx; ++cx) {
      double n = 0, ax = 0, ay = 0, axx = 0, axy = 0, ayy = 0;
      for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx) {
          const size_t c = (size_t)(cy + dy) * nx + (cx + dx);
          n += sn[c], ax += sx_[c], ay += sy_[c], axx += sxx[c], axy += sxy[c], ayy += syy[c];
        }
      if (n < 6) continue;
      const double mx = ax / n, my = ay / n, cxx = axx / n - mx * mx, cxy = axy / n - mx * my, cyy = ayy / n - my * my;
      const double tr = cxx + cyy, dsc = std::sqrt(std::max(0.25 * (cxx - cyy) * (cxx - cyy) + cxy * cxy, 0.0));
      const double l1 = 0.5 * tr + dsc, l0 = 0.5 * tr - dsc;
      if (l0 > 0.3 * l1) continue;  // not a line: no direction
      double vx = cxy, vy = l1 - cxx;
      if (std::hypot(vx, vy) < 1e-12) vx = l1 - cyy, vy = cxy;
      const double vn = std::hypot(vx, vy);
      if (vn < 1e-12) continue;
      dirx[(size_t)cy * nx + cx] = (float)(vx / vn), diry[(size_t)cy * nx + cx] = (float)(vy / vn);
    }
  const double min_sin = std::sin(graze_deg * M_PI / 180.0);
  size_t grazing_ignored = 0;
  // pass 2: misses, once per scan and cell; a beam within graze_deg of a cell's surface direction is no evidence
  // against that cell (grazing beams are where small pose / range errors fake a see-through)
  for (size_t i = 0; i < scans.size(); ++i) {
    const Pose& p = scans[i].p;
    const int ox = (int)((p.x - x0) / res), oy = (int)((p.y - y0) / res);
    for (size_t k = 0; k < W[i].size(); k += 2) {
      const int ex = (int)((W[i][k] - x0) / res), ey = (int)((W[i][k + 1] - y0) / res);
      const double bl = std::hypot(W[i][k] - p.x, W[i][k + 1] - p.y);
      const double bx = (W[i][k] - p.x) / std::max(bl, 1e-9), by = (W[i][k + 1] - p.y) / std::max(bl, 1e-9);
      // DDA / Bresenham from the sensor to the return, stopping `margin` cells before it
      int x = ox, y = oy;
      const int dx = std::abs(ex - ox), dy = -std::abs(ey - oy), sx = ox < ex ? 1 : -1, sy = oy < ey ? 1 : -1;
      int err = dx + dy;
      const int steps = std::max(dx, -dy) - margin;
      for (int st = 0; st < steps; ++st) {
        const size_t cc = (size_t)y * nx + x;
        const bool graze = graze_deg > 0 && (dirx[cc] != 0 || diry[cc] != 0) &&
                           std::fabs(bx * diry[cc] - by * dirx[cc]) < min_sin;
        if (graze) ++grazing_ignored;
        else if (lastm[cc] != (uint32_t)i) lastm[cc] = (uint32_t)i, miss[cc]++;
        const int e2 = 2 * err;
        if (e2 >= dy) err += dy, x += sx;
        if (e2 <= dx) err += dx, y += sy;
      }
    }
  }
  // classify the map scans' points
  size_t n_map = 0, n_dyn = 0, n_iso = 0;
  FILE* fl = labels.empty() ? nullptr : std::fopen(labels.c_str(), "w");
  for (size_t i = 0; i < scans.size(); ++i) {
    if (scans[i].test) continue;
    std::vector<float> keep;
    for (size_t k = 0; k < W[i].size(); k += 2) {
      ++n_map;
      const size_t c = cell(W[i][k], W[i][k + 1]);
      int label = 0;
      if (miss[c] >= (uint32_t)min_miss && miss[c] > ratio * hits[c]) label = 1;
      else {
        uint32_t nb = 0;
        const int cx = (int)(c % nx), cy = (int)(c / nx);
        for (int dy = -1; dy <= 1; ++dy)
          for (int dx = -1; dx <= 1; ++dx) {
            const int xx = cx + dx, yy = cy + dy;
            if (xx >= 0 && yy >= 0 && xx < nx && yy < ny) nb += hits[(size_t)yy * nx + xx];
          }
        if (nb <= 1) label = 2;
      }
      n_dyn += label == 1, n_iso += label == 2;
      if (fl) std::fprintf(fl, "%.3f %.3f %d\n", W[i][k], W[i][k + 1], label);
      if (label == 0) keep.push_back(scans[i].xy[k]), keep.push_back(scans[i].xy[k + 1]);
    }
    scans[i].xy.swap(keep);
  }
  if (fl) std::fclose(fl);
  FILE* fo = std::fopen(argv[2], "wb");
  const int32_t n = (int32_t)scans.size();
  std::fwrite(&n, 4, 1, fo);
  for (const Scan& s : scans) {
    const double q[3] = {s.p.x, s.p.y, s.p.t};
    const int32_t tm[2] = {s.test, (int32_t)(s.xy.size() / 2)};
    std::fwrite(q, 8, 3, fo);
    std::fwrite(tm, 4, 2, fo);
    std::fwrite(s.xy.data(), 4, s.xy.size(), fo);
  }
  std::fclose(fo);
  std::printf("{\"map_points\": %zu, \"dynamic_or_ghost_pct\": %.3f, \"isolated_pct\": %.3f, \"kept_pct\": %.3f}\n", n_map,
              100.0 * n_dyn / std::max<size_t>(n_map, 1), 100.0 * n_iso / std::max<size_t>(n_map, 1),
              100.0 * (n_map - n_dyn - n_iso) / std::max<size_t>(n_map, 1));
  return 0;
}
