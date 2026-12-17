// Ray caster for a simulator built from a SLAM map (map_sim.py drives it).
//
//   map_sim <world.f32> <rays.bin> <out.bin> [--res 0.05] [--min-pts 2] [--rmax 30]
//
// world.f32: float32 (x, y) pairs, the map points (e.g. the cleaned map of a real recording), in the map frame.
// rays.bin:  int32 n_scans, int32 n_beams; float64 angles[n_beams]; then per scan and beam float64 (x, y, yaw) of
//            the laser at that beam's time (the replayed path, interpolated per beam).
// out.bin:   float32 range[n_scans * n_beams] (inf = no return), float32 cos_incidence[n_scans * n_beams].
//
// The world is a grid; an occupied cell (>= min_pts points) keeps the mean and the surface direction of the points in
// its 3x3 neighbourhood. A beam is traced cell by cell (DDA); at the first occupied cell it intersects that cell's
// surface line (sub-cell range, clamped to the cell so the world stays watertight); if the line is not usable (corner, blob, grazing) it returns the
// ray's closest approach to the cell mean. Returns are kept strictly inside the cell (a watertight world). The incidence cosine comes from the surface normal.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

int main(int argc, char** argv) {
  if (argc < 4) {
    std::fprintf(stderr, "usage: %s world.f32 rays.bin out.bin [--res r] [--min-pts n] [--rmax m]\n", argv[0]);
    return 2;
  }
  double res = 0.05, rmax = 30.0;
  int min_pts = 2;
  for (int a = 4; a + 1 < argc; a += 2) {
    const std::string s = argv[a];
    if (s == "--res") res = std::atof(argv[a + 1]);
    else if (s == "--min-pts") min_pts = std::atoi(argv[a + 1]);
    else if (s == "--rmax") rmax = std::atof(argv[a + 1]);
  }
  // world points
  FILE* fw = std::fopen(argv[1], "rb");
  if (!fw) return 1;
  std::fseek(fw, 0, SEEK_END);
  const long nb = std::ftell(fw);
  std::fseek(fw, 0, SEEK_SET);
  std::vector<float> P(nb / 4);
  if (std::fread(P.data(), 4, P.size(), fw) != P.size()) return 1;
  std::fclose(fw);
  double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
  for (size_t i = 0; i < P.size(); i += 2)
    x0 = std::min(x0, (double)P[i]), y0 = std::min(y0, (double)P[i + 1]), x1 = std::max(x1, (double)P[i]),
    y1 = std::max(y1, (double)P[i + 1]);
  x0 -= rmax, y0 -= rmax, x1 += rmax, y1 += rmax;  // the robot may look beyond the mapped area
  const int nx = (int)std::ceil((x1 - x0) / res) + 1, ny = (int)std::ceil((y1 - y0) / res) + 1;
  std::vector<float> n((size_t)nx * ny, 0), sx(n.size(), 0), sy(n.size(), 0), sxx(n.size(), 0), sxy(n.size(), 0),
      syy(n.size(), 0);
  for (size_t i = 0; i < P.size(); i += 2) {
    const size_t c = (size_t)((int)((P[i + 1] - y0) / res)) * nx + (size_t)((int)((P[i] - x0) / res));
    n[c] += 1, sx[c] += P[i], sy[c] += P[i + 1], sxx[c] += P[i] * P[i], sxy[c] += P[i] * P[i + 1], syy[c] += P[i + 1] * P[i + 1];
  }
  // per occupied cell: mean and normal from the 3x3 neighbourhood
  std::vector<float> mx(n.size(), 0), my(n.size(), 0), nxv(n.size(), 0), nyv(n.size(), 0);
  std::vector<uint8_t> occ(n.size(), 0), line(n.size(), 0);
  for (int cy = 1; cy + 1 < ny; ++cy)
    for (int cx = 1; cx + 1 < nx; ++cx) {
      const size_t c = (size_t)cy * nx + cx;
      if (n[c] < min_pts) continue;
      occ[c] = 1;
      double N = 0, ax = 0, ay = 0, axx = 0, axy = 0, ayy = 0;
      for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx) {
          const size_t q = (size_t)(cy + dy) * nx + (cx + dx);
          N += n[q], ax += sx[q], ay += sy[q], axx += sxx[q], axy += sxy[q], ayy += syy[q];
        }
      const double ux = ax / N, uy = ay / N, cxx = axx / N - ux * ux, cxy = axy / N - ux * uy, cyy = ayy / N - uy * uy;
      const double tr = cxx + cyy, dsc = std::sqrt(std::max(0.25 * (cxx - cyy) * (cxx - cyy) + cxy * cxy, 0.0));
      const double l1 = 0.5 * tr + dsc, l0 = 0.5 * tr - dsc;
      mx[c] = (float)(sx[c] / n[c]), my[c] = (float)(sy[c] / n[c]);
      if (l0 < 0.2 * l1 && l1 > 1e-6) {
        double vx = cxy, vy = l0 - cxx;  // eigenvector of l0 = normal
        if (std::hypot(vx, vy) < 1e-12) vx = l0 - cyy, vy = cxy;
        const double vn = std::hypot(vx, vy);
        if (vn > 1e-12) nxv[c] = (float)(vx / vn), nyv[c] = (float)(vy / vn), line[c] = 1;
      }
    }
  // rays
  FILE* fr = std::fopen(argv[2], "rb");
  int32_t hdr[2];
  if (!fr || std::fread(hdr, 4, 2, fr) != 2) return 1;
  const int S = hdr[0], B = hdr[1];
  std::vector<double> ang(B), pose(3 * (size_t)B);
  if (std::fread(ang.data(), 8, B, fr) != (size_t)B) return 1;
  std::vector<float> R((size_t)S * B, INFINITY), CI((size_t)S * B, 0);
  for (int s = 0; s < S; ++s) {
    if (std::fread(pose.data(), 8, pose.size(), fr) != pose.size()) return 1;
    for (int b = 0; b < B; ++b) {
      const double ox = pose[3 * b], oy = pose[3 * b + 1], th = pose[3 * b + 2] + ang[b];
      const double dx = std::cos(th), dy = std::sin(th);
      // DDA (Amanatides-Woo)
      int cx = (int)((ox - x0) / res), cy = (int)((oy - y0) / res);
      const int stx = dx > 0 ? 1 : -1, sty = dy > 0 ? 1 : -1;
      const double tdx = std::fabs(res / (dx == 0 ? 1e-12 : dx)), tdy = std::fabs(res / (dy == 0 ? 1e-12 : dy));
      double tmx = ((dx > 0 ? (cx + 1) * res : cx * res) + x0 - ox) / (dx == 0 ? 1e-12 : dx);
      double tmy = ((dy > 0 ? (cy + 1) * res : cy * res) + y0 - oy) / (dy == 0 ? 1e-12 : dy);
      double t_enter = 0;
      bool first = true;
      while (t_enter < rmax) {
        if (cx < 1 || cy < 1 || cx >= nx - 1 || cy >= ny - 1) break;
        const size_t c = (size_t)cy * nx + cx;
        if (occ[c] && !(first && t_enter < 0.1)) {
          const double t_exit = std::min(tmx, tmy);
          // every return lies strictly inside the occupied cell (eps from its borders): a hit outside it, or on its
          // border, would float in a free cell that other rays cross (surface points that can be seen through)
          const double eps = std::min(1e-3, 0.25 * (t_exit - t_enter));
          // default (no usable line: corner, blob): the closest approach of the ray to the cell's mean
          double t = std::clamp((mx[c] - ox) * dx + (my[c] - oy) * dy, t_enter + eps, t_exit - eps), ci = 1.0;
          if (line[c]) {
            const double nd = nxv[c] * dx + nyv[c] * dy;
            ci = std::fabs(nd);
            if (ci > 0.05) {
              const double tl = (nxv[c] * (mx[c] - ox) + nyv[c] * (my[c] - oy)) / nd;
              if (tl >= t_enter - res && tl <= t_exit + res) t = std::clamp(tl, t_enter + eps, t_exit - eps);
            }
          }
          R[(size_t)s * B + b] = (float)t;
          CI[(size_t)s * B + b] = (float)ci;
          break;
        }
        first = false;
        if (tmx < tmy) t_enter = tmx, tmx += tdx, cx += stx;
        else t_enter = tmy, tmy += tdy, cy += sty;
      }
    }
  }
  std::fclose(fr);
  FILE* fo = std::fopen(argv[3], "wb");
  std::fwrite(R.data(), 4, R.size(), fo);
  std::fwrite(CI.data(), 4, CI.size(), fo);
  std::fclose(fo);
  size_t hit = 0;
  for (float v : R) hit += std::isfinite(v);
  std::printf("{\"scans\": %d, \"beams\": %d, \"grid\": [%d, %d], \"occupied_cells\": %zu, \"returns_pct\": %.2f}\n", S, B,
              nx, ny, (size_t)std::count(occ.begin(), occ.end(), 1), 100.0 * hit / R.size());
  return 0;
}
