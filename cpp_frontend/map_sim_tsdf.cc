// TSDF world for the simulator built from a map (map_sim.py --model tsdf). Same ray / output files as map_sim.cc.
//
//   map_sim_tsdf <world_rays.f32> <rays.bin> <out.bin> [--res 0.025] [--mu 0.10] [--rmax 30]
//                [--free path_xy.f32 radius] [--carve-stride 1]
//
// world_rays.f32: float32 (ox, oy, ex, ey) per map point: the sensor position it was seen from and the point. The
//                 TSDF is integrated from them (2-D, projective): cells within mu of a return get the signed distance
//                 along the beam (positive in front, weighted average); cells before that collect free-space counts.
//                 A cell with surface evidence is carved free only if free-space counts exceed --carve-ratio (4) x its
//                 surface weight (as map_clean.cc): spikes and mixed pixels are removed (without carving they leave
//                 zero crossings in free space), walls passed by grazing rays are not eroded (single-beam holes).
// --objects:      float32 (ox, oy, ex, ey) rays of added objects (map_sim.py --changes): integrated after the carving,
//                 their band overrides the old free space (an object that is new is there now)
// --free:         float32 (x, y) points of the robot's true path: cells within `radius` are forced free (the robot
//                 body swept them; a door seen closed at another time cannot be there now).
// rays.bin / out.bin: as map_sim.cc (per scan and beam the laser pose; out = range (inf = none), cos incidence).
// Rendering: from the laser, sphere tracing on the TSDF (step = max(value / 2, res / 2) where observed, mu / 2
// elsewhere; half the value because a projective TSDF overestimates the distance at grazing angles). Values are
// bilinear over the observed corners only. A hit is the first entry into an observed negative region supported by
// >= 2 integrations: the zero crossing (linear) after a positive sample, or the boundary when coming from unobserved
// space (a surface seen from one side only is still solid). The incidence from the TSDF gradient. Unobserved cells
// are free (the robot looks beyond the mapped area).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace {

std::vector<float> read_f32(const char* path) {
  std::vector<float> v;
  FILE* f = std::fopen(path, "rb");
  if (!f) return v;
  std::fseek(f, 0, SEEK_END);
  const long nb = std::ftell(f);
  std::fseek(f, 0, SEEK_SET);
  v.resize(nb / 4);
  if (std::fread(v.data(), 4, v.size(), f) != v.size()) v.clear();
  std::fclose(f);
  return v;
}

struct Tsdf {
  double x0, y0, res, mu;
  int nx, ny;
  std::vector<float> S, W;  // weighted sum of signed distance, weight (final, after finish())
  std::vector<float> C;     // free-space (carving) counts, kept apart from the surface band during integration
  size_t at(int ix, int iy) const { return (size_t)iy * nx + ix; }
  bool in(int ix, int iy) const { return ix >= 0 && iy >= 0 && ix < nx && iy < ny; }
  void add(double x, double y, float d) {
    const int ix = (int)std::floor((x - x0) / res), iy = (int)std::floor((y - y0) / res);
    if (!in(ix, iy)) return;
    S[at(ix, iy)] += d, W[at(ix, iy)] += 1.f;
  }
  // bilinear (cell centres) over the observed corners only (renormalised); ok = at least one corner observed.
  // wmax: the largest integration weight among them (support of the value)
  double value(double x, double y, bool& ok, float* wmax = nullptr) const {
    const double fx = (x - x0) / res - 0.5, fy = (y - y0) / res - 0.5;
    const int ix = (int)std::floor(fx), iy = (int)std::floor(fy);
    ok = false;
    if (ix < 0 || iy < 0 || ix + 1 >= nx || iy + 1 >= ny) return mu;
    const double u = fx - ix, v = fy - iy;
    const size_t c4[4] = {at(ix, iy), at(ix, iy) + 1, at(ix, iy) + nx, at(ix, iy) + nx + 1};
    const double w4[4] = {(1 - u) * (1 - v), u * (1 - v), (1 - u) * v, u * v};
    double num = 0, den = 0;
    float wm = 0;
    for (int k = 0; k < 4; ++k)
      if (W[c4[k]] > 0) num += w4[k] * S[c4[k]] / W[c4[k]], den += w4[k], wm = std::max(wm, W[c4[k]]);
    if (wmax) *wmax = wm;
    if (den < 1e-6) return mu;
    ok = true;
    return num / den;
  }
};

}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) {
    std::fprintf(stderr, "usage: %s world_rays.f32 rays.bin out.bin [--res r] [--mu m] [--rmax m] [--free f r]\n",
                 argv[0]);
    return 2;
  }
  double res = 0.025, mu = 0.10, rmax = 30.0, free_r = 0.0;
  int carve_stride = 1;
  double carve_ratio = 4.0;
  std::string free_path, objects;
  for (int a = 4; a < argc; ++a) {
    const std::string s = argv[a];
    if (s == "--res" && a + 1 < argc) res = std::atof(argv[++a]);
    else if (s == "--mu" && a + 1 < argc) mu = std::atof(argv[++a]);
    else if (s == "--rmax" && a + 1 < argc) rmax = std::atof(argv[++a]);
    else if (s == "--carve-stride" && a + 1 < argc) carve_stride = std::atoi(argv[++a]);
    else if (s == "--carve-ratio" && a + 1 < argc) carve_ratio = std::atof(argv[++a]);
    else if (s == "--free" && a + 2 < argc) free_path = argv[++a], free_r = std::atof(argv[++a]);
    else if (s == "--objects" && a + 1 < argc) objects = argv[++a];
  }
  const std::vector<float> R = read_f32(argv[1]);
  if (R.size() < 4) return 1;
  Tsdf T;
  T.res = res, T.mu = mu;
  double x1 = -1e18, y1 = -1e18;
  T.x0 = 1e18, T.y0 = 1e18;
  for (size_t i = 0; i < R.size(); i += 4)
    for (int k = 0; k < 2; ++k) {
      T.x0 = std::min(T.x0, (double)R[i + 2 * k]), T.y0 = std::min(T.y0, (double)R[i + 2 * k + 1]);
      x1 = std::max(x1, (double)R[i + 2 * k]), y1 = std::max(y1, (double)R[i + 2 * k + 1]);
    }
  T.x0 -= 2, T.y0 -= 2, x1 += 2, y1 += 2;
  T.nx = (int)std::ceil((x1 - T.x0) / res) + 1, T.ny = (int)std::ceil((y1 - T.y0) / res) + 1;
  T.S.assign((size_t)T.nx * T.ny, 0.f), T.W.assign(T.S.size(), 0.f), T.C.assign(T.S.size(), 0.f);
  // integration
  const double hs = 0.5 * res;
  size_t nray = 0;
  for (size_t i = 0; i < R.size(); i += 4, ++nray) {
    const double ox = R[i], oy = R[i + 1], ex = R[i + 2], ey = R[i + 3];
    const double rr = std::hypot(ex - ox, ey - oy);
    if (rr < 1e-3) continue;
    const double ux = (ex - ox) / rr, uy = (ey - oy) / rr;
    for (double t = -mu; t <= mu + 1e-9; t += hs) T.add(ex + ux * t, ey + uy * t, (float)(-t));
    if (carve_stride > 0 && nray % carve_stride == 0) {
      int lx = INT32_MIN, ly = INT32_MIN;
      for (double t = 0.05; t < rr - mu; t += hs) {  // free space, once per cell and ray
        const double x = ox + ux * t, y = oy + uy * t;
        const int ix = (int)std::floor((x - T.x0) / res), iy = (int)std::floor((y - T.y0) / res);
        if (ix == lx && iy == ly) continue;
        lx = ix, ly = iy;
        if (T.in(ix, iy)) T.C[T.at(ix, iy)] += 1.f;
      }
    }
  }
  // band and free space: a cell with surface evidence stays surface unless free-space evidence outnumbers it
  // `ratio` to 1 (map_clean's rule): grazing rays that pass a wall do not erode it, spikes and ghosts (little
  // support) are carved away. Cells with free-space evidence only are free (+mu).
  size_t carved_surface = 0;
  for (size_t c = 0; c < T.S.size(); ++c) {
    if (T.W[c] > 0 && T.C[c] > carve_ratio * T.W[c]) T.S[c] = 0, T.W[c] = 0, ++carved_surface;
    if (T.W[c] <= 0 && T.C[c] > 0) T.S[c] = (float)mu * T.C[c], T.W[c] = T.C[c];
  }
  // added objects (a changed world): their band overrides whatever was there (free space carved by the old rays)
  size_t object_cells = 0;
  if (!objects.empty()) {
    const std::vector<float> Ob = read_f32(objects.c_str());
    std::vector<float> So(T.S.size(), 0.f), Wo(T.S.size(), 0.f);
    for (size_t i = 0; i + 3 < Ob.size(); i += 4) {
      const double ox = Ob[i], oy = Ob[i + 1], ex = Ob[i + 2], ey = Ob[i + 3];
      const double rr = std::hypot(ex - ox, ey - oy);
      if (rr < 1e-3) continue;
      const double ux = (ex - ox) / rr, uy = (ey - oy) / rr;
      for (double t = -mu; t <= mu + 1e-9; t += hs) {
        const int ix = (int)std::floor((ex + ux * t - T.x0) / res), iy = (int)std::floor((ey + uy * t - T.y0) / res);
        if (T.in(ix, iy)) So[T.at(ix, iy)] += (float)(-t), Wo[T.at(ix, iy)] += 1.f;
      }
    }
    for (size_t c = 0; c < T.S.size(); ++c)
      if (Wo[c] > 0) T.S[c] = So[c] * 4.f, T.W[c] = Wo[c] * 4.f, ++object_cells;  // weight >= 2 for the renderer
  }
  // the robot's swept path is free
  size_t forced = 0;
  if (!free_path.empty()) {
    const std::vector<float> F = read_f32(free_path.c_str());
    const int rc = (int)std::ceil(free_r / res);
    for (size_t i = 0; i + 1 < F.size(); i += 2) {
      const int cx = (int)std::floor((F[i] - T.x0) / res), cy = (int)std::floor((F[i + 1] - T.y0) / res);
      for (int dy = -rc; dy <= rc; ++dy)
        for (int dx = -rc; dx <= rc; ++dx) {
          if (!T.in(cx + dx, cy + dy) || (dx * dx + dy * dy) * res * res > free_r * free_r) continue;
          const size_t c = T.at(cx + dx, cy + dy);
          if (T.W[c] > 0 && T.S[c] < 0.99f * T.W[c] * (float)mu) ++forced;  // not already free
          T.W[c] = std::max(T.W[c], 1.f), T.S[c] = T.W[c] * (float)mu;
        }
    }
  }
  // rays
  FILE* fr = std::fopen(argv[2], "rb");
  int32_t hdr[2];
  if (!fr || std::fread(hdr, 4, 2, fr) != 2) return 1;
  const int Sn = hdr[0], B = hdr[1];
  std::vector<double> ang(B);
  if (std::fread(ang.data(), 8, B, fr) != (size_t)B) return 1;
  std::vector<double> pose((size_t)Sn * B * 3);
  if (std::fread(pose.data(), 8, pose.size(), fr) != pose.size()) return 1;
  std::fclose(fr);
  std::vector<float> Rg((size_t)Sn * B, INFINITY), CI((size_t)Sn * B, 0);
#pragma omp parallel for schedule(dynamic, 16)
  for (int s = 0; s < Sn; ++s)
    for (int b = 0; b < B; ++b) {
      const double* p = &pose[((size_t)s * B + b) * 3];
      const double th = p[2] + ang[b], dx = std::cos(th), dy = std::sin(th);
      double t = 0.05, prev = 0, last_step = hs;
      bool prev_ok = false;
      while (t < rmax) {
        bool ok;
        float wsup = 0;
        const double v = T.value(p[0] + dx * t, p[1] + dy * t, ok, &wsup);
        // a hit: entering an observed negative region with support (>= 2 integrations). From an observed positive
        // sample: the zero crossing between the two; from unobserved space: the boundary (a wall seen from one side
        // only is still solid from the other side)
        if (ok && v <= 0 && wsup >= 2.f && (!prev_ok || prev > 0)) {
          const double t0 = t - last_step;
          const double tr = prev_ok ? t0 + (t - t0) * prev / (prev - v) : t0 + 0.5 * (t - t0);
          const double hx = p[0] + dx * tr, hy = p[1] + dy * tr;
          bool o1, o2, o3, o4;
          const double gx = T.value(hx + hs, hy, o1) - T.value(hx - hs, hy, o2);
          const double gy = T.value(hx, hy + hs, o3) - T.value(hx, hy - hs, o4);
          const double gn = std::hypot(gx, gy);
          Rg[(size_t)s * B + b] = (float)tr;
          CI[(size_t)s * B + b] = gn > 1e-9 ? (float)std::fabs((gx * dx + gy * dy) / gn) : 1.f;
          break;
        }
        prev = v, prev_ok = ok;
        // half the value: a projective TSDF overestimates the distance at grazing angles (no step through a wall)
        last_step = ok ? std::max(0.5 * std::min(v, mu), hs) : 0.5 * mu;
        t += last_step;
      }
    }
  FILE* fo = std::fopen(argv[3], "wb");
  std::fwrite(Rg.data(), 4, Rg.size(), fo);
  std::fwrite(CI.data(), 4, CI.size(), fo);
  std::fclose(fo);
  size_t hit = 0, obs = 0;
  for (float v : Rg) hit += std::isfinite(v);
  for (float w : T.W) obs += w > 0;
  std::printf("{\"model\": \"tsdf\", \"scans\": %d, \"beams\": %d, \"grid\": [%d, %d], \"res\": %.3f, \"mu\": %.3f, "
              "\"observed_cells\": %zu, \"world_rays\": %zu, \"surface_cells_carved\": %zu, \"object_cells\": %zu, "
              "\"path_cells_forced_free\": %zu, \"returns_pct\": %.2f}\n",
              Sn, B, T.nx, T.ny, res, mu, obs, nray, carved_surface, object_cells, forced, 100.0 * hit / Rg.size());
  return 0;
}
