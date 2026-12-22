// Sequence file ("L3S1", written by tools/export_seq.py) and pose files (one
// row-major 4x4 per line).
#pragma once
#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "types.hpp"

namespace l3d {
inline std::vector<Frame> load_sequence(const std::string &path,
                                        int max_frames = 0) {
  std::ifstream f(path, std::ios::binary);
  if (!f)
    throw std::runtime_error("cannot open " + path);
  char magic[4];
  f.read(magic, 4);
  if (std::string(magic, 4) != "L3S1")
    throw std::runtime_error("not an L3S1 file: " + path);
  uint32_t n;
  f.read((char *)&n, 4);
  if (max_frames > 0 && (int)n > max_frames)
    n = max_frames;
  std::vector<Frame> out;
  for (uint32_t i = 0; i < n; ++i) {
    Frame fr;
    fr.index = (int)i;
    uint32_t np;
    uint8_t has_odom, has_g;
    f.read((char *)&fr.stamp, 8);
    f.read((char *)&np, 4);
    f.read((char *)&has_odom, 1);
    double o[16];
    f.read((char *)o, 128);
    f.read((char *)&has_g, 1);
    double g[2];
    f.read((char *)g, 16);
    if (has_odom)
      fr.odom = Eigen::Map<Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(o);
    if (has_g)
      fr.gravity = Eigen::Vector2d(g[0], g[1]);
    std::vector<float> pts(3 * (size_t)np), fc(np);
    f.read((char *)pts.data(), pts.size() * 4);
    f.read((char *)fc.data(), fc.size() * 4);
    if (!f)
      throw std::runtime_error("truncated sequence file");
    fr.points.resize(np);
    fr.frac.resize(np);
    for (uint32_t k = 0; k < np; ++k) {
      fr.points[k] = Vec3(pts[3 * k], pts[3 * k + 1], pts[3 * k + 2]);
      fr.frac[k] = fc[k];
    }
    out.push_back(std::move(fr));
  }
  return out;
}
// KITTI odometry velodyne directory: NNNNNN.bin, float32 x y z reflectance. The
// benchmark scans are already motion-compensated, so every point gets fraction
// 0 and there is no odometry.
inline std::vector<Frame> load_kitti(const std::string &dir, int stride = 1,
                                     int max_frames = 0, double rmax = 1000.0) {
  std::vector<Frame> out;
  for (int i = 0;; i += stride) {
    char name[32];
    std::snprintf(name, sizeof name, "/%06d.bin", i);
    std::ifstream f(dir + name, std::ios::binary);
    if (!f)
      break;
    f.seekg(0, std::ios::end);
    std::vector<float> a((size_t)f.tellg() / sizeof(float));
    f.seekg(0);
    f.read((char *)a.data(), a.size() * sizeof(float));
    Frame fr;
    fr.index = (int)out.size();
    fr.stamp = i * 0.1;
    const size_t n = a.size() / 4;
    for (size_t k = 0; k < n; ++k) {
      const Vec3 p(a[4 * k], a[4 * k + 1], a[4 * k + 2]);
      if (p.norm() < rmax) {
        fr.points.push_back(p);
        fr.frac.push_back(0.0);
      }
    }
    out.push_back(std::move(fr));
    if (max_frames > 0 && (int)out.size() >= max_frames)
      break;
  }
  if (out.empty())
    throw std::runtime_error("no KITTI scans in " + dir);
  return out;
}
inline std::vector<Mat4> load_poses(const std::string &path) {
  std::ifstream f(path);
  if (!f)
    throw std::runtime_error("cannot open " + path);
  std::vector<Mat4> out;
  std::string line;
  while (std::getline(f, line)) {
    std::istringstream ss(line);
    Mat4 T;
    bool ok = true;
    for (int r = 0; r < 4 && ok; ++r)
      for (int c = 0; c < 4 && ok; ++c)
        ok = (bool)(ss >> T(r, c));
    if (ok)
      out.push_back(T);
  }
  return out;
}
inline void save_poses(const std::string &path, const std::vector<Mat4> &P) {
  std::ofstream f(path);
  f.precision(12);
  for (auto &T : P) {
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c)
        f << T(r, c) << (r == 3 && c == 3 ? '\n' : ' ');
  }
}
} // namespace l3d
