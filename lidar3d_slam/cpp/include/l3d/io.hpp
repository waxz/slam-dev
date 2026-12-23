// Sequence file ("L3S1", written by tools/export_seq.py) and pose files (one
// row-major 4x4 per line).
#pragma once
#include <memory>
#include <iostream>
#include <cstring>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "types.hpp"

namespace l3d {
// Sweeps one at a time. A whole recording in memory takes twice its file size (7 GB for a 4-minute OS0-128 one).
struct FrameSource {
  virtual ~FrameSource() = default;
  virtual bool next(Frame &fr) = 0; // false at the end
};

// Reads an L3S1/L3S2 file sweep by sweep. A whole recording in memory takes twice
// its file size (7 GB for a 4-minute OS0-128 one), so do not load what is only
// passed through.
class L3sReader : public FrameSource {
  std::ifstream f;
  uint32_t n = 0, i = 0;
  bool has_imu_block = false; // L3S2, per frame: u32 n, n x 7 doubles

public:
  explicit L3sReader(const std::string &path, int max_frames = 0)
      : f(path, std::ios::binary) {
    if (!f)
      throw std::runtime_error("cannot open " + path);
    char magic[4];
    f.read(magic, 4);
    const std::string mg(magic, 4);
    if (mg != "L3S1" && mg != "L3S2")
      throw std::runtime_error("not an L3S1/L3S2 file: " + path);
    has_imu_block = mg == "L3S2";
    f.read((char *)&n, 4);
    if (max_frames > 0 && (int)n > max_frames)
      n = max_frames;
  }
  // The next sweep; false at the end of the file.
  bool next(Frame &fr) override {
    if (i >= n)
      return false;
    fr = Frame();
    fr.index = (int)i++;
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
    if (has_imu_block) {
      uint32_t ni;
      f.read((char *)&ni, 4);
      std::vector<double> im(7 * (size_t)ni);
      f.read((char *)im.data(), im.size() * 8);
      fr.imu.resize(ni);
      for (uint32_t k = 0; k < ni; ++k) {
        fr.imu[k].t = im[7 * k];
        fr.imu[k].gyro = Vec3(im[7 * k + 1], im[7 * k + 2], im[7 * k + 3]);
        fr.imu[k].acc = Vec3(im[7 * k + 4], im[7 * k + 5], im[7 * k + 6]);
      }
    }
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
    return true;
  }
};
// Sweeps built from single records in stamp order: a sweep is complete when the next one starts. Its IMU rows are a time
// grid 0, the sample times inside the sweep, T, each holding the sample at or before it.
class RecordSource : public FrameSource {
public:
  struct Record {
    int kind = 0; // 1 lidar, 2 IMU
    double stamp = 0;
    uint64_t order = 0;
    Frame sweep;
    ImuSample imu;
  };
  bool next(Frame &fr) override {
    while (!done && left != 0) {
      Record r;
      if (!record(r)) {
        done = true;
        break;
      }
      if (r.kind == 2)
        inside.push_back(r.imu);
      if (r.kind != 1)
        continue;
      r.sweep.index = index++;
      const bool deliver = have_next;
      if (deliver) {
        finish(ahead, r.sweep.stamp);
        fr = std::move(ahead);
      }
      ahead = std::move(r.sweep);
      have_next = true;
      if (deliver) {
        if (left > 0)
          --left;
        return true;
      }
    }
    if (!have_next || left == 0)
      return false;
    finish(ahead, ahead.stamp + 0.1);
    fr = std::move(ahead);
    have_next = false;
    return true;
  }

protected:
  explicit RecordSource(int max_frames)
      : left(max_frames > 0 ? max_frames : -1) {}
  virtual bool record(Record &r) = 0; // the next one by stamp; false at the end

private:
  int left; // sweeps still to deliver; < 0: all
  int index = 0;
  bool have_next = false, have_held = false, done = false;
  Frame ahead;                   // the sweep read last, not delivered yet
  ImuSample held;                // the last IMU sample at or before `ahead`
  std::vector<ImuSample> inside; // samples after it (absolute time)

  void finish(Frame &fr, double t1) {
    const double t0 = fr.stamp;
    if (!have_held && !inside.empty())
      held = inside.front(), have_held = true;
    if (!have_held)
      return; // a recording without an IMU
    ImuSample s = held;
    size_t k = 0;
    for (; k < inside.size() && inside[k].t <= t0; ++k)
      s = held = inside[k];
    s.t = 0;
    fr.imu.push_back(s);
    for (; k < inside.size() && inside[k].t < t1; ++k) {
      s = held = inside[k];
      s.t -= t0;
      fr.imu.push_back(s);
    }
    s.t = t1 - t0;
    fr.imu.push_back(s);
    inside.erase(inside.begin(), inside.begin() + k);
  }
};

// The rotation of T_imu_lidar in a recording's metadata (JSON, row-major 4x4): the 16 numbers after the key. Identity
// when it has none.
inline bool meta_T_imu_lidar(const std::string &meta, Mat4 &T) {
  size_t p = meta.find("\"T_imu_lidar\"");
  T = Mat4::Identity();
  if (p == std::string::npos || (p = meta.find_first_not_of(" \t\r\n:", p + 13)) == std::string::npos || meta[p] != '[')
    return false;
  const char *c = meta.c_str() + p + 1;
  Mat4 M;
  for (int i = 0; i < 16; ++i) {
    char *e;
    M(i / 4, i % 4) = std::strtod(c, &e);
    if (e == c)
      return false;
    for (c = e; *c == ',' || *c == ' ' || *c == '\n'; ++c)
      ;
  }
  T = M;
  return true;
}
// IMU samples into the lidar's axes. Mounted parallel to it (identity): left as they are, bit for bit.
struct ImuRotation {
  bool on = false;
  Mat3 R = Mat3::Identity(); // lidar <- IMU
  void set(const Mat4 &T_imu_lidar) {
    R = rot(T_imu_lidar).transpose();
    on = (R - Mat3::Identity()).norm() > 1e-9;
  }
  void apply(ImuSample &s) const {
    if (on)
      s.gyro = (R * s.gyro).eval(), s.acc = (R * s.acc).eval();
  }
};
// A lidar record: u32 version, seq, n, sensor, f64 stamp, t_end, then 20-byte points (the LID1 file's and the PREFIX.lidar
// topic's payload). false: shorter than its n says.
inline bool parse_lidar(const char *d, size_t size, Frame &g) {
  uint32_t n;
  if (size < 32)
    return false;
  std::memcpy(&n, d + 8, 4);
  std::memcpy(&g.stamp, d + 16, 8);
  if (32 + 20 * (size_t)n > size)
    return false;
  std::vector<float> q(4 * (size_t)n);
  float span = 0;
  for (uint32_t i = 0; i < n; ++i) {
    std::memcpy(&q[4 * i], d + 32 + 20 * (size_t)i, 16);
    span = std::max(span, q[4 * i + 3]);
  }
  span = std::max(span, 1e-6f);
  g.points.resize(n), g.frac.resize(n);
  for (uint32_t i = 0; i < n; ++i) {
    g.points[i] = Vec3(q[4 * i], q[4 * i + 1], q[4 * i + 2]);
    g.frac[i] = q[4 * i + 3] / span;
  }
  g.span = span;
  return true;
}

// A LID1 recording (slam-dev lio/tools/lid.py) read forward only, so it can also be a pipe: `lid.py stream BAG` decodes a
// bag into one, and nothing is written to disk.
class LidReader : public RecordSource {
  std::ifstream file;
  std::istream *f;
  uint64_t off = 0; // bytes read
  ImuRotation imu_rot;

  bool get(void *p, size_t n) {
    f->read((char *)p, n);
    off += n;
    return (size_t)f->gcount() == n;
  }
  [[noreturn]] void bad(const std::string &m) const {
    throw std::runtime_error("LID1: " + m + " at byte " + std::to_string(off));
  }

protected:
  bool record(Record &r) override {
    for (;;) {
      unsigned char h[16];
      if (!get(h, 4))
        bad("no index: the recording or the stream was cut"); // a clean end has "IDX1"
      if (std::memcmp(h, "IDX1", 4) == 0) {
        return false;
      }
      if (!get(h + 4, 12))
        bad("truncated record");
      uint32_t size;
      std::memcpy(&size, h + 4, 4);
      std::vector<char> d((size + 7u) & ~7u);
      if (!get(d.data(), d.size()))
        bad("truncated record");
      if (h[0] == 2) { // IMU: f64 stamp, gyro[3], acc[3], ...
        double a[7];
        if (size < sizeof a)
          bad("short IMU record");
        std::memcpy(a, d.data(), sizeof a);
        r.kind = 2, r.stamp = a[0];
        r.imu = {a[0], Vec3(a[1], a[2], a[3]), Vec3(a[4], a[5], a[6])};
        imu_rot.apply(r.imu);
        return true;
      } else if (h[0] == 1) {
        Frame &g = r.sweep;
        if (!parse_lidar(d.data(), size, g))
          bad("short lidar record");
        r.kind = 1, r.stamp = g.stamp;
        return true;
      }
    }
  }

public:
  explicit LidReader(const std::string &path, int max_frames = 0)
      : RecordSource(max_frames), f(&file) {
    if (path == "-")
      f = &std::cin;
    else {
      file.open(path, std::ios::binary);
      if (!file)
        throw std::runtime_error("cannot open " + path);
    }
    char magic[4];
    uint32_t v[2];
    if (!get(magic, 4) || std::string(magic, 4) != "LID1" || !get(v, 8))
      throw std::runtime_error("not a LID1 recording: " + path);
    if (v[0] != 1)
      throw std::runtime_error("LID1 version " + std::to_string(v[0]) + " is not supported");
    std::vector<char> meta(((12 + (size_t)v[1] + 7) & ~(size_t)7) - 12);
    if (!get(meta.data(), meta.size()))
      bad("truncated metadata");
    Mat4 T;
    meta_T_imu_lidar(std::string(meta.data(), std::min(meta.size(), (size_t)v[1])), T);
    imu_rot.set(T);
  }
};

// LID1 or L3S by the file's first bytes; "-" is a LID1 stream on the standard input.
inline std::unique_ptr<FrameSource> open_sequence(const std::string &path,
                                                  int max_frames = 0) {
  if (path != "-") {
    std::ifstream f(path, std::ios::binary);
    char m[4] = {0};
    f.read(m, 4);
    if (std::string(m, 4) != "LID1")
      return std::make_unique<L3sReader>(path, max_frames);
  }
  return std::make_unique<LidReader>(path, max_frames);
}
inline std::vector<Frame> load_sequence(const std::string &path,
                                        int max_frames = 0) {
  const auto r = open_sequence(path, max_frames);
  std::vector<Frame> out;
  for (Frame fr; r->next(fr);)
    out.push_back(std::move(fr));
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
