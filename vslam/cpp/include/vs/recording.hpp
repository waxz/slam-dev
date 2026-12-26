// A camera recording (NAME.cam, NAME.json) and the live stream VSO1: ../README.md.
#pragma once
#include <unistd.h>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <sstream>
#include <thread>
#include <vector>
#include "bag.hpp"
#include "camera.hpp"
namespace vs {
struct Rig {
  Camera cam[2];
  Pose T10;    // camera 1 <- camera 0
  Pose T0i;    // camera 0 <- its IMU
  double t_imu_minus_cam = 0;
};
inline Rig load_rig(const std::string &json) {
  cv::FileStorage f(json, cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
  if (!f.isOpened() || f["cams"].size() != 2) throw std::runtime_error(json + ": no cameras (make it with vslam/tools/make_json.py)");
  Rig r;
  auto pose = [&](const char *n) {
    const cv::FileNode q = f[n];
    if (q.size() != 16) throw std::runtime_error(json + ": " + n + " needs 16 numbers");
    Pose T;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) T.R(i, j) = (double)q[4 * i + j];
      T.p(i) = (double)q[4 * i + 3];
    }
    T.R = orthonormal(T.R);
    return T;
  };
  for (int c = 0; c < 2; ++c) {
    const cv::FileNode q = f["cams"][c], K = q["K"], D = q["D"], S = q["size"];
    Camera &m = r.cam[c];
    m.fx = (double)K[0], m.fy = (double)K[1], m.cx = (double)K[2], m.cy = (double)K[3], m.w = (int)S[0], m.h = (int)S[1];
    for (int i = 0; i < 4; ++i) m.k[i] = (double)D[i];
  }
  r.T10 = pose("T_cam1_cam0"), r.T0i = pose("T_cam0_imu"), r.t_imu_minus_cam = (double)f["t_imu_minus_cam"];
  return r;
}

struct Imu {
  double t;
  Vec3 gyro, acc;
  bool guess = false;  // made up while the IMU was silent
};
struct Record {  // a stereo pair and the IMU samples since the last one
  double t = 0;
  cv::Mat im[2];
  std::vector<Imu> imu;
  std::vector<char> packed[2];  // as recorded, while nobody has asked for the image
  bool unpack() {  // false: neither image can be read
    bool any = false;
    for (int c = 0; c < 2; ++c) {
      if (!packed[c].empty()) im[c] = cv::imdecode(packed[c], cv::IMREAD_GRAYSCALE), packed[c].clear();
      any |= !im[c].empty();
    }
    return any;
  }
};
class CamReader {
  std::ifstream f;
  std::unique_ptr<BagSource> bag;  // or straight from a bag
  bool raw(RawRecord &r) {
    if (bag) return bag->next(r);
    struct { uint8_t kind, cam; uint16_t zero; uint32_t size; double t; } h;
    if (!f.read((char *)&h, 16)) return false;
    r.kind = h.kind, r.cam = h.cam, r.t = h.t, r.data.resize(h.size);
    return (bool)f.read(r.data.data(), h.size);  // false: cut
  }
  double t_im[2] = {-1, -1};
  std::vector<char> im[2];
  std::vector<Imu> imu;

  std::deque<Record> ready;
  bool take(Record &r) {
    if (ready.empty()) return false;
    r = std::move(ready.front()), ready.pop_front();
    return true;
  }
  double t_out = -1e300;
  // The images that wait for a partner go out, those at t only as a pair. Either image may be missing or damaged: then it is empty.
  void send(double t, bool pair) {
    Record r;
    bool any = false;
    for (int c = 0; c < 2; ++c)
      if (!im[c].empty() && t_im[c] == t) r.packed[c] = std::move(im[c]), im[c].clear(), any = true;
    if (!any || (!lazy && !r.unpack())) return;
    r.t = t_out = t;
    if (pair) {
      r.imu = std::move(imu), imu.clear();
    } else {  // it is late: samples after it belong to the next one
      size_t n = 0;
      while (n < imu.size() && imu[n].t <= t) ++n;
      r.imu.assign(imu.begin(), imu.begin() + n), imu.erase(imu.begin(), imu.begin() + n);
    }
    ready.push_back(std::move(r));
  }

public:
  bool lazy = false;  // the images stay packed until Record::unpack
  // a .cam, a ROS 1 bag, or the parts of a split one, comma-separated
  explicit CamReader(const std::string &path, const BagTopics &topics = {}) : f(path, std::ios::binary) {
    if (BagSource::is_bag(path)) {
      bag = std::make_unique<BagSource>(path, topics);
      return;
    }
    char m[8] = {0};
    f.read(m, 8);
    if (!f || std::memcmp(m, "CAM1", 4)) throw std::runtime_error(path + ": not a CAM1 recording");
  }
  bool next(Record &r) {
    if (take(r)) return true;
    RawRecord h;
    while (raw(h)) {
      std::vector<char> &d = h.data;
      if (h.kind == 2 && d.size() >= 48) {
        double q[6];
        std::memcpy(q, d.data(), 48);
        imu.push_back({h.t, Vec3(q[0], q[1], q[2]), Vec3(q[3], q[4], q[5]), false});
      } else if (h.kind == 1 && h.cam < 2) {
        if (h.t <= t_out) continue;  // too late
        for (int k = 0; k < 2; ++k) {  // an older image will not get its partner any more; the oldest first
          double old = h.t;
          for (int c = 0; c < 2; ++c)
            if (!im[c].empty()) old = std::min(old, t_im[c]);
          if (old < h.t) send(old, false);
        }
        im[h.cam] = std::move(d), t_im[h.cam] = h.t;
        if (!im[0].empty() && !im[1].empty()) send(h.t, true);
        if (take(r)) return true;
      }
    }
    return false;
  }
};

struct Stream {  // VSO1 writer; takes over the standard output
  FILE *f = nullptr;
  void open() { f = fdopen(dup(1), "wb"), dup2(2, 1); }
  void send(uint8_t kind, double t, const void *d, size_t n) {
    if (!f) return;
    struct { uint8_t kind, cam; uint16_t zero; uint32_t size; double t; } h{kind, 0, 0, (uint32_t)n, t};
    fwrite(&h, 16, 1, f), fwrite(d, 1, n, f), fflush(f);
  }
  void json(uint8_t kind, const std::string &s) { send(kind, 0, s.data(), s.size()); }
  void frame(double t, const Pose &T_world_imu, bool ok, double ms, const std::vector<std::array<float, 3>> &tracks) {
    const Eigen::Quaterniond q(T_world_imu.R);
    const Vec3 &p = T_world_imu.p;
    struct __attribute__((packed)) { double v[7]; int32_t ok; float ms; uint32_t n; } h{{p.x(), p.y(), p.z(), q.x(), q.y(), q.z(), q.w()}, ok, (float)ms, (uint32_t)tracks.size()};
    std::vector<char> d(sizeof h + 12 * tracks.size());
    std::memcpy(d.data(), &h, sizeof h);
    if (!tracks.empty()) std::memcpy(d.data() + sizeof h, tracks.data(), 12 * tracks.size());
    send(11, t, d.data(), d.size());
  }
};
class Clock {  // plays the stamps at a speed; pause, resume, speed X, stop on standard input
  typedef std::chrono::steady_clock C;
  std::mutex m;
  std::condition_variable cv;
  bool paused = false, started = false;
  double t0 = 0;
  C::time_point w0;

public:
  bool stopped = false;
  double speed = 0;
  void listen() {
    for (std::string l; std::getline(std::cin, l);) {
      std::istringstream q(l);
      std::string w;
      double x;
      q >> w;
      std::lock_guard<std::mutex> g(m);
      if (w == "pause") paused = true;
      if (w == "resume") paused = false;
      if (w == "stop") stopped = true;
      if (w == "speed" && q >> x) speed = x;
      started = false, cv.notify_all();
    }
  }
  double now() {  // the recording's time at this moment; without a pace: before everything
    std::lock_guard<std::mutex> g(m);
    return started && speed > 0 ? t0 + speed * std::chrono::duration<double>(C::now() - w0).count() : -1e300;
  }
  bool wait(double t) {  // until t is due; false: stop
    std::unique_lock<std::mutex> g(m);
    while (!stopped) {
      if (paused) { cv.wait(g); continue; }
      if (speed <= 0) return true;
      const auto now = C::now();
      if (!started) started = true, t0 = t, w0 = now;
      const auto due = w0 + std::chrono::duration_cast<C::duration>(std::chrono::duration<double>((t - t0) / speed));
      if (due <= now) return true;
      cv.wait_until(g, due);
    }
    return false;
  }
};
}  // namespace vs
