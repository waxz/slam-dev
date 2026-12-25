#pragma once
// ROS 1 bags (format 2.0) read directly: point clouds and IMU, no ROS. The bag's index gives the place of every chunk;
// chunks are read and unpacked by a few threads ahead of the consumer and delivered in order.
#include "io.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <deque>
#include <future>
#include <map>
#include <queue>

namespace l3d {
namespace bag {

[[noreturn]] inline void fail(const std::string &m) {
  throw std::runtime_error("bag: " + m);
}

// One LZ4 block, appended at out[pos..cap). Every length is checked: a damaged file must not write outside.
inline size_t lz4_block(const uint8_t *in, size_t n, uint8_t *out, size_t pos,
                        size_t cap) {
  size_t i = 0;
  auto length = [&](size_t base) {
    if (base == 15)
      for (uint8_t b = 255; b == 255;) {
        if (i >= n)
          fail("damaged LZ4 data (length)");
        base += b = in[i++];
      }
    return base;
  };
  while (i < n) {
    const uint8_t token = in[i++];
    const size_t lit = length(token >> 4);
    if (lit > n - i || lit > cap - pos)
      fail("damaged LZ4 data (literals)");
    std::memcpy(out + pos, in + i, lit);
    i += lit, pos += lit;
    if (i == n)
      return pos; // the last sequence has no match
    if (n - i < 2)
      fail("damaged LZ4 data (offset)");
    const size_t dist = in[i] | (size_t)in[i + 1] << 8;
    i += 2;
    const size_t len = length(token & 15) + 4;
    if (dist == 0 || dist > pos || len > cap - pos)
      fail("damaged LZ4 data (match)");
    const uint8_t *from = out + pos - dist;
    uint8_t *to = out + pos;
    if (dist >= len)
      std::memcpy(to, from, len);
    else if (dist >= 8) { // overlapping: 8 bytes at a time are still apart
      size_t k = 0;
      for (; k + 8 <= len; k += 8)
        std::memcpy(to + k, from + k, 8);
      for (; k < len; ++k)
        to[k] = from[k];
    } else
      for (size_t k = 0; k < len; ++k)
        to[k] = from[k];
    pos += len;
  }
  fail("damaged LZ4 data (no end)");
}

// An LZ4 frame holding exactly `size` bytes.
inline std::vector<uint8_t> lz4_frame(const uint8_t *in, size_t n,
                                      size_t size) {
  auto u32 = [&](size_t i) {
    if (i + 4 > n)
      fail("damaged LZ4 frame");
    uint32_t v;
    std::memcpy(&v, in + i, 4);
    return v;
  };
  if (n < 7 || u32(0) != 0x184D2204)
    fail("not an LZ4 frame");
  const uint8_t flg = in[4];
  size_t i = 7 + (flg & 8 ? 8 : 0) + (flg & 1 ? 4 : 0), pos = 0;
  std::vector<uint8_t> out(size);
  for (;;) {
    const uint32_t b = u32(i), len = b & 0x7FFFFFFFu;
    i += 4;
    if (b == 0)
      break;
    if (len > n - i)
      fail("damaged LZ4 frame");
    if (b >> 31) { // stored
      if (len > size - pos)
        fail("damaged LZ4 frame");
      std::memcpy(out.data() + pos, in + i, len);
      pos += len;
    } else
      pos = lz4_block(in + i, len, out.data(), pos, size);
    i += len + (flg & 16 ? 4 : 0);
  }
  if (pos != size)
    fail("an LZ4 chunk has the wrong size");
  return out;
}

// Little-endian values from a buffer, checked.
struct Cursor {
  const uint8_t *p, *end;
  const uint8_t *take(size_t n) {
    if (n > (size_t)(end - p))
      fail("truncated record");
    const uint8_t *q = p;
    p += n;
    return q;
  }
  template <class T> T get() {
    T v;
    std::memcpy(&v, take(sizeof(T)), sizeof(T));
    return v;
  }
  std::string str() {
    const uint32_t n = get<uint32_t>();
    return std::string((const char *)take(n), n);
  }
  Cursor block() { // u32 length, then that many bytes
    const uint32_t n = get<uint32_t>();
    const uint8_t *q = take(n);
    return {q, q + n};
  }
};
// name=value fields of a record header
inline std::map<std::string, std::string> fields(Cursor c) {
  std::map<std::string, std::string> m;
  while (c.p < c.end) {
    const std::string f = c.str();
    const size_t e = f.find('=');
    if (e == std::string::npos)
      fail("bad record header");
    m[f.substr(0, e)] = f.substr(e + 1);
  }
  return m;
}
template <class T>
T value(const std::map<std::string, std::string> &m, const char *k) {
  const auto it = m.find(k);
  if (it == m.end() || it->second.size() < sizeof(T))
    fail(std::string("record without ") + k);
  T v;
  std::memcpy(&v, it->second.data(), sizeof(T));
  return v;
}

inline double header_stamp(Cursor &c) { // std_msgs/Header
  c.get<uint32_t>();
  const uint32_t s = c.get<uint32_t>(), ns = c.get<uint32_t>();
  c.str();
  return s + 1e-9 * ns;
}
inline ImuSample imu_message(Cursor c) {
  ImuSample s;
  s.t = header_stamp(c);
  c.take(8 * 13); // orientation, its covariance
  for (int k = 0; k < 3; ++k)
    s.gyro(k) = c.get<double>();
  c.take(8 * 9);
  for (int k = 0; k < 3; ++k)
    s.acc(k) = c.get<double>();
  return s;
}
// sensor_msgs/PointCloud2 -> a sweep, with the rules of lid.py's decode_cloud: per-point time from t / offset_time
// (ns), time or timestamp (s, relative or absolute); points without a return (not finite, or zero) are dropped.
inline Frame cloud_message(Cursor c) {
  Frame f;
  f.stamp = header_stamp(c);
  const size_t n = (size_t)c.get<uint32_t>() * c.get<uint32_t>();
  struct Field {
    uint32_t off;
    int type;
  };
  std::map<std::string, Field> fs;
  for (uint32_t k = c.get<uint32_t>(); k > 0; --k) {
    const std::string name = c.str();
    const uint32_t off = c.get<uint32_t>();
    fs[name] = {off, c.get<uint8_t>()};
    c.get<uint32_t>();
  }
  if (c.get<uint8_t>())
    fail("big-endian point clouds are not supported");
  const size_t step = c.get<uint32_t>();
  c.get<uint32_t>();
  Cursor d = c.block();
  static const int width[9] = {0, 1, 1, 2, 2, 4, 4, 4, 8};
  for (auto &kv : fs)
    if (kv.second.type < 1 || kv.second.type > 8 ||
        (size_t)kv.second.off + width[kv.second.type] > step)
      fail("bad point field " + kv.first);
  if (step == 0 || n > (size_t)(d.end - d.p) / step)
    fail("a point cloud is shorter than its size says");
  for (const char *k : {"x", "y", "z"})
    if (!fs.count(k) || fs[k].type != 7)
      fail("x, y, z must be float32");
  double unit = 1;
  const Field *tf = nullptr;
  for (const char *k : {"t", "offset_time", "time", "timestamp"})
    if (!tf && fs.count(k)) {
      tf = &fs[k];
      unit = std::string(k) == "t" || std::string(k) == "offset_time" ? 1e-9 : 1;
    }
  auto number = [](const uint8_t *p, int type) -> double {
    switch (type) {
    case 5: { int32_t v; std::memcpy(&v, p, 4); return v; }
    case 6: { uint32_t v; std::memcpy(&v, p, 4); return v; }
    case 7: { float v; std::memcpy(&v, p, 4); return v; }
    case 8: { double v; std::memcpy(&v, p, 8); return v; }
    default: fail("the point time has an unsupported type");
    }
  };
  double base = 0;
  if (tf && unit == 1) { // absolute times: the median is far from zero
    std::vector<double> a(n);
    for (size_t i = 0; i < n; ++i)
      a[i] = std::abs(number(d.p + i * step + tf->off, tf->type));
    if (n) {
      std::nth_element(a.begin(), a.begin() + n / 2, a.end());
      if (a[n / 2] > 1e6)
        base = f.stamp;
    }
  }
  const uint32_t ox = fs["x"].off, oy = fs["y"].off, oz = fs["z"].off;
  f.points.reserve(n), f.frac.reserve(n);
  float span = 0;
  for (size_t i = 0; i < n; ++i) {
    const uint8_t *p = d.p + i * step;
    float x, y, z;
    std::memcpy(&x, p + ox, 4), std::memcpy(&y, p + oy, 4), std::memcpy(&z, p + oz, 4);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        (x == 0 && y == 0 && z == 0))
      continue;
    const float t =
        tf ? (float)(number(p + tf->off, tf->type) * unit - base) : 0.f;
    span = std::max(span, t);
    f.points.push_back(Vec3(x, y, z));
    f.frac.push_back(t);
  }
  span = std::max(span, 1e-6f);
  for (double &t : f.frac)
    t = (float)t / span;
  return f;
}
} // namespace bag

struct BagOptions {
  std::string lidar, imu; // topics; empty: chosen by type
  std::string level;      // a second IMU, collected in BagReader::level (Leveler)
  int threads = 8;
};

class BagReader : public RecordSource {
  struct File {
    int fd = -1;
    uint64_t size = 0;
    int64_t lidar = -1, imu = -1, level = -1; // connection ids
    ~File() {
      if (fd >= 0)
        ::close(fd);
    }
    std::vector<uint8_t> read(uint64_t at, size_t n) const {
      if (at > size || n > size - at)
        bag::fail("truncated file");
      std::vector<uint8_t> b(n);
      for (size_t k = 0; k < n;) {
        const ssize_t r = ::pread(fd, b.data() + k, n - k, (off_t)(at + k));
        if (r <= 0)
          bag::fail("read error");
        k += (size_t)r;
      }
      return b;
    }
    // record at `at`: its header fields; data = where its data starts, len = its length
    std::map<std::string, std::string> head(uint64_t at, uint64_t &data,
                                            uint32_t &len) const {
      uint32_t hl;
      std::memcpy(&hl, read(at, 4).data(), 4);
      const std::vector<uint8_t> h = read(at + 4, (size_t)hl + 4);
      std::memcpy(&len, h.data() + hl, 4);
      data = at + 8 + hl;
      return bag::fields({h.data(), h.data() + hl});
    }
  };
  struct Chunk {
    uint64_t start; // s << 32 | ns
    size_t file;
    uint64_t pos;
  };
  struct Late { // order of the .lid files: stamp, kind (lidar first), arrival
    bool operator()(const std::shared_ptr<Record> &a,
                    const std::shared_ptr<Record> &b) const {
      return std::tie(a->stamp, a->kind, a->order) >
             std::tie(b->stamp, b->kind, b->order);
    }
  };
  using Records = std::vector<std::shared_ptr<Record>>;
  std::vector<std::shared_ptr<File>> files;
  std::vector<Chunk> chunks;
  size_t next_chunk = 0, threads;
  uint64_t arrival = 0;
  double newest = -1e300, last = -1e300;
  std::priority_queue<std::shared_ptr<Record>, Records, Late> waiting;
  std::deque<std::future<Records>> ahead; // last: destroyed first, waits for its threads

  static Records unpack(std::shared_ptr<File> f, uint64_t pos) {
    uint64_t at;
    uint32_t len;
    const auto h = f->head(pos, at, len);
    const auto comp = h.find("compression");
    if (bag::value<uint8_t>(h, "op") != 5 || comp == h.end())
      bag::fail("the index does not point to a chunk");
    std::vector<uint8_t> d = f->read(at, len);
    if (comp->second == "lz4") {
      const uint32_t size = bag::value<uint32_t>(h, "size");
      if (size / 256 > len) // LZ4 cannot pack more than 255 : 1
        bag::fail("impossible chunk size");
      d = bag::lz4_frame(d.data(), d.size(), size);
    } else if (comp->second != "none")
      bag::fail("compression " + comp->second + " is not supported: use lid.py stream");
    Records out;
    bag::Cursor c{d.data(), d.data() + d.size()};
    while (c.p < c.end) {
      bag::Cursor hc = c.block(), dc = c.block();
      const auto m = bag::fields(hc);
      if (bag::value<uint8_t>(m, "op") != 2)
        continue;
      const int64_t conn = bag::value<uint32_t>(m, "conn");
      if (conn == f->level) { // may be the lidar's IMU as well
        auto r = std::make_shared<Record>();
        r->kind = 3, r->imu = bag::imu_message(dc), r->stamp = r->imu.t;
        out.push_back(std::move(r));
      }
      if (conn != f->lidar && conn != f->imu)
        continue;
      auto r = std::make_shared<Record>();
      if (conn == f->lidar) {
        r->kind = 1, r->sweep = bag::cloud_message(dc), r->stamp = r->sweep.stamp;
      } else
        r->kind = 2, r->imu = bag::imu_message(dc), r->stamp = r->imu.t;
      out.push_back(std::move(r));
    }
    return out;
  }

protected:
  bool record(Record &r) override {
    constexpr double window = 1.0; // records arrive at most this much late
    for (;;) {
      while (ahead.size() < threads && next_chunk < chunks.size()) {
        const Chunk &c = chunks[next_chunk++];
        ahead.push_back(
            std::async(std::launch::async, unpack, files[c.file], c.pos));
      }
      if (!waiting.empty() &&
          (ahead.empty() || waiting.top()->stamp < newest - window)) {
        r = std::move(*waiting.top());
        waiting.pop();
        last = r.stamp;
        if (r.kind == 3) {
          level.push_back(r.imu);
          continue;
        }
        return true;
      }
      if (ahead.empty())
        return false;
      Records got = ahead.front().get();
      ahead.pop_front();
      for (auto &g : got) {
        if (g->stamp < last)
          bag::fail("a message is more than 1 s late");
        g->order = arrival++;
        newest = std::max(newest, g->stamp);
        waiting.push(std::move(g));
      }
    }
  }

public:
  std::string lidar_topic, imu_topic;
  std::vector<ImuSample> level; // samples of BagOptions::level so far
  // paths: one bag, or the parts of a split one, comma-separated
  BagReader(const std::string &paths, int max_frames, const BagOptions &o)
      : RecordSource(max_frames), threads((size_t)std::max(1, o.threads)),
        lidar_topic(o.lidar), imu_topic(o.imu) {
    struct Conn {
      size_t file;
      uint32_t id;
      std::string topic, type;
    };
    std::vector<Conn> conns;
    struct Info {
      Chunk c;
      std::vector<uint32_t> ids;
    };
    std::vector<Info> infos;
    std::stringstream ss(paths);
    for (std::string p; std::getline(ss, p, ',');) {
      auto f = std::make_shared<File>();
      f->fd = ::open(p.c_str(), O_RDONLY);
      struct stat st;
      if (f->fd < 0 || fstat(f->fd, &st) != 0)
        bag::fail("cannot open " + p);
      f->size = (uint64_t)st.st_size;
      const auto magic = f->read(0, 13);
      if (std::string(magic.begin(), magic.end()) != "#ROSBAG V2.0\n")
        bag::fail("not a ROS 1 bag (format 2.0): " + p);
      uint64_t at;
      uint32_t len;
      const auto h = f->head(13, at, len);
      const uint64_t index = bag::value<uint64_t>(h, "index_pos");
      if (index == 0)
        bag::fail("no index (recording cut short?): run rosbag reindex on " + p);
      if (index > f->size)
        bag::fail("truncated file: " + p);
      const auto tail = f->read(index, f->size - index);
      bag::Cursor c{tail.data(), tail.data() + tail.size()};
      while (c.p < c.end) {
        const auto m = bag::fields(c.block());
        bag::Cursor d = c.block();
        const uint8_t op = bag::value<uint8_t>(m, "op");
        if (op == 7) {
          const auto k = bag::fields(d);
          const auto ty = k.find("type"), to = m.find("topic");
          if (ty == k.end() || to == m.end())
            bag::fail("bad connection record");
          conns.push_back({files.size(), bag::value<uint32_t>(m, "conn"),
                           to->second, ty->second});
        } else if (op == 6) {
          const uint64_t t = bag::value<uint64_t>(m, "start_time");
          Info in{{t << 32 | t >> 32, files.size(),
                   bag::value<uint64_t>(m, "chunk_pos")},
                  {}};
          while (d.p < d.end) {
            in.ids.push_back(d.get<uint32_t>());
            d.get<uint32_t>();
          }
          infos.push_back(std::move(in));
        }
      }
      files.push_back(f);
    }
    if (files.empty())
      bag::fail("no file given");
    std::stable_sort(conns.begin(), conns.end(), [](auto &a, auto &b) {
      return std::tie(a.file, a.id) < std::tie(b.file, b.id);
    });
    if (lidar_topic.empty())
      for (auto &c : conns)
        if (lidar_topic.empty() && c.type == "sensor_msgs/PointCloud2")
          lidar_topic = c.topic;
    if (imu_topic.empty()) { // the lidar driver's own; else the first
      const std::string ns = lidar_topic.substr(0, lidar_topic.rfind('/') + 1);
      std::vector<std::string> all, own;
      for (auto &c : conns)
        if (c.type == "sensor_msgs/Imu") {
          auto &v = ns.size() > 1 && c.topic.compare(0, ns.size(), ns) == 0 ? own : all;
          if (std::find(v.begin(), v.end(), c.topic) == v.end())
            v.push_back(c.topic);
        }
      const auto &v = own.empty() ? all : own;
      if (!v.empty())
        imu_topic = v[0];
      if (v.size() > 1)
        std::cerr << "bag: several IMUs, taking " << imu_topic
                  << "; choose with --imu\n";
    }
    bool has_lidar = false, has_imu = false, has_level = false;
    for (auto &c : conns) {
      if (c.topic == lidar_topic && c.type == "sensor_msgs/PointCloud2")
        files[c.file]->lidar = c.id, has_lidar = true;
      if (c.topic == imu_topic && c.type == "sensor_msgs/Imu")
        files[c.file]->imu = c.id, has_imu = true;
      if (!o.level.empty() && c.topic == o.level && c.type == "sensor_msgs/Imu")
        files[c.file]->level = c.id, has_level = true;
    }
    if (!has_lidar)
      bag::fail("no point clouds" + (lidar_topic.empty() ? "" : " on " + lidar_topic));
    if (!o.imu.empty() && !has_imu)
      bag::fail("no IMU on " + o.imu);
    if (!o.level.empty() && !has_level)
      bag::fail("no IMU on " + o.level);
    for (auto &in : infos)
      for (uint32_t id : in.ids)
        if ((int64_t)id == files[in.c.file]->lidar ||
            (int64_t)id == files[in.c.file]->imu ||
            (int64_t)id == files[in.c.file]->level) {
          chunks.push_back(in.c);
          break;
        }
    std::stable_sort(chunks.begin(), chunks.end(), [](auto &a, auto &b) {
      return std::tie(a.start, a.file, a.pos) < std::tie(b.start, b.file, b.pos);
    });
  }
};

// A recording by its first bytes: ROS 1 bag(s), LID1 or L3S; "-" is a LID1 stream on the standard input.
inline std::unique_ptr<FrameSource> open_recording(const std::string &path,
                                                   int max_frames,
                                                   const BagOptions &o) {
  if (path != "-") {
    std::ifstream f(path.substr(0, path.find(',')), std::ios::binary);
    char m[7] = {0};
    f.read(m, 7);
    if (std::string(m, 7) == "#ROSBAG")
      return std::make_unique<BagReader>(path, max_frames, o);
  }
  return open_sequence(path, max_frames);
}
} // namespace l3d
