// The camera records of ROS 1 bags, read where they are: nothing is written to disk. Same records, in the same order, as tools/make_cam.py
// puts into a .cam. Chunks hold all topics together (LZ4), so each one with camera data is read whole, by a few threads ahead of the consumer.
#pragma once
#include <fcntl.h>
#include <sys/stat.h>
#include <algorithm>
#include <functional>
#include <future>
#include <l3d/bag.hpp>
#include <memory>
#include <queue>
namespace vs {
struct RawRecord {  // as in a .cam: kind 1 an image (still compressed), 2 an IMU sample
  uint8_t kind = 0, cam = 0;
  double t = 0;
  std::vector<char> data;
  uint64_t order = 0;
};
struct BagTopics {
  std::string cam[2] = {"/alphasense_driver_ros/cam0/compressed", "/alphasense_driver_ros/cam1/compressed"}, imu = "/alphasense_driver_ros/imu";
  int threads = 4;
};
class BagSource {
  struct File {
    int fd = -1;
    uint64_t size = 0;
    std::map<uint32_t, int> want;  // connection -> 0, 1 camera, 2 IMU
    ~File() { if (fd >= 0) ::close(fd); }
    std::vector<uint8_t> read(uint64_t at, size_t n) const {
      if (at > size || n > size - at) l3d::bag::fail("truncated file");
      std::vector<uint8_t> b(n);
      for (size_t k = 0; k < n;) {
        const ssize_t r = ::pread(fd, b.data() + k, n - k, (off_t)(at + k));
        if (r <= 0) l3d::bag::fail("read error");
        k += (size_t)r;
      }
      return b;
    }
    std::map<std::string, std::string> head(uint64_t at, uint64_t &data, uint32_t &len) const {
      uint32_t hl;
      std::memcpy(&hl, read(at, 4).data(), 4);
      const auto h = read(at + 4, (size_t)hl + 4);
      std::memcpy(&len, h.data() + hl, 4), data = at + 8 + hl;
      return l3d::bag::fields({h.data(), h.data() + hl});
    }
  };
  struct Chunk { uint64_t start; size_t file; uint64_t pos; };
  struct Late {  // order: stamp, IMU before images, arrival
    static int rank(const RawRecord &r) { return r.kind == 2 ? 0 : 1 + r.cam; }
    bool operator()(const RawRecord &a, const RawRecord &b) const { return std::make_tuple(a.t, rank(a), a.order) > std::make_tuple(b.t, rank(b), b.order); }
  };
  std::vector<std::shared_ptr<File>> files;
  std::vector<Chunk> chunks;
  size_t next_chunk = 0, threads;
  uint64_t arrival = 0;
  double newest = -1e300, last = -1e300;
  std::priority_queue<RawRecord, std::vector<RawRecord>, Late> waiting;
  std::deque<std::future<std::vector<RawRecord>>> ahead;

  static std::vector<RawRecord> unpack(std::shared_ptr<File> f, uint64_t pos) {
    uint64_t at;
    uint32_t len;
    const auto h = f->head(pos, at, len);
    const auto comp = h.find("compression");
    if (l3d::bag::value<uint8_t>(h, "op") != 5 || comp == h.end()) l3d::bag::fail("the index does not point to a chunk");
    std::vector<uint8_t> d = f->read(at, len);
    if (comp->second == "lz4") {
      const uint32_t size = l3d::bag::value<uint32_t>(h, "size");
      if (size / 256 > len) l3d::bag::fail("impossible chunk size");
      d = l3d::bag::lz4_frame(d.data(), d.size(), size);
    } else if (comp->second != "none") {
      l3d::bag::fail("compression " + comp->second + " is not supported: make a .cam with tools/make_cam.py");
    }
    std::vector<RawRecord> out;
    l3d::bag::Cursor c{d.data(), d.data() + d.size()};
    while (c.p < c.end) {
      l3d::bag::Cursor hc = c.block(), dc = c.block();
      const auto m = l3d::bag::fields(hc);
      if (l3d::bag::value<uint8_t>(m, "op") != 2) continue;
      const auto w = f->want.find(l3d::bag::value<uint32_t>(m, "conn"));
      if (w == f->want.end()) continue;
      RawRecord r;
      if (w->second == 2) {
        const l3d::ImuSample s = l3d::bag::imu_message(dc);
        const double q[6] = {s.gyro.x(), s.gyro.y(), s.gyro.z(), s.acc.x(), s.acc.y(), s.acc.z()};
        r.kind = 2, r.t = s.t, r.data.assign((const char *)q, (const char *)q + 48);
      } else {  // sensor_msgs/CompressedImage: header, format, bytes
        r.kind = 1, r.cam = (uint8_t)w->second, r.t = l3d::bag::header_stamp(dc);
        dc.str();
        const l3d::bag::Cursor b = dc.block();
        r.data.assign((const char *)b.p, (const char *)b.end);
      }
      out.push_back(std::move(r));
    }
    return out;
  }

public:
  static bool is_bag(const std::string &path) {
    std::ifstream f(path.substr(0, path.find(',')), std::ios::binary);
    char m[7] = {0};
    f.read(m, 7);
    return std::string(m, 7) == "#ROSBAG";
  }
  // one bag, or the parts of a split one, comma-separated
  BagSource(const std::string &paths, const BagTopics &topics) : threads((size_t)std::max(1, topics.threads)) {
    std::stringstream ss(paths);
    bool have[3] = {false, false, false};
    for (std::string p; std::getline(ss, p, ',');) {
      auto f = std::make_shared<File>();
      f->fd = ::open(p.c_str(), O_RDONLY);
      struct stat st;
      if (f->fd < 0 || fstat(f->fd, &st) != 0) l3d::bag::fail("cannot open " + p);
      f->size = (uint64_t)st.st_size;
      uint64_t at;
      uint32_t len;
      const uint64_t index = l3d::bag::value<uint64_t>(f->head(13, at, len), "index_pos");
      if (index == 0 || index > f->size) l3d::bag::fail("no index (recording cut short?): " + p);
      const auto tail = f->read(index, f->size - index);
      l3d::bag::Cursor c{tail.data(), tail.data() + tail.size()};
      std::vector<std::pair<Chunk, std::vector<uint32_t>>> infos;
      while (c.p < c.end) {
        const auto m = l3d::bag::fields(c.block());
        l3d::bag::Cursor d = c.block();
        const uint8_t op = l3d::bag::value<uint8_t>(m, "op");
        if (op == 7) {
          const std::string t = m.at("topic");
          for (int k = 0; k < 3; ++k)
            if (t == (k == 2 ? topics.imu : topics.cam[k])) f->want[l3d::bag::value<uint32_t>(m, "conn")] = k, have[k] = true;
        } else if (op == 6) {
          const uint64_t t = l3d::bag::value<uint64_t>(m, "start_time");
          infos.push_back({{t << 32 | t >> 32, files.size(), l3d::bag::value<uint64_t>(m, "chunk_pos")}, {}});
          while (d.p < d.end) infos.back().second.push_back(d.get<uint32_t>()), d.get<uint32_t>();
        }
      }
      for (auto &i : infos)
        if (std::any_of(i.second.begin(), i.second.end(), [&](uint32_t id) { return f->want.count(id) > 0; })) chunks.push_back(i.first);
      files.push_back(f);
    }
    if (!have[0] || !have[1]) l3d::bag::fail("no images on " + topics.cam[have[0] ? 1 : 0]);
    std::stable_sort(chunks.begin(), chunks.end(), [](auto &a, auto &b) { return std::tie(a.start, a.file, a.pos) < std::tie(b.start, b.file, b.pos); });
  }
  bool next(RawRecord &r) {
    for (;;) {
      while (ahead.size() < threads && next_chunk < chunks.size()) {
        const Chunk &c = chunks[next_chunk++];
        ahead.push_back(std::async(std::launch::async, unpack, files[c.file], c.pos));
      }
      if (!waiting.empty() && (ahead.empty() || waiting.top().t < newest - 1.0)) {
        r = std::move(const_cast<RawRecord &>(waiting.top()));
        waiting.pop(), last = r.t;
        return true;
      }
      if (ahead.empty()) return false;
      auto got = ahead.front().get();
      ahead.pop_front();
      for (auto &g : got) {
        if (g.t < last) l3d::bag::fail("a message is more than 1 s late");
        g.order = arrival++, newest = std::max(newest, g.t);
        waiting.push(std::move(g));
      }
    }
  }
};
}  // namespace vs
