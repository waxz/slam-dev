// Finding an old place by its looks: binary descriptors (ORB's) of each keyframe in hash tables, no vocabulary. Theory: cookbook chapter 18.
#pragma once
#include <opencv2/features2d.hpp>
#include <unordered_map>
#include "camera.hpp"
namespace vs {
struct Looks {  // of one image
  std::vector<Vec2> u;
  cv::Mat d;  // 32 bytes per corner
};
inline int differing(const uchar *a, const uchar *b) {
  int n = 0;
  for (int i = 0; i < 4; ++i) {
    uint64_t x, y;
    std::memcpy(&x, a + 8 * i, 8), std::memcpy(&y, b + 8 * i, 8);
    n += __builtin_popcountll(x ^ y);
  }
  return n;
}
// down: where gravity points, seen by the camera. Descriptors are turned to it: a tilted head does not matter, and upright and lying
// structures stay different.
inline Looks look(const cv::Mat &im, const Camera &cam, const Vec3 &down, int n = 800) {
  cv::Ptr<cv::ORB> orb = cv::ORB::create(n, 1.3f, 5, 16, 0, 2, cv::ORB::FAST_SCORE, 31, 12);
  std::vector<cv::KeyPoint> k;
  orb->detect(im, k);
  std::vector<cv::KeyPoint> q;
  for (cv::KeyPoint &p : k) {
    const Vec2 u(p.pt.x, p.pt.y);
    if (!cam.inside(u, 20)) continue;
    const Vec3 r = cam.ray(u);
    const Vec2 a = cam.project(r + 0.02 * down) - cam.project(r - 0.02 * down);
    if (!(a.norm() > 1e-3)) continue;
    p.angle = (float)(std::atan2(a.y(), a.x()) * 180 / M_PI);
    if (p.angle < 0) p.angle += 360;
    q.push_back(p);
  }
  Looks o;
  orb->compute(im, q, o.d);
  for (const cv::KeyPoint &p : q) o.u.emplace_back(p.pt.x, p.pt.y);
  return o;
}
// Corners that look alike in both, each the other's best and clearly better than the second.
inline std::vector<std::pair<int, int>> alike(const Looks &a, const Looks &b, int most = 60, double ratio = 0.85) {
  std::vector<int> best(a.u.size(), -1), back(b.u.size(), -1), dist(b.u.size(), 257);
  for (int i = 0; i < (int)a.u.size(); ++i) {
    int d1 = 257, d2 = 257;
    for (int j = 0; j < (int)b.u.size(); ++j) {
      const int d = differing(a.d.ptr(i), b.d.ptr(j));
      if (d < dist[j]) dist[j] = d, back[j] = i;
      if (d < d1) d2 = d1, d1 = d, best[i] = j;
      else if (d < d2) d2 = d;
    }
    if (d1 > most || d1 > ratio * d2) best[i] = -1;
  }
  std::vector<std::pair<int, int>> m;
  for (int i = 0; i < (int)a.u.size(); ++i)
    if (best[i] >= 0 && back[best[i]] == i) m.emplace_back(i, best[i]);
  return m;
}
class Places {  // which image has corners like these? Equal in one of six 16-bit pieces, then few differing bits in all 256
public:
  std::vector<Looks> all;
  void add(const Looks &l) {
    const int id = (int)all.size();
    all.push_back(l);
    for (int i = 0; i < l.d.rows; ++i)
      for (int t = 0; t < T; ++t) table[t][key(l.d.ptr(i), t)].emplace_back(id, i);
  }
  void drop(int id) {  // forget an image
    Looks &l = all[id];
    for (int i = 0; i < l.d.rows; ++i)
      for (int t = 0; t < T; ++t) {
        const auto b = table[t].find(key(l.d.ptr(i), t));
        if (b == table[t].end()) continue;
        auto &v = b->second;
        v.erase(std::remove_if(v.begin(), v.end(), [&](auto &q) { return q.first == id; }), v.end());
        if (v.empty()) table[t].erase(b);
      }
    l = Looks();
  }
  // Images before `before`, by the number of corners that look alike, with their neighbours' help; best first.
  std::vector<std::pair<int, int>> find(const Looks &l, int before, int most = 45) const {
    std::vector<int> votes(std::max(0, before), 0), stamp(votes.size(), -1);
    for (int i = 0; i < l.d.rows; ++i)
      for (int t = 0; t < T; ++t) {
        const auto b = table[t].find(key(l.d.ptr(i), t));
        if (b == table[t].end() || b->second.size() > 400) continue;  // a piece that everything has says nothing
        for (auto &[id, j] : b->second)
          if (id < before && stamp[id] != i && differing(l.d.ptr(i), all[id].d.ptr(j)) <= most) stamp[id] = i, ++votes[id];
      }
    std::vector<std::pair<int, int>> o;  // (votes, image), only the best of a neighbourhood
    for (int k = 0; k < (int)votes.size(); ++k) {
      bool top = votes[k] > 0;
      for (int j = std::max(0, k - 3); j <= std::min((int)votes.size() - 1, k + 3); ++j) top &= votes[j] < votes[k] || (votes[j] == votes[k] && j >= k);
      if (top) o.emplace_back(votes[k], k);
    }
    std::sort(o.begin(), o.end(), [](auto &a, auto &b) { return a.first != b.first ? a.first > b.first : a.second < b.second; });
    return o;
  }

private:
  static constexpr int T = 6;
  static int key(const uchar *d, int t) { return d[5 * t] | d[5 * t + 3] << 8; }
  std::unordered_map<int, std::vector<std::pair<int, int>>> table[T];
};
}  // namespace vs
