// Static 3-D k-d tree with k-nearest-neighbour search (no external dependency).
#pragma once
#include <algorithm>
#include <numeric>

#include "types.hpp"

namespace l3d {
class KdTree {
public:
  void build(const Cloud *pts) {
    pts_ = pts;
    idx_.resize(pts->size());
    std::iota(idx_.begin(), idx_.end(), 0);
    nodes_.clear();
    if (!pts->empty())
      build_rec(0, (int)pts->size());
    sorted_.resize(idx_.size()); // points in leaf order: a leaf scan reads one
                                 // contiguous block
    for (size_t i = 0; i < idx_.size(); ++i)
      sorted_[i] = (*pts_)[idx_[i]];
  }
  bool empty() const { return !pts_ || pts_->empty(); }
  // Up to k neighbours with squared distance < maxd2, ascending. Returns the
  // number found.
  int knn(const Vec3 &q, int k, double maxd2, int *out_idx,
          double *out_d2) const {
    int n = 0;
    if (empty())
      return 0;
    search(0, q, k, maxd2, out_idx, out_d2, n);
    return n;
  }

private:
  struct Node {
    int begin, end, left = -1, right = -1, axis = 0;
    double split = 0;
  };
  const Cloud *pts_ = nullptr;
  std::vector<int> idx_;
  std::vector<Vec3> sorted_;
  std::vector<Node> nodes_;
  static constexpr int kLeaf = 8;

  int build_rec(int b, int e) {
    const int id = (int)nodes_.size();
    nodes_.push_back({b, e});
    if (e - b <= kLeaf)
      return id;
    Vec3 lo = Vec3::Constant(1e300), hi = Vec3::Constant(-1e300);
    for (int i = b; i < e; ++i) {
      lo = lo.cwiseMin((*pts_)[idx_[i]]);
      hi = hi.cwiseMax((*pts_)[idx_[i]]);
    }
    int ax;
    (hi - lo).maxCoeff(&ax);
    const int m = (b + e) / 2;
    std::nth_element(
        idx_.begin() + b, idx_.begin() + m, idx_.begin() + e,
        [&](int a, int c) { return (*pts_)[a][ax] < (*pts_)[c][ax]; });
    const double split = (*pts_)[idx_[m]][ax];
    const int l = build_rec(b, m), r = build_rec(m, e);
    nodes_[id].axis = ax;
    nodes_[id].split = split;
    nodes_[id].left = l;
    nodes_[id].right = r;
    return id;
  }
  void insert(double d2, int i, int k, double maxd2, int *oi, double *od,
              int &n) const {
    (void)maxd2;
    int p = n < k ? n++ : k - 1;
    while (p > 0 && od[p - 1] > d2) {
      od[p] = od[p - 1];
      oi[p] = oi[p - 1];
      --p;
    }
    od[p] = d2;
    oi[p] = i;
  }
  void search(int id, const Vec3 &q, int k, double maxd2, int *oi, double *od,
              int &n) const {
    const Node &nd = nodes_[id];
    if (nd.left < 0) {
      for (int i = nd.begin; i < nd.end; ++i) {
        const double d2 = (q - sorted_[i]).squaredNorm();
        if (d2 < maxd2 && (n < k || d2 < od[n - 1]))
          insert(d2, idx_[i], k, maxd2, oi, od, n);
      }
      return;
    }
    const double diff = q[nd.axis] - nd.split;
    const int near = diff < 0 ? nd.left : nd.right,
              far = diff < 0 ? nd.right : nd.left;
    search(near, q, k, maxd2, oi, od, n);
    const double lim = n < k ? maxd2 : std::min(maxd2, od[n - 1]);
    if (diff * diff < lim)
      search(far, q, k, maxd2, oi, od, n);
  }
};
} // namespace l3d
