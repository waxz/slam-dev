// Image patches: taken from a keyframe, warped into the view that is predicted for the camera, aligned there.
#pragma once
#include <opencv2/imgproc.hpp>
#include <vector>
#include "camera.hpp"
namespace vs {
typedef std::vector<cv::Mat> Pyramid;  // 8 bit; level l is 2^-l the size, pixel u of level 0 is u / 2^l
inline Pyramid pyramid(const cv::Mat &im, int levels = 5) {
  Pyramid p{im};
  for (int l = 1; l < levels; ++l) {
    cv::Mat d;
    cv::pyrDown(p.back(), d);
    p.push_back(d);
  }
  return p;
}
inline bool sample(const cv::Mat &m, double x, double y, float &v) {
  const int ix = (int)std::floor(x), iy = (int)std::floor(y);
  if (ix < 0 || iy < 0 || ix + 1 >= m.cols || iy + 1 >= m.rows) return false;
  const float a = (float)(x - ix), b = (float)(y - iy);
  const uchar *p = m.ptr<uchar>(iy) + ix, *q = p + m.step;
  v = (1 - b) * ((1 - a) * p[0] + a * p[1]) + b * ((1 - a) * q[0] + a * q[1]);
  return true;
}

struct Patch {  // N x N template at one level of the current image, without its mean; ready for alignment
  static constexpr int N = 10, M = N * N;
  float t[M], gx[M], gy[M];  // the gradients without the parts that a change of brightness or contrast explains
  float norm = 0;            // length of t: contrast
  Eigen::Matrix2f Hi;
  bool ok = false;

  // From image `ref` around uv (level 0 pixels). A: change of the reference's pixels per pixel of the current image (level 0); L: level to search in.
  void cut(const Pyramid &ref, const Vec2 &uv, const Mat2 &A, int L) {
    ok = false, norm = 0;
    const double s = std::sqrt(std::abs(A.determinant())) * (1 << L);  // reference pixels per template pixel
    if (!(s > 0.05 && s < 100)) return;
    const int lr = std::min((int)ref.size() - 1, std::max(0, (int)std::lround(std::log2(s))));
    const double k = 1.0 / (1 << lr);
    const Mat2 B = A * ((1 << L) * k);
    const Vec2 c = uv * k;
    float w[(N + 2) * (N + 2)];
    for (int j = 0; j < N + 2; ++j)
      for (int i = 0; i < N + 2; ++i) {
        const Vec2 x = c + B * Vec2(i - 0.5 * (N + 1), j - 0.5 * (N + 1));
        if (!sample(ref[lr], x.x(), x.y(), w[j * (N + 2) + i])) return;
      }
    float m = 0, mx = 0, my = 0;
    for (int j = 0; j < N; ++j)
      for (int i = 0; i < N; ++i) {
        const float *q = w + (j + 1) * (N + 2) + i + 1;
        const int a = j * N + i;
        t[a] = q[0], gx[a] = 0.5f * (q[1] - q[-1]), gy[a] = 0.5f * (q[N + 2] - q[-(N + 2)]);
        m += t[a], mx += gx[a], my += gy[a];
      }
    m /= M, mx /= M, my /= M;
    float tt = 0, tx = 0, ty = 0;
    for (int a = 0; a < M; ++a) t[a] -= m, gx[a] -= mx, gy[a] -= my, tt += t[a] * t[a], tx += t[a] * gx[a], ty += t[a] * gy[a];
    norm = std::sqrt(tt);
    if (norm < 2.f * N) return;  // less than 2 grey values of contrast
    Eigen::Matrix2f H = Eigen::Matrix2f::Zero();
    for (int a = 0; a < M; ++a) {
      gx[a] -= tx / tt * t[a], gy[a] -= ty / tt * t[a];
      H(0, 0) += gx[a] * gx[a], H(0, 1) += gx[a] * gy[a], H(1, 1) += gy[a] * gy[a];
    }
    H(1, 0) = H(0, 1);
    const float tr = H.trace(), det = H.determinant(), small = 0.5f * (tr - std::sqrt(std::max(0.f, tr * tr - 4 * det)));
    if (small < 4.f * M * 0.25f) return;  // an edge or a flat place: it would slide
    Hi = H.inverse();
    ok = true;
  }
  // Correlation of the patch with image `cur` of level L at uv, without moving it; -2 outside.
  float score(const cv::Mat &cur, int L, const Vec2 &uv) const {
    const double k = 1.0 / (1 << L);
    const int ix = (int)std::lround(uv.x() * k - 0.5 * (N - 1)), iy = (int)std::lround(uv.y() * k - 0.5 * (N - 1));
    if (ix < 0 || iy < 0 || ix + N > cur.cols || iy + N > cur.rows) return -2;
    int m = 0, mm = 0;
    float vt = 0;
    for (int j = 0; j < N; ++j) {
      const uchar *p = cur.ptr<uchar>(iy + j) + ix;
      for (int i = 0; i < N; ++i) m += p[i], mm += p[i] * p[i], vt += p[i] * t[j * N + i];
    }
    const float vv = mm - (float)m * m / M;
    return vv < 1 ? -2 : vt / (std::sqrt(vv) * norm);
  }
  // Moves uv (level 0 pixels) until the patch fits image `cur` at level L. Returns the correlation (-1 .. 1), or -2 when it left the image or did not settle.
  float align(const cv::Mat &cur, int L, Vec2 &uv, int iterations = 12) const {
    const double k = 1.0 / (1 << L);
    Vec2 x = uv * k;
    const Vec2 x0 = x;
    float zncc = -2;
    for (int it = 0; it < iterations; ++it) {
      const double ox = x.x() - 0.5 * (N - 1), oy = x.y() - 0.5 * (N - 1);
      const int ix = (int)std::floor(ox), iy = (int)std::floor(oy);
      if (ix < 0 || iy < 0 || ix + N >= cur.cols || iy + N >= cur.rows) return -2;
      const float a = (float)(ox - ix), b = (float)(oy - iy), w00 = (1 - a) * (1 - b), w01 = a * (1 - b), w10 = (1 - a) * b, w11 = a * b;
      float v[M], m = 0;
      for (int j = 0; j < N; ++j) {
        const uchar *p = cur.ptr<uchar>(iy + j) + ix, *q = p + cur.step;
        for (int i = 0; i < N; ++i) m += v[j * N + i] = w00 * p[i] + w01 * p[i + 1] + w10 * q[i] + w11 * q[i + 1];
      }
      m /= M;
      float vv = 0, vt = 0;
      for (int i = 0; i < M; ++i) v[i] -= m, vv += v[i] * v[i], vt += v[i] * t[i];
      if (vv < 1) return -2;
      const float len = std::sqrt(vv), g = norm / len;
      zncc = vt / (len * norm);
      float bx = 0, by = 0;
      for (int i = 0; i < M; ++i) {
        const float e = g * v[i] - t[i];
        bx += gx[i] * e, by += gy[i] * e;
      }
      const Eigen::Vector2f d = Hi * Eigen::Vector2f(bx, by);
      if (!(std::abs(d.x()) < 4 && std::abs(d.y()) < 4)) return -2;
      x -= d.cast<double>();
      if ((x - x0).norm() > 7) return -2;  // farther than a patch can see
      if (d.squaredNorm() < 0.02f * 0.02f) {
        uv = x / k;
        return zncc;
      }
    }
    return -2;
  }
};
}  // namespace vs
