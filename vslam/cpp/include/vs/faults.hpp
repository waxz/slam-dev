// Damage on purpose: what cameras and cables do in the field, put into a recording. Used by tools/faults.py.
#pragma once
#include <opencv2/imgproc.hpp>
#include "recording.hpp"
namespace vs {
struct Fault {
  std::string kind;  // see hurt()
  double from = 0, len = 0;  // s after the first image
  mutable cv::Mat kept[2];
  static Fault parse(const std::string &s) {  // KIND:FROM:LENGTH
    const size_t a = s.find(':'), b = s.find(':', a + 1);
    if (a == std::string::npos || b == std::string::npos) throw std::runtime_error("a fault is KIND:FROM:LENGTH");
    return {s.substr(0, a), std::stod(s.substr(a + 1, b - a - 1)), std::stod(s.substr(b + 1)), {}};
  }
  // Changes the record; false: the images never arrived. Its IMU samples stay in r.
  bool hurt(Record &r, double t0) const {
    const double t = r.t - t0;
    const bool on = t >= from && t < from + len;
    if (kind == "freeze") {  // the driver sends the same pair again and again
      if (!on || kept[0].empty()) kept[0] = r.im[0].clone(), kept[1] = r.im[1].clone();
      else r.im[0] = kept[0].clone(), r.im[1] = kept[1].clone();
      return true;
    }
    if (kind == "imu") {  // no IMU samples
      std::vector<Imu> q;
      for (const Imu &s : r.imu)
        if (!(s.t - t0 >= from && s.t - t0 < from + len)) q.push_back(s);
      r.imu = q;
      return true;
    }
    if (!on) return true;
    auto each = [&](auto f) { for (cv::Mat &m : r.im) if (!m.empty()) f(m); };
    if (kind == "drop") return false;
    if (kind == "half") return (long)std::lround(t * 30) % 2 == 0;           // every second pair is lost
    if (kind == "dark") each([](cv::Mat &m) { m = cv::Mat(m.size(), m.type(), cv::Scalar(4)); });
    else if (kind == "dim") each([](cv::Mat &m) { m = m * 0.15; });          // the light goes out, nearly
    else if (kind == "glare") each([](cv::Mat &m) { m = m * 4 + 60; });      // out of a door into the sun
    else if (kind == "blur") each([](cv::Mat &m) { cv::blur(m, m, cv::Size(25, 3)); });
    else if (kind == "noise") each([&](cv::Mat &m) { cv::Mat n(m.size(), CV_16S), q; cv::theRNG().state = 1 + (uint64_t)(r.t * 1000); cv::randn(n, 0, 25); m.convertTo(q, CV_16S); q += n; q.convertTo(m, CV_8U); });
    else if (kind == "left" || kind == "right") { cv::Mat &m = r.im[kind == "right" ? 0 : 1]; m = cv::Mat(m.size(), m.type(), cv::Scalar(0)); }  // one camera dead; camera 0 is the right one of our rig
    else if (kind == "hand") each([](cv::Mat &m) { cv::rectangle(m, cv::Rect(0, 0, m.cols * 2 / 3, m.rows), cv::Scalar(20), -1); });  // two thirds covered
    else throw std::runtime_error("no such fault: " + kind);
    return true;
  }
};
}  // namespace vs
