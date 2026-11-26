#include "storeyloc_reloc/features.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>

namespace storeyloc_reloc {

void extractOrb(const cv::Mat& rgb, const OrbParams& p, std::vector<cv::KeyPoint>* kps, cv::Mat* desc) {
  cv::Mat gray;
  if (rgb.channels() == 3) cv::cvtColor(rgb, gray, cv::COLOR_RGB2GRAY);
  else gray = rgb;
  thread_local cv::Ptr<cv::ORB> orb;
  thread_local int pool = -1, thr = -1;
  if (!orb || pool != p.detect_pool || thr != p.fast_threshold) {
    orb = cv::ORB::create(p.detect_pool, 1.2f, 8, 31, 0, 2, cv::ORB::HARRIS_SCORE, 31, p.fast_threshold);
    pool = p.detect_pool; thr = p.fast_threshold;
  }
  std::vector<cv::KeyPoint> raw;
  orb->detect(gray, raw);
  // Grid bucketing: at most per_cell strongest per cell, then the strongest `target` overall.
  const float cw = static_cast<float>(gray.cols) / p.grid_cols, ch = static_cast<float>(gray.rows) / p.grid_rows;
  std::vector<std::vector<int>> cells(static_cast<size_t>(p.grid_cols * p.grid_rows));
  for (size_t i = 0; i < raw.size(); ++i) {
    const int cx = std::min(p.grid_cols - 1, std::max(0, static_cast<int>(raw[i].pt.x / cw)));
    const int cy = std::min(p.grid_rows - 1, std::max(0, static_cast<int>(raw[i].pt.y / ch)));
    cells[static_cast<size_t>(cy * p.grid_cols + cx)].push_back(static_cast<int>(i));
  }
  std::vector<int> keep;
  for (auto& c : cells) {
    std::sort(c.begin(), c.end(), [&](int a, int b) { return raw[static_cast<size_t>(a)].response > raw[static_cast<size_t>(b)].response; });
    for (size_t j = 0; j < c.size() && j < static_cast<size_t>(p.per_cell); ++j) keep.push_back(c[j]);
  }
  std::sort(keep.begin(), keep.end(), [&](int a, int b) { return raw[static_cast<size_t>(a)].response > raw[static_cast<size_t>(b)].response; });
  if (keep.size() > static_cast<size_t>(p.target)) keep.resize(static_cast<size_t>(p.target));
  kps->clear();
  for (int i : keep) kps->push_back(raw[static_cast<size_t>(i)]);
  if (kps->empty()) { *desc = cv::Mat(0, 32, CV_8U); return; }
  orb->compute(gray, *kps, *desc);
  if (desc->empty()) *desc = cv::Mat(0, 32, CV_8U);
}

std::vector<strataslam::Descriptor> toDescriptors(const cv::Mat& desc) {
  std::vector<strataslam::Descriptor> out(static_cast<size_t>(desc.rows));
  for (int r = 0; r < desc.rows; ++r) std::copy(desc.ptr<uint8_t>(r), desc.ptr<uint8_t>(r) + 32, out[static_cast<size_t>(r)].begin());
  return out;
}

float validDepthAt(const cv::Mat& depth, const cv::KeyPoint& kp, float min_d, float max_d) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  if (depth.empty() || depth.type() != CV_32FC1) return nan;
  const int u = static_cast<int>(std::lround(kp.pt.x)), v = static_cast<int>(std::lround(kp.pt.y));
  const int m = 2;
  if (u < m || v < m || u >= depth.cols - m || v >= depth.rows - m) return nan;
  const float d = depth.at<float>(v, u);
  if (!std::isfinite(d) || d < min_d || d > max_d) return nan;
  // Reject depth edges (mixed pixels): the 4 neighbours at +-2 px must agree with the centre.
  const float nb[4] = {depth.at<float>(v, u - m), depth.at<float>(v, u + m), depth.at<float>(v - m, u), depth.at<float>(v + m, u)};
  const float tol = 0.05f * d + 0.03f;
  for (float x : nb)
    if (!std::isfinite(x) || std::fabs(x - d) > tol) return nan;
  return d;
}

Eigen::Vector3d backproject(const CameraModel& c, double u, double v, double z) {
  return Eigen::Vector3d((u - c.cx) / c.fx * z, (v - c.cy) / c.fy * z, z);
}

}  // namespace storeyloc_reloc
