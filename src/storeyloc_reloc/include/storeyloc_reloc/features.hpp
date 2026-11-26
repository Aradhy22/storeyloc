#pragma once
#include <opencv2/core.hpp>
#include <vector>
#include <Eigen/Geometry>
#include "storeyloc_reloc/visual_db.hpp"

namespace storeyloc_reloc {

struct OrbParams {
  int target = 1000;        ///< keypoints kept after bucketing
  int detect_pool = 3000;   ///< ORB detector nfeatures (pool before bucketing)
  int fast_threshold = 10;
  int grid_cols = 10, grid_rows = 8;
  int per_cell = 25;
};

/// ORB detect (grid bucketed) + describe. `rgb` is rgb8 (or gray CV_8U).
void extractOrb(const cv::Mat& rgb, const OrbParams& p, std::vector<cv::KeyPoint>* kps, cv::Mat* desc);

std::vector<strataslam::Descriptor> toDescriptors(const cv::Mat& desc);

/// Depth (z, metres, CV_32FC1) at a keypoint, or NaN when invalid / at a depth edge.
float validDepthAt(const cv::Mat& depth, const cv::KeyPoint& kp, float min_d = 0.3f, float max_d = 12.f);

/// Back-project a pixel with depth into the camera optical frame.
Eigen::Vector3d backproject(const CameraModel& cam, double u, double v, double z);

}  // namespace storeyloc_reloc
