// Visual keyframe database: per floor, per keyframe ORB descriptors + 3D points (floor frame) + BoW vector.
//
// File format "SLVDB" version 1 (little endian, host layout of the listed types):
//   char[8]  magic = "SLVDB001"
//   u32      version = 1
//   f64 x4   fx fy cx cy ;  i32 x2  width height
//   f64 x7   T_base_cam: x y z qx qy qz qw  (camera OPTICAL frame, z forward, in base_link)
//   u32      n_floors
//   per floor: i32 floor_id, u32 n_keyframes
//     per keyframe: u64 id, i64 stamp_ns, f64 match_dt_ms, f64 x7 T_floor_base (x y z qx qy qz qw),
//       u32 n_pts,
//       n_pts x 32 bytes ORB descriptor,
//       n_pts x 3 f32 point in the FLOOR frame (NaN = keypoint had no valid depth),
//       u32 n_bow, n_bow x (u32 word, f32 weight)
// The vocabulary that produced the BoW vectors lives next to it in vocabulary.bin (strataslam BowVocabulary).
#pragma once

#include <Eigen/Geometry>
#include <cstdint>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "strataslam/place_recognition/bow.hpp"

namespace storeyloc_reloc {

struct CameraModel {
  double fx = 0, fy = 0, cx = 0, cy = 0;
  int width = 0, height = 0;
  bool operator==(const CameraModel& o) const {
    return fx == o.fx && fy == o.fy && cx == o.cx && cy == o.cy && width == o.width && height == o.height;
  }
};

struct KeyframeVisual {
  uint64_t id = 0;
  int64_t stamp_ns = 0;
  double match_dt_ms = 0;          ///< |keyframe stamp - image stamp|
  Eigen::Isometry3d T_floor_base;  ///< base_link pose in the floor frame
  cv::Mat descriptors;             ///< N x 32, CV_8U
  std::vector<Eigen::Vector3f> points;  ///< floor-frame 3D point per descriptor, NaN if no depth
  strataslam::BowVector bow;
  size_t validPoints() const;
};

struct FloorDb {
  int floor_id = 0;
  std::vector<KeyframeVisual> keyframes;
};

struct VisualDb {
  static constexpr uint32_t kVersion = 1;
  CameraModel camera;
  Eigen::Isometry3d T_base_cam = Eigen::Isometry3d::Identity();
  std::vector<FloorDb> floors;

  bool save(const std::string& path, std::string* err = nullptr) const;
  static bool load(const std::string& path, VisualDb* out, std::string* err = nullptr);
  const FloorDb* floor(int id) const;
};

Eigen::Isometry3d poseFromXyzQuat(double x, double y, double z, double qx, double qy, double qz, double qw);

}  // namespace storeyloc_reloc
