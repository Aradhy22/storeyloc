// Camera extrinsic convention helper shared by vo_bag_tool, vio_bag_tool and vio_node.
//
// Image data of the simulated RGB-D camera follows the OPTICAL convention (x right, y down, z forward). In the original
// recordings /tf_static base_link -> camera_link carries an identity rotation (Gazebo link axes: x forward, y left,
// z up), so the optical rotation R_link_opt must be applied on top of it. In the p3_trim bags the tf already carries the
// optical quaternion (-0.5, 0.5, -0.5, 0.5) and nothing must be added.
#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace storeyloc_vo
{

// Columns are the optical axes (x right, y down, z forward) expressed in camera_link axes.
inline Eigen::Matrix3d opticalFromLinkRotation()
{
  Eigen::Matrix3d R;
  R << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  return R;
}

enum class OpticalMode { kAuto, kApply, kNone };

inline OpticalMode parseOpticalMode(const std::string & s)
{
  if (s == "auto") {return OpticalMode::kAuto;}
  if (s == "apply" || s == "yes") {return OpticalMode::kApply;}
  if (s == "none" || s == "no") {return OpticalMode::kNone;}
  throw std::invalid_argument("optical mode must be auto|apply|none, got '" + s + "'");
}

struct CameraExtrinsic
{
  Eigen::Isometry3d T_base_link = Eigen::Isometry3d::Identity();     // tf as published
  Eigen::Isometry3d T_base_optical = Eigen::Isometry3d::Identity();  // what the pipeline uses
  bool optical_applied = false;
  std::string reason;
};

// Auto: apply R_link_opt iff the tf rotation is (numerically) identity.
inline CameraExtrinsic resolveCameraExtrinsic(const Eigen::Isometry3d & T_base_link, OpticalMode mode)
{
  CameraExtrinsic e;
  e.T_base_link = T_base_link;
  const double angle_rad = Eigen::AngleAxisd(Eigen::Quaterniond(T_base_link.linear()).normalized()).angle();
  const bool identity_rot = std::min(angle_rad, 2.0 * M_PI - angle_rad) < 1e-3;
  switch (mode) {
    case OpticalMode::kApply:
      e.optical_applied = true;
      e.reason = "forced: optical rotation R_link_opt applied";
      break;
    case OpticalMode::kNone:
      e.optical_applied = false;
      e.reason = "forced: tf used as is (assumed to already be the optical frame)";
      break;
    case OpticalMode::kAuto:
      e.optical_applied = identity_rot;
      e.reason = identity_rot ?
        "auto: tf rotation is identity (camera_link axes) -> optical rotation R_link_opt applied" :
        "auto: tf rotation is not identity (already optical) -> tf used as is";
      break;
  }
  Eigen::Isometry3d T_link_opt = Eigen::Isometry3d::Identity();
  if (e.optical_applied) {T_link_opt.linear() = opticalFromLinkRotation();}
  e.T_base_optical = T_base_link * T_link_opt;
  return e;
}

}  // namespace storeyloc_vo
