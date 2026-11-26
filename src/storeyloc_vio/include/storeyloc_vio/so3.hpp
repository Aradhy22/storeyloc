// Ported from Stereo-inertial-slam (MIT) commit 3dee4bc0db261bdeb069d9b0407f9c0a2e5e9839
// (include/so3.hpp). Changes: namespace renamed to storeyloc_vio, formatting only.
// See THIRD_PARTY_NOTICES.md.
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace storeyloc_vio
{
inline Eigen::Matrix3d skew(const Eigen::Vector3d & v)
{
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(),
    v.z(), 0.0, -v.x(),
    -v.y(), v.x(), 0.0;
  return m;
}

// Rotation vector (axis * angle) -> quaternion.
inline Eigen::Quaterniond so3Exp(const Eigen::Vector3d & rv)
{
  const double angle = rv.norm();
  if (angle < 1e-12) {
    return Eigen::Quaterniond(1.0, 0.5 * rv.x(), 0.5 * rv.y(), 0.5 * rv.z()).normalized();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, rv / angle));
}

// Quaternion -> rotation vector, angle in [0, pi].
inline Eigen::Vector3d so3Log(const Eigen::Quaterniond & q)
{
  const Eigen::AngleAxisd aa(q.normalized());
  double angle = aa.angle();
  Eigen::Vector3d axis = aa.axis();
  if (angle > EIGEN_PI) {
    angle = 2.0 * EIGEN_PI - angle;
    axis = -axis;
  }
  return axis * angle;
}
}  // namespace storeyloc_vio
