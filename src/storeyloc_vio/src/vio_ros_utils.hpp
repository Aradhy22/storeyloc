// Internal helpers shared by vio_node and vio_bag_tool: message conversion and the VO -> pipeline adapter.
#pragma once

#include <Eigen/Dense>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/transform.hpp>

#include <memory>
#include <stdexcept>
#include <string>

#include "storeyloc_vio/vio_pipeline.hpp"
#include "storeyloc_vo/rgbd_odometry.hpp"

namespace storeyloc_vio
{

inline double stampSec(const builtin_interfaces::msg::Time & s) {return s.sec + 1e-9 * s.nanosec;}

inline Eigen::Isometry3d toIso(const geometry_msgs::msg::Transform & t)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(t.translation.x, t.translation.y, t.translation.z);
  T.linear() = Eigen::Quaterniond(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z).normalized().toRotationMatrix();
  return T;
}

// rgb8 / bgr8 / mono8 -> CV_8UC1 (deep copy).
inline cv::Mat toGray(const sensor_msgs::msg::Image & rgb)
{
  if (rgb.encoding != "rgb8" && rgb.encoding != "bgr8" && rgb.encoding != "mono8") {
    throw std::runtime_error("unsupported rgb encoding " + rgb.encoding);
  }
  const int ch = rgb.encoding == "mono8" ? 1 : 3;
  cv::Mat img(static_cast<int>(rgb.height), static_cast<int>(rgb.width), ch == 1 ? CV_8UC1 : CV_8UC3,
    const_cast<uint8_t *>(rgb.data.data()), rgb.step);
  if (ch == 1) {return img.clone();}
  cv::Mat gray;
  cv::cvtColor(img, gray, rgb.encoding == "rgb8" ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
  return gray;
}

// 32FC1 metres (deep copy); 16UC1 millimetres is converted.
inline cv::Mat toDepthMeters(const sensor_msgs::msg::Image & dep)
{
  if (dep.encoding == "32FC1") {
    return cv::Mat(static_cast<int>(dep.height), static_cast<int>(dep.width), CV_32FC1,
             const_cast<uint8_t *>(dep.data.data()), dep.step).clone();
  }
  if (dep.encoding == "16UC1") {
    cv::Mat d16(static_cast<int>(dep.height), static_cast<int>(dep.width), CV_16UC1,
      const_cast<uint8_t *>(dep.data.data()), dep.step);
    cv::Mat d32;
    d16.convertTo(d32, CV_32FC1, 0.001);
    return d32;
  }
  throw std::runtime_error("unsupported depth encoding " + dep.encoding);
}

// Wraps the RGB-D VO and converts its per-frame result to the pipeline's measurement.
class VoAdapter
{
public:
  explicit VoAdapter(const storeyloc_vo::Intrinsics & K, const storeyloc_vo::Params & p = storeyloc_vo::Params())
  : vo_(K, p) {}

  VoMeasurement process(const cv::Mat & gray, const cv::Mat & depth, double stamp)
  {
    last_ = vo_.track(gray, depth, stamp);
    VoMeasurement m;
    m.stamp = stamp;
    m.quality = last_.status == storeyloc_vo::Status::OK ? VoQuality::kOk :
      last_.status == storeyloc_vo::Status::DEGRADED ? VoQuality::kDegraded : VoQuality::kLost;
    // The first frame of a chain creates the keyframe: OK, no matches, zero covariance. Not a measurement.
    m.chain_start = last_.status == storeyloc_vo::Status::OK && last_.n_matches == 0;
    m.reinitialized = last_.reinitialized;
    m.T_prev_curr = last_.T_prev_curr;
    m.cov_prev_curr = last_.cov_prev_curr;
    return m;
  }

  // Camera outage: the VO chain is broken, the next frame starts a new chain.
  void restart() {vo_.reset();}
  const storeyloc_vo::Result & last() const {return last_;}

private:
  storeyloc_vo::RgbdOdometry vo_;
  storeyloc_vo::Result last_;
};

}  // namespace storeyloc_vio
