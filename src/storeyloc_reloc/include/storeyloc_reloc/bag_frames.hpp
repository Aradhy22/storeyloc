// Streams synchronised RGB-D frames (/rgbd/image + /rgbd/depth_image, matched by header stamp) from an mcap bag.
#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <functional>
#include <opencv2/core.hpp>
#include <string>

#include "storeyloc_reloc/visual_db.hpp"

namespace storeyloc_reloc {

struct BagMeta {
  CameraModel camera;
  Eigen::Isometry3d T_base_cam = Eigen::Isometry3d::Identity();  ///< /tf_static base_link -> camera_link (optical)
  std::string image_frame_id;
  bool have_info = false, have_tf = false;
  bool complete() const { return have_info && have_tf; }
};

struct Frame {
  int64_t stamp_ns = 0;
  cv::Mat rgb;    ///< CV_8UC3, rgb order
  cv::Mat depth;  ///< CV_32FC1 metres
};

struct ReadStats {
  size_t rgb_msgs = 0, depth_msgs = 0, frames = 0, delivered = 0;
};

/// `want(stamp_ns)` is evaluated on the header stamp before an image is decoded (cheap skip).
/// `on_frame` returns false to stop reading.
bool readFrames(const std::string& bag_dir, const std::function<bool(int64_t)>& want,
                const std::function<bool(const Frame&, const BagMeta&)>& on_frame, BagMeta* meta, ReadStats* stats,
                std::string* err);

}  // namespace storeyloc_reloc
