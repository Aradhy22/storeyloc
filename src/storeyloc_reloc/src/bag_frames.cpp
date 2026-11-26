#include "storeyloc_reloc/bag_frames.hpp"

#include <cstring>
#include <map>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace storeyloc_reloc {

namespace {
// CDR: 4-byte encapsulation header (byte 1 == 1 -> little endian), then Header.stamp {int32 sec, uint32 nanosec}.
bool headerStamp(const rcutils_uint8_array_t& b, int64_t* ns) {
  if (b.buffer_length < 12 || b.buffer[1] != 1) return false;
  int32_t sec;
  uint32_t nsec;
  std::memcpy(&sec, b.buffer + 4, 4);
  std::memcpy(&nsec, b.buffer + 8, 4);
  *ns = static_cast<int64_t>(sec) * 1000000000LL + nsec;
  return true;
}
}  // namespace

bool readFrames(const std::string& bag_dir, const std::function<bool(int64_t)>& want,
                const std::function<bool(const Frame&, const BagMeta&)>& on_frame, BagMeta* meta_out,
                ReadStats* stats, std::string* err) {
  BagMeta meta;
  ReadStats st;
  rosbag2_cpp::readers::SequentialReader reader;
  rosbag2_storage::StorageOptions so;
  so.uri = bag_dir;
  so.storage_id = "mcap";
  try {
    reader.open(so, rosbag2_cpp::ConverterOptions{"cdr", "cdr"});
  } catch (const std::exception& e) {
    if (err) *err = std::string("cannot open bag: ") + e.what();
    return false;
  }
  rosbag2_storage::StorageFilter filter;
  filter.topics = {"/rgbd/image", "/rgbd/depth_image", "/rgbd/camera_info", "/tf_static"};
  reader.set_filter(filter);

  rclcpp::Serialization<sensor_msgs::msg::Image> ser_img;
  rclcpp::Serialization<sensor_msgs::msg::CameraInfo> ser_info;
  rclcpp::Serialization<tf2_msgs::msg::TFMessage> ser_tf;
  std::map<int64_t, Frame> partial;  // stamp -> frame with rgb and/or depth
  std::map<int64_t, int> have;       // bit0 rgb, bit1 depth
  bool stop = false;

  while (reader.has_next() && !stop) {
    auto msg = reader.read_next();
    const std::string& topic = msg->topic_name;
    rclcpp::SerializedMessage sm(*msg->serialized_data);
    if (topic == "/tf_static") {
      tf2_msgs::msg::TFMessage m;
      ser_tf.deserialize_message(&sm, &m);
      for (const auto& t : m.transforms) {
        if (t.child_frame_id == "camera_link" && t.header.frame_id == "base_link") {
          meta.T_base_cam = poseFromXyzQuat(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z,
                                            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
                                            t.transform.rotation.w);
          meta.have_tf = true;
        }
      }
    } else if (topic == "/rgbd/camera_info") {
      if (meta.have_info) continue;
      sensor_msgs::msg::CameraInfo m;
      ser_info.deserialize_message(&sm, &m);
      meta.camera = {m.k[0], m.k[4], m.k[2], m.k[5], static_cast<int>(m.width), static_cast<int>(m.height)};
      meta.image_frame_id = m.header.frame_id;
      meta.have_info = true;
    } else {
      const bool is_rgb = topic == "/rgbd/image";
      int64_t stamp;
      if (!headerStamp(*msg->serialized_data, &stamp)) continue;
      (is_rgb ? st.rgb_msgs : st.depth_msgs)++;
      if (want && !want(stamp)) continue;
      sensor_msgs::msg::Image m;
      ser_img.deserialize_message(&sm, &m);
      cv::Mat mat;
      if (is_rgb) {
        if (m.encoding != "rgb8") continue;
        mat = cv::Mat(static_cast<int>(m.height), static_cast<int>(m.width), CV_8UC3, m.data.data(), m.step).clone();
      } else {
        if (m.encoding != "32FC1") continue;
        mat = cv::Mat(static_cast<int>(m.height), static_cast<int>(m.width), CV_32FC1, m.data.data(), m.step).clone();
      }
      Frame& f = partial[stamp];
      f.stamp_ns = stamp;
      (is_rgb ? f.rgb : f.depth) = mat;
      int& h = have[stamp];
      h |= is_rgb ? 1 : 2;
      if (h == 3) {
        ++st.frames;
        if (meta.complete()) {
          ++st.delivered;
          if (!on_frame(f, meta)) stop = true;
        }
        partial.erase(stamp);
        have.erase(stamp);
        // drop stale half-frames (older than 1 s)
        while (!partial.empty() && partial.begin()->first < stamp - 1000000000LL) {
          have.erase(partial.begin()->first);
          partial.erase(partial.begin());
        }
      }
    }
  }
  if (meta_out) *meta_out = meta;
  if (stats) *stats = st;
  return true;
}

}  // namespace storeyloc_reloc
