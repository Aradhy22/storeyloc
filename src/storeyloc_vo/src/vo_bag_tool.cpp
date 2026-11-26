// Offline RGB-D visual odometry on a recorded bag (no ROS graph).
//   vo_bag_tool <bag_dir> <out_dir> [--start s --duration s] [--gt groundtruth.tum] [--optical auto|apply|none] [--base-frame base_link]
// start/duration are in sim seconds of the image header stamps (--duration without --start counts from the first processed frame: GT-covered if --gt is given).
// Writes vo_traj.tum, vo_stats.csv and meta.json (extrinsics actually used; read by eval_vo.py). Frames outside the ground-truth time range are skipped
// (the trajectory is anchored at the GT pose of the first processed frame).
#include <Eigen/Dense>
#include <opencv2/imgproc.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_cpp/converter_options.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>

#include "storeyloc_vo/camera_extrinsics.hpp"
#include "storeyloc_vo/rgbd_odometry.hpp"

namespace
{
using Iso = Eigen::Isometry3d;

struct GtPose { double t; Eigen::Vector3d p; Eigen::Quaterniond q; };

std::vector<GtPose> loadGt(const std::string & path)
{
  std::vector<GtPose> g;
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') {continue;}
    std::istringstream ss(line);
    double t, x, y, z, qx, qy, qz, qw;
    if (ss >> t >> x >> y >> z >> qx >> qy >> qz >> qw) {
      g.push_back({t, {x, y, z}, Eigen::Quaterniond(qw, qx, qy, qz).normalized()});
    }
  }
  return g;
}

bool gtAt(const std::vector<GtPose> & g, double t, Iso & T)
{
  if (g.size() < 2 || t < g.front().t || t > g.back().t) {return false;}
  size_t lo = 0, hi = g.size() - 1;
  while (hi - lo > 1) {
    const size_t mid = (lo + hi) / 2;
    (g[mid].t <= t ? lo : hi) = mid;
  }
  const double a = (t - g[lo].t) / std::max(1e-9, g[hi].t - g[lo].t);
  T = Iso::Identity();
  T.translation() = (1 - a) * g[lo].p + a * g[hi].p;
  T.linear() = g[lo].q.slerp(a, g[hi].q).toRotationMatrix();
  return true;
}

void writeTum(std::ofstream & f, double t, const Iso & T)
{
  const Eigen::Quaterniond q(T.linear());
  char buf[256];
  std::snprintf(buf, sizeof buf, "%.6f %.6f %.6f %.6f %.7f %.7f %.7f %.7f\n", t, T.translation().x(),
    T.translation().y(), T.translation().z(), q.x(), q.y(), q.z(), q.w());
  f << buf;
}

double stampSec(const builtin_interfaces::msg::Time & s) {return s.sec + 1e-9 * s.nanosec;}
int64_t stampNs(const builtin_interfaces::msg::Time & s) {return static_cast<int64_t>(s.sec) * 1000000000LL + s.nanosec;}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "usage: vo_bag_tool <bag_dir> <out_dir> [--start s --duration s] [--gt file.tum] [--optical auto|apply|none] [--no-optical]\n";
    return 2;
  }
  const std::string bag_dir = argv[1], out_dir = argv[2];
  double start = -1e18, duration = -1.0;
  std::string gt_path = (std::filesystem::path(bag_dir).parent_path() / "groundtruth.tum").string();
  std::string base_frame = "base_link";
  storeyloc_vo::OpticalMode optical_mode = storeyloc_vo::OpticalMode::kAuto;
  for (int i = 3; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--start" && i + 1 < argc) {start = std::stod(argv[++i]);}
    else if (a == "--duration" && i + 1 < argc) {duration = std::stod(argv[++i]);}
    else if (a == "--gt" && i + 1 < argc) {gt_path = argv[++i];}
    else if (a == "--base-frame" && i + 1 < argc) {base_frame = argv[++i];}
    else if (a == "--optical" && i + 1 < argc) {optical_mode = storeyloc_vo::parseOpticalMode(argv[++i]);}
    else if (a == "--no-optical") {optical_mode = storeyloc_vo::OpticalMode::kNone;}
    else {std::cerr << "unknown arg " << a << "\n"; return 2;}
  }
  std::filesystem::create_directories(out_dir);

  std::vector<GtPose> gt;
  if (std::filesystem::exists(gt_path)) {gt = loadGt(gt_path);}
  std::cout << "ground truth: " << (gt.empty() ? std::string("none (identity start)") : gt_path + " (" + std::to_string(gt.size()) + " poses)") << "\n";

  rosbag2_cpp::readers::SequentialReader reader;
  rosbag2_storage::StorageOptions so;
  so.uri = bag_dir;
  so.storage_id = "mcap";
  rosbag2_cpp::ConverterOptions co;
  co.input_serialization_format = "cdr";
  co.output_serialization_format = "cdr";
  reader.open(so, co);
  rosbag2_storage::StorageFilter filt;
  filt.topics = {"/rgbd/image", "/rgbd/depth_image", "/rgbd/camera_info", "/tf_static"};
  reader.set_filter(filt);

  rclcpp::Serialization<sensor_msgs::msg::Image> ser_img;
  rclcpp::Serialization<sensor_msgs::msg::CameraInfo> ser_ci;
  rclcpp::Serialization<tf2_msgs::msg::TFMessage> ser_tf;

  Iso T_b_link = Iso::Identity(), T_b_c = Iso::Identity();
  storeyloc_vo::CameraExtrinsic cam_ex;
  bool have_tf = false, have_K = false;
  storeyloc_vo::Intrinsics K;
  std::unique_ptr<storeyloc_vo::RgbdOdometry> vo;

  std::map<int64_t, sensor_msgs::msg::Image> rgb_pending, depth_pending;
  std::ofstream f_traj(out_dir + "/vo_traj.tum"), f_stats(out_dir + "/vo_stats.csv");
  f_stats << "stamp,status,inliers,ratio,ms,matches,features,keyframe,reinit,rms_px,sigma_t_m,depth_consist,cells,geo_degeneracy,c00,c01,c02,c11,c12,c22,sig_med_px,sigma_t_max\n";

  Iso T_w_b0 = Iso::Identity();
  bool anchored = false;
  size_t n_frames = 0, n_skipped = 0, n_ok = 0, n_deg = 0, n_lost = 0;
  double total_ms = 0;

  auto process = [&](const sensor_msgs::msg::Image & rgb, const sensor_msgs::msg::Image & dep) {
      const double t = stampSec(rgb.header.stamp);
      if (t < start || (duration >= 0 && start >= -1e17 && t > start + duration)) {return;}
      Iso Tgt;
      if (!gt.empty() && !gtAt(gt, t, Tgt)) {++n_skipped; return;}
      // --duration without --start counts from the first processed frame (GT-covered if a GT is given)
      if (duration >= 0 && start < -1e17) {start = t;}
      if (!anchored) {
        T_w_b0 = gt.empty() ? Iso::Identity() : Tgt;
        anchored = true;
      }
      if (rgb.encoding != "rgb8" && rgb.encoding != "bgr8" && rgb.encoding != "mono8") {
        throw std::runtime_error("unsupported rgb encoding " + rgb.encoding);
      }
      if (dep.encoding != "32FC1") {throw std::runtime_error("unsupported depth encoding " + dep.encoding);}
      cv::Mat gray;
      const int ch = rgb.encoding == "mono8" ? 1 : 3;
      cv::Mat img(static_cast<int>(rgb.height), static_cast<int>(rgb.width), ch == 1 ? CV_8UC1 : CV_8UC3,
        const_cast<uint8_t *>(rgb.data.data()), rgb.step);
      if (ch == 1) {gray = img.clone();}
      else {cv::cvtColor(img, gray, rgb.encoding == "rgb8" ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);}
      cv::Mat d(static_cast<int>(dep.height), static_cast<int>(dep.width), CV_32FC1,
        const_cast<uint8_t *>(dep.data.data()), dep.step);

      const auto t0 = std::chrono::steady_clock::now();
      const storeyloc_vo::Result r = vo->track(gray, d.clone(), t);
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      total_ms += ms;
      ++n_frames;
      (r.status == storeyloc_vo::Status::OK ? n_ok : r.status == storeyloc_vo::Status::DEGRADED ? n_deg : n_lost)++;

      const Iso T_w_b = T_w_b0 * T_b_c * r.T_origin_curr * T_b_c.inverse();
      writeTum(f_traj, t, T_w_b);
      char buf[512];
      std::snprintf(buf, sizeof buf, "%.6f,%s,%d,%.4f,%.2f,%d,%d,%d,%d,%.3f,%.5f,%.3f,%d,%.5f,%.4e,%.4e,%.4e,%.4e,%.4e,%.4e,%.3f,%.4f\n", t, storeyloc_vo::toString(r.status),
        r.inliers, r.inlier_ratio, ms, r.n_matches, r.n_features, r.new_keyframe ? 1 : 0, r.reinitialized ? 1 : 0,
        r.rms_px, std::sqrt(std::max(0.0, r.cov_prev_curr.topLeftCorner<3, 3>().trace())), r.depth_consistency, r.cells, r.geo_degeneracy, r.cov_prev_curr(0, 0), r.cov_prev_curr(0, 1),
        r.cov_prev_curr(0, 2), r.cov_prev_curr(1, 1), r.cov_prev_curr(1, 2), r.cov_prev_curr(2, 2), r.median_sigma_px, r.sigma_t_max);
      f_stats << buf;
    };

  while (reader.has_next()) {
    auto msg = reader.read_next();
    rclcpp::SerializedMessage sm(*msg->serialized_data);
    if (msg->topic_name == "/tf_static") {
      tf2_msgs::msg::TFMessage tf;
      ser_tf.deserialize_message(&sm, &tf);
      for (const auto & x : tf.transforms) {
        if (x.header.frame_id == base_frame && x.child_frame_id == "camera_link") {
          T_b_link = Iso::Identity();
          T_b_link.translation() = Eigen::Vector3d(x.transform.translation.x, x.transform.translation.y, x.transform.translation.z);
          T_b_link.linear() = Eigen::Quaterniond(x.transform.rotation.w, x.transform.rotation.x, x.transform.rotation.y,
              x.transform.rotation.z).normalized().toRotationMatrix();
          cam_ex = storeyloc_vo::resolveCameraExtrinsic(T_b_link, optical_mode);
          T_b_c = cam_ex.T_base_optical;
          have_tf = true;
          std::cout << "base->camera_link t=(" << T_b_link.translation().transpose() << ")  " << cam_ex.reason << "\n";
        }
      }
    } else if (msg->topic_name == "/rgbd/camera_info") {
      if (have_K) {continue;}
      sensor_msgs::msg::CameraInfo ci;
      ser_ci.deserialize_message(&sm, &ci);
      K.fx = ci.k[0]; K.fy = ci.k[4]; K.cx = ci.k[2]; K.cy = ci.k[5];
      have_K = true;
      std::cout << "intrinsics fx=" << K.fx << " fy=" << K.fy << " cx=" << K.cx << " cy=" << K.cy << "\n";
      vo = std::make_unique<storeyloc_vo::RgbdOdometry>(K);
    } else {
      if (!have_tf || !have_K) {continue;}
      sensor_msgs::msg::Image im;
      rclcpp::Serialization<sensor_msgs::msg::Image> ser;
      ser.deserialize_message(&sm, &im);
      const int64_t key = stampNs(im.header.stamp);
      const bool is_rgb = msg->topic_name == "/rgbd/image";
      auto & mine = is_rgb ? rgb_pending : depth_pending;
      auto & other = is_rgb ? depth_pending : rgb_pending;
      auto it = other.find(key);
      if (it != other.end()) {
        process(is_rgb ? im : it->second, is_rgb ? it->second : im);
        other.erase(it);
        // drop stale unmatched entries
        for (auto * m : {&rgb_pending, &depth_pending}) {
          while (!m->empty() && m->begin()->first < key - 1000000000LL) {m->erase(m->begin());}
        }
      } else {
        mine[key] = std::move(im);
      }
    }
  }
  {
    std::ofstream m(out_dir + "/meta.json");
    m.precision(12);
    auto mat = [&](const Iso & T) {
        std::ostringstream ss;
        ss.precision(12);
        ss << "[";
        for (int r = 0; r < 4; ++r) {
          ss << (r ? ", [" : "[");
          for (int c = 0; c < 4; ++c) {ss << (c ? ", " : "") << T.matrix()(r, c);}
          ss << "]";
        }
        ss << "]";
        return ss.str();
      };
    m << "{\n  \"tool\": \"vo_bag_tool\",\n  \"base_frame\": \"" << base_frame << "\",\n";
    m << "  \"T_base_camera_link\": " << mat(cam_ex.T_base_link) << ",\n";
    m << "  \"T_base_camera_optical\": " << mat(cam_ex.T_base_optical) << ",\n";
    m << "  \"optical_rotation_applied\": " << (cam_ex.optical_applied ? "true" : "false") << ",\n";
    m << "  \"optical_reason\": \"" << cam_ex.reason << "\",\n";
    m << "  \"intrinsics\": {\"fx\": " << K.fx << ", \"fy\": " << K.fy << ", \"cx\": " << K.cx << ", \"cy\": " << K.cy << "}\n}\n";
  }
  if (n_frames == 0) {std::cerr << "no frames processed\n"; return 1;}
  std::printf("frames=%zu (skipped outside GT range: %zu)  OK=%zu (%.1f%%)  DEGRADED=%zu (%.1f%%)  LOST=%zu (%.1f%%)  mean %.2f ms/frame\n",
    n_frames, n_skipped, n_ok, 100.0 * n_ok / n_frames, n_deg, 100.0 * n_deg / n_frames, n_lost, 100.0 * n_lost / n_frames,
    total_ms / n_frames);
  return 0;
}
