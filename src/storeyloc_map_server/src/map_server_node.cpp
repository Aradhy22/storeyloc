#include <geometry_msgs/msg/pose_array.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <iomanip>
#include <thread>
#include <sstream>

#include "storeyloc_map_server/strataslam_map.hpp"

class MapServer : public rclcpp::Node
{
public:
  MapServer()
  : Node("map_server")
  {
    const auto map_dir = declare_parameter<std::string>("map_dir", "");
    const auto fs_name = declare_parameter<std::string>("frame_source", "fused");
    initial_floor_ = declare_parameter<int>("initial_floor", 0);
    const double voxel = declare_parameter<double>("voxel_leaf", 0.1);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    crop_z_margin_ = declare_parameter<double>("crop_z_margin", -1.0);  // < 0: off
    export_path_ = declare_parameter<std::string>("export_pcd_path", "");

    storeyloc::LoadOptions opts;
    opts.frame_source = storeyloc::parseFrameSource(fs_name);
    opts.voxel_leaf = voxel;
    opts.min_component_keyframes = declare_parameter<int>("min_component_keyframes", 20);  // 0: off
    map_ = storeyloc::StrataMap::load(map_dir, opts);
    if (!map_.warnings().empty()) {RCLCPP_WARN(get_logger(), "%s", map_.warnings().c_str());}
    RCLCPP_INFO(get_logger(), "Loaded %zu floors from %s (frame_source=%s)",
      map_.floors().size(), map_dir.c_str(), storeyloc::toString(map_.effectiveFrameSource()).c_str());

    for (const auto & f : map_.floors()) {
      RCLCPP_INFO(get_logger(), "floor %d: %zu keyframes kept, %zu dropped (disconnected groups), %d component(s)",
        f.index, f.keyframes.size(), f.dropped_keyframes.size(), f.n_components);
    }
    const auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/map", latched);
    info_pub_ = create_publisher<std_msgs::msg::String>("/map/floor_info", latched);
    kf_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("/map/keyframes", latched);
    select_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/map/select_floor", 10,
      [this](std_msgs::msg::Int32::ConstSharedPtr m) {selectFloor(m->data);});

    publishKeyframes();
    if (!selectFloor(initial_floor_)) {
      throw std::runtime_error("initial_floor out of range");
    }
  }

private:
  void publishKeyframes()
  {
    geometry_msgs::msg::PoseArray pa;
    pa.header.frame_id = map_frame_;
    pa.header.stamp = now();
    for (const auto & f : map_.floors()) {
      for (const auto & k : f.keyframes) {
        geometry_msgs::msg::Pose p;
        p.position.x = k.pose.translation().x();
        p.position.y = k.pose.translation().y();
        p.position.z = k.pose.translation().z();
        const Eigen::Quaterniond q(k.pose.rotation());
        p.orientation.x = q.x(); p.orientation.y = q.y();
        p.orientation.z = q.z(); p.orientation.w = q.w();
        pa.poses.push_back(p);
      }
    }
    kf_pub_->publish(pa);
  }

  bool selectFloor(int idx)
  {
    if (idx < 0 || idx >= static_cast<int>(map_.floors().size())) {
      RCLCPP_WARN(get_logger(), "select_floor %d out of range [0,%zu]", idx,
        map_.floors().size() - 1);
      return false;
    }
    const auto & f = map_.floors()[idx];
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud = f.cloud;
    double zmin = f.z_min, zmax = f.z_max;
    if (crop_z_margin_ >= 0.0) {
      // Floor z range = z extent of this floor's keyframes (map frame) +- margin.
      double klo = 1e18, khi = -1e18;
      for (const auto & k : f.keyframes) {
        klo = std::min(klo, k.pose.translation().z());
        khi = std::max(khi, k.pose.translation().z());
      }
      if (khi >= klo) {
        cloud = storeyloc::cropZ(*f.cloud, klo - crop_z_margin_, khi + crop_z_margin_);
        zmin = klo - crop_z_margin_;
        zmax = khi + crop_z_margin_;
      }
    }
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*cloud, msg);
    msg.header.frame_id = map_frame_;
    msg.header.stamp = now();
    map_pub_->publish(msg);

    std::ostringstream js;
    js << std::setprecision(6) << "{\"floor\":" << f.index << ",\"floor_id\":" << f.id
       << ",\"n_floors\":" << map_.floors().size() << ",\"n_points\":" << cloud->size()
       << ",\"z_min\":" << zmin << ",\"z_max\":" << zmax << ",\"height\":" << f.height
       << ",\"keyframes\":" << f.keyframes.size()
       << ",\"dropped_keyframes\":" << f.dropped_keyframes.size()
       << ",\"components\":" << f.n_components << ",\"dropped_keyframe_ids\":[";
    for (size_t i = 0; i < f.dropped_keyframes.size(); ++i) {
      js << (i ? "," : "") << f.dropped_keyframes[i];
    }
    js << "],\"frame_source\":\""
       << storeyloc::toString(map_.effectiveFrameSource()) << "\",\"cropped\":"
       << (crop_z_margin_ >= 0.0 ? "true" : "false") << "}";
    std_msgs::msg::String s;
    s.data = js.str();
    info_pub_->publish(s);
    RCLCPP_INFO(get_logger(), "Published floor %d: %s", idx, s.data.c_str());

    if (!export_path_.empty()) {
      if (pcl::io::savePCDFileBinary(export_path_, *cloud) < 0) {
        RCLCPP_ERROR(get_logger(), "failed to write %s", export_path_.c_str());
      }
    }
    return true;
  }

  storeyloc::StrataMap map_;
  int initial_floor_{0};
  std::string map_frame_, export_path_;
  double crop_z_margin_{-1.0};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr info_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr kf_pub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr select_sub_;
};

// Shutdown guard. Earlier map_server processes were observed to ignore SIGINT/SIGTERM and had to be SIGKILLed
// (not reproducible in isolation, see docs). rclcpp's signal handler only flips rclcpp::ok(); if the main thread
// does not return from spin()/construction (e.g. blocked while a large latched map is being served/loaded), nothing
// else ends the process. This watchdog thread waits for rclcpp::ok() == false and, if main has not finished within
// `kGraceSec`, terminates the process (std::_Exit) so a SIGINT/SIGTERM always ends it quickly.
static std::atomic<bool> g_main_done{false};

static void shutdownWatchdog()
{
  constexpr double kGraceSec = 1.0;
  while (rclcpp::ok() && !g_main_done.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (g_main_done.load()) {return;}
  const auto t0 = std::chrono::steady_clock::now();
  while (!g_main_done.load()) {
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() > kGraceSec) {
      std::fprintf(stderr, "[map_server] shutdown requested but main did not return within %.1f s: forcing exit\n", kGraceSec);
      std::_Exit(0);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::thread watchdog(shutdownWatchdog);
  int rc = 0;
  try {
    auto node = std::make_shared<MapServer>();
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    exec.spin();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("map_server"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  g_main_done = true;
  watchdog.join();
  return rc;
}
