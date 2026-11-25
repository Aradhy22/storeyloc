// ROS-free loader for StrataSLAM saved maps (format_version 1).
// Frames (docs/data_format.md): keyframes.csv poses and floor_cloud.pcd are in the FLOOR frame;
// metadata.yaml `placement` (L53-58) and fused/floor_transforms.yaml (L28) are T_map_floor (yaw, x, y, z).
#pragma once

#include <Eigen/Geometry>
#include <cstdint>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <string>
#include <vector>

namespace storeyloc
{

enum class FrameSource { Fused, Placement, FloorLocal };

FrameSource parseFrameSource(const std::string & s);  // throws std::invalid_argument
std::string toString(FrameSource f);

struct Keyframe
{
  int id{0};
  int64_t stamp_ns{0};
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};  // in the common map frame
};

struct Transition
{
  std::string type;
  int from{0}, to{0};
  int kf_before{0}, kf_after{0};
  bool has_delta_z{false};
  double delta_z{0.0};
};

struct Floor
{
  int index{0};  // position in manifest
  int id{0};     // floor_id from manifest
  std::string dir;
  Eigen::Isometry3d T_map_floor{Eigen::Isometry3d::Identity()};
  std::vector<Keyframe> keyframes;
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud{new pcl::PointCloud<pcl::PointXYZI>};
  double z_min{0}, z_max{0};   // of cloud, in the map frame
  double height{0};            // mean keyframe z in the map frame
  // Connectivity filter (LoadOptions::min_component_keyframes). Components are taken over the odometry and
  // loop edges of edges.csv; weak `bridge` edges (between sessions) do not connect.
  int n_components{1};                  // of the floor's keyframe graph before filtering (1 if no edges.csv)
  std::vector<int> dropped_keyframes;   // ids of keyframes removed with their points
};

struct LoadOptions
{
  FrameSource frame_source{FrameSource::Fused};
  double voxel_leaf{0.1};  // <= 0 disables
  // Per floor keep the largest connected group of keyframes and drop every other group with fewer than this many
  // keyframes (their points are removed: the floor cloud is rebuilt from the kept keyframes' clouds/<id>.pcd).
  // 0 disables. Needs edges.csv, clouds/ (cloud_frame: base); otherwise the floor is left as is, with a warning.
  int min_component_keyframes{20};
};

class StrataMap
{
public:
  // Throws std::runtime_error with a descriptive message (bad version, missing files, ...).
  static StrataMap load(const std::string & map_dir, const LoadOptions & opts = {});

  const std::vector<Floor> & floors() const {return floors_;}
  const std::vector<Transition> & transitions() const {return transitions_;}
  int formatVersion() const {return format_version_;}
  // Frame actually used (fused falls back to placement, placement to floor_local when data is missing).
  FrameSource effectiveFrameSource() const {return effective_;}
  const std::string & warnings() const {return warnings_;}

private:
  std::vector<Floor> floors_;
  std::vector<Transition> transitions_;
  int format_version_{0};
  FrameSource effective_{FrameSource::FloorLocal};
  std::string warnings_;
};

pcl::PointCloud<pcl::PointXYZI>::Ptr voxelDownsample(
  const pcl::PointCloud<pcl::PointXYZI> & in, double leaf);
pcl::PointCloud<pcl::PointXYZI>::Ptr cropZ(
  const pcl::PointCloud<pcl::PointXYZI> & in, double z_lo, double z_hi);

}  // namespace storeyloc
