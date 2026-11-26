// Relocalization by a small search: score candidate base poses around seeds by how well one LiDAR scan fits a
// floor's map (3D distance field built from the map points), refine the best few by local pattern search, and accept
// only an unambiguous, good fit. ROS-free.
#pragma once

#include <Eigen/Geometry>
#include <string>
#include <vector>

namespace storeyloc
{

/// Euclidean distance field (approximate, 3x3x3 chamfer) of a point cloud on a regular grid.
class DistanceField
{
public:
  /// cell [m]; maximum distance stored `max_dist` (beyond: max_dist). Cells are grown if the grid would exceed max_cells.
  void build(const std::vector<Eigen::Vector3d> & pts, double cell, double max_dist, size_t max_cells = 12000000);
  /// Distance to the nearest map point (nearest-cell lookup; max_dist outside the grid).
  double at(const Eigen::Vector3d & p) const;
  bool empty() const {return d_.empty();}
  double cell() const {return cell_;}
  double maxDist() const {return max_;}
  /// Extent of the grid in metres (the map's bounding box plus max_dist on each side).
  void bounds(Eigen::Vector3d * lo, Eigen::Vector3d * hi) const
  {
    *lo = origin_;
    *hi = origin_ + Eigen::Vector3d(nx_ * cell_, ny_ * cell_, nz_ * cell_);
  }

private:
  Eigen::Vector3d origin_{0, 0, 0};
  int nx_{0}, ny_{0}, nz_{0};
  double cell_{0.1}, max_{1.0};
  std::vector<float> d_;
};

struct SearchParams
{
  double radius{3.0};           ///< xy search radius around each seed [m]
  double step{0.5};             ///< xy grid step [m]
  double yaw_range{M_PI / 4};   ///< +- yaw around each seed [rad]
  double yaw_step{M_PI / 12};   ///< rad
  double voxel{0.25};           ///< scan voxel [m]
  double min_range{0.6}, max_range{15.0};
  size_t max_points{400};
  double lidar_z{0.3};          ///< lidar height above base [m]
  double clip{0.6};             ///< per-point error clip for the cost [m]
  double inlier_dist{0.2};
  int refine_n{5};              ///< number of distinct coarse candidates refined
  double nms_dist{0.75}, nms_yaw{20.0 * M_PI / 180.0};
  double max_cost{1e9};         ///< accept only if the mean (clipped) point-to-map distance is at most this [m]
  double min_inlier{0.5};       ///< accept only if at least this fraction of the scan points is within inlier_dist
  double ambiguity_ratio{1.3};  ///< best cost must be this much better than the best refined candidate far from it
  double far_dist{1.0}, far_yaw{20.0 * M_PI / 180.0};
  /// "far" thresholds of the ambiguity guard for externally supplied candidates (searchPoseGlobal `candidates`): a competitor
  /// farther than this (m) or this much yaw away from the refined candidate that fits comparably rejects it.
  double cand_far_dist{0.6}, cand_far_yaw{20.0 * M_PI / 180.0};
  double flat_shift{0.6};       ///< ScanScorer::refine: shift [m] along the body axes used for the degeneracy (flatness) test
};

struct Seed
{
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};  ///< base pose in the floor frame (x, y, z, yaw used)
  std::string label;
};

struct SearchResult
{
  bool ok{false};
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  double cost{0}, inlier{0}, far_cost{-1};
  size_t n_candidates{0};
  std::string why;   ///< "ok" or the reason for rejecting
};

/// Scan = points in the LiDAR frame (any density; subsampled internally). `radius` overrides params.radius if > 0.
SearchResult searchPose(const DistanceField & df, const std::vector<Eigen::Vector3d> & scan_lidar,
  const std::vector<Seed> & seeds, const SearchParams & p, double radius = -1.0);

/// Whole-floor search: coarse grid over the entire distance field (xy step `step`, full 360 deg yaw at `yaw_step`) at
/// base height `base_z`, then the same refinement and the same acceptance/ambiguity tests as searchPose.
///
/// Optional `candidates` (e.g. camera relocalization results, base poses in the floor frame): each is refined locally
/// (pattern search from the candidate) and judged with the SAME strict acceptance ceilings (min_inlier, max_cost) and the
/// SAME ambiguity guard as the grid result, where the "far" competitors are the refined whole-floor candidates more than
/// cand_far_dist / cand_far_yaw away from the refined candidate (a look-alike place that fits comparably rejects the candidate).
/// The grid is built once and shared. One SearchResult per candidate is returned in `candidate_results`.
SearchResult searchPoseGlobal(const DistanceField & df, const std::vector<Eigen::Vector3d> & scan_lidar, double base_z,
  const SearchParams & p, double step = 0.75, double yaw_step = M_PI / 12,
  const std::vector<Eigen::Isometry3d> * candidates = nullptr, std::vector<SearchResult> * candidate_results = nullptr);

/// Fit of one scan (points in the LiDAR frame) at base pose `pose` (x, y, z, yaw used): the same mean clipped point-to-map
/// distance / inlier fraction as the search reports. Returns false if the scan has too few points.
bool scorePose(const DistanceField & df, const std::vector<Eigen::Vector3d> & scan_lidar, const Eigen::Isometry3d & pose,
  const SearchParams & p, double * cost, double * inlier);

/// Result of scoring / refining one base pose on one scan.
struct Refined
{
  bool ok{false};
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  double cost{0}, inlier{0};
  /// Degeneracy test: over both body axes (forward, lateral), the smaller of the two cost increases when the pose is shifted by
  /// +-flat_shift along that axis, minimised over the two axes [m]. Small (a few mm) = the fit is flat along an axis (featureless
  /// corridor: sliding along it costs almost nothing), so the pose along that axis is not determined by this scan.
  double flat_delta{1e9};
};

/// One scan prepared once (voxel filter, range filter, cap, base-frame shift) and scored / searched many times, e.g. by
/// hypothesis tracking. The DistanceField must outlive the scorer.
class ScanScorer
{
public:
  ScanScorer(const DistanceField & df, const std::vector<Eigen::Vector3d> & scan_lidar, const SearchParams & p);
  bool valid() const {return valid_;}
  /// Fit at `pose` (no refinement).
  bool score(const Eigen::Isometry3d & pose, double * cost, double * inlier) const;
  /// Bounded local refinement (pattern search that never leaves `radius` m / `yaw_range` rad / 0.1 m in z of `start`) + flatness.
  Refined refine(const Eigen::Isometry3d & start, double radius, double yaw_range) const;
  /// Whole-floor coarse grid, then refinement of the best `n` distinct (NMS) candidates; sorted by cost. No acceptance tests.
  std::vector<Refined> gridCandidates(double base_z, double step, double yaw_step, int n) const;
  /// Local grid around each seed (like searchPose) then refinement of the best `n` distinct candidates; sorted by cost.
  std::vector<Refined> localCandidates(const std::vector<Seed> & seeds, double radius, double yaw_range, int n) const;

private:
  Refined finish(double x, double y, double z, double yaw, double cost) const;
  const DistanceField & df_;
  SearchParams p_;
  std::vector<Eigen::Vector3d> pts_;
  bool valid_{false};
};

/// Binary PCD (FIELDS x y z [...], all F32) -> points voxel-downsampled to `voxel` (<= 0: off). Throws std::runtime_error.
std::vector<Eigen::Vector3d> loadPcdXYZ(const std::string & path, double voxel = 0.1);

/// Voxel-downsample + range filter + cap the number of points (uniform stride).
std::vector<Eigen::Vector3d> prepareScan(const std::vector<Eigen::Vector3d> & raw, const SearchParams & p);

}  // namespace storeyloc
