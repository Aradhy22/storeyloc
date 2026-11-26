#pragma once
#include <Eigen/Geometry>
#include <memory>
#include <opencv2/core.hpp>
#include <string>
#include <unordered_map>
#include <vector>

#include "storeyloc_reloc/features.hpp"
#include "storeyloc_reloc/visual_db.hpp"

namespace storeyloc_reloc {

struct PnpParams {
  double ratio = 0.8;         ///< Lowe ratio on Hamming distance
  int min_matches = 12;
  double reproj_px = 3.0;
  int ransac_iterations = 400;
  double depth_tol_rel = 0.1;  ///< inlier depth-consistency: |z_pred - z_meas| < rel*z + abs
  double depth_tol_abs = 0.1;
};

struct PnpResult {
  bool ok = false;
  Eigen::Isometry3d T_floor_cam = Eigen::Isometry3d::Identity();  ///< camera optical frame in the floor frame
  int matches = 0;
  int inliers = 0;
  double depth_consistency = -1;  ///< fraction of inliers (with query depth) whose depth agrees; -1 if no depth
};

/// Match query descriptors to a keyframe's (descriptor, 3D point) set, solvePnPRansac + LM refinement.
/// `db_desc`/`db_pts` hold only keypoints with valid 3D points. `qdepth` (optional, CV_32FC1) is used for the
/// depth-consistency check of the inliers.
PnpResult estimatePose(const std::vector<cv::KeyPoint>& qkps, const cv::Mat& qdesc, const cv::Mat& db_desc,
                       const std::vector<cv::Point3f>& db_pts, const CameraModel& cam, const cv::Mat& qdepth,
                       const PnpParams& params);

struct RelocParams {
  int top_k = 10;                 ///< BoW candidates verified per floor
  double min_bow_score = 0.0;
  int min_inliers = 30;           ///< accept threshold
  double min_depth_consistency = 0.5;
  double ambiguity_ratio = 0.8;   ///< same-floor distinct second place with inliers >= ratio*best => reject
  double distinct_dist_m = 1.0;   ///< poses farther apart than this are "distinct places"
  bool reject_cross_floor_ambiguity = false;  ///< all-floors mode: also reject when another floor ties
  PnpParams pnp;
  OrbParams orb;
};


struct CandidateInfo {
  int floor_id;
  uint64_t keyframe;
  double bow_score;
  int matches, inliers;
  Eigen::Vector3d kf_position;       ///< keyframe base position in its floor frame
  Eigen::Vector3d result_position;   ///< PnP base position in the floor frame (valid if inliers > 0)
};

struct RelocResult {
  bool valid = false;            ///< false = "no result" (weak evidence); never a guessed pose
  std::string reason;            ///< why there is no result (or "ok")
  int floor_id = -1;
  Eigen::Isometry3d T_floor_base = Eigen::Isometry3d::Identity();  ///< base_link in the floor frame
  int inliers = 0;
  int matches = 0;
  double depth_consistency = -1;
  double confidence = 0;         ///< clamp(inliers/100) * depth_consistency * (0.5 if ambiguous)
  uint64_t best_keyframe = 0;
  double best_bow_score = 0;
  double second_bow_score = 0;   ///< best BoW score among candidates at a distinct place (>3 m from the best one / other floor)
  int second_inliers = 0;        ///< best verified inlier count at a distinct pose (same floor or another)
  int second_inliers_other_floor = 0;
  bool ambiguous = false;        ///< a distinct place verified with >= ambiguity_ratio * best inliers
  bool floor_ambiguous = false;  ///< another floor verified with >= ambiguity_ratio * best inliers
  int candidates_verified = 0;
  std::vector<CandidateInfo> candidate_info;  ///< every verified BoW candidate (diagnostics)
  int n_keypoints = 0;
  // Best verified candidate even when rejected (for diagnostics / threshold sweeps).
  int raw_floor_id = -1;
  Eigen::Isometry3d raw_T_floor_base = Eigen::Isometry3d::Identity();
};

class VisualRelocalizer {
 public:
  VisualRelocalizer(VisualDb db, std::shared_ptr<const strataslam::BowVocabulary> vocab, RelocParams params = {});
  /// Loads <dir>/visual_db.bin and <dir>/vocabulary.bin.
  static std::unique_ptr<VisualRelocalizer> load(const std::string& dir, const RelocParams& params,
                                                 std::string* err);

  /// rgb: rgb8 CV_8UC3 (or gray CV_8U); depth: CV_32FC1 metres (may be empty); floor_id < 0 = search all floors.
  RelocResult query(const cv::Mat& rgb, const cv::Mat& depth, int floor_id) const;

  const VisualDb& db() const { return db_; }
  RelocParams& params() { return params_; }

 private:
  struct Compact {
    cv::Mat desc;
    std::vector<cv::Point3f> pts;
  };
  struct FloorIndex {
    int floor_id;
    std::unique_ptr<strataslam::BowDatabase> bow;
    std::unordered_map<uint64_t, size_t> kf_index;  // keyframe id -> index in FloorDb::keyframes
    std::vector<Compact> compact;
  };
  VisualDb db_;
  std::shared_ptr<const strataslam::BowVocabulary> vocab_;
  RelocParams params_;
  std::vector<FloorIndex> index_;
};

}  // namespace storeyloc_reloc
