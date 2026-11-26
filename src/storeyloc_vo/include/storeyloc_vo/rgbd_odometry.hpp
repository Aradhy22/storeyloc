// RGB-D visual odometry: grid-bucketed ORB + depth lookup + PnP-RANSAC, frame-to-keyframe tracking.
// Pure OpenCV + Eigen (no ROS). All poses are in the *optical* camera frame (x right, y down, z forward).
#pragma once

#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include <memory>
#include <vector>

namespace storeyloc_vo
{

using Matrix6d = Eigen::Matrix<double, 6, 6>;

struct Intrinsics
{
  double fx = 554.38, fy = 554.38, cx = 320.0, cy = 240.0;
};

enum class Status { OK = 0, DEGRADED = 1, LOST = 2 };
const char * toString(Status s);

struct Params
{
  // --- features
  int orb_max_features = 5000;     // raw ORB cap before bucketing
  int orb_fast_threshold = 5;
  int grid_cols = 8, grid_rows = 6;
  int max_per_cell = 40;           // bucketing: strongest N keypoints per cell
  // --- depth validity
  double depth_min = 0.15, depth_max = 9.5;   // [m]; sensor clip is 0.1..10 m
  double depth_edge_ratio = 0.05;  // reject if |2nd difference of 1/z at +-2 px| > ratio * (1/z)  (discontinuity)
  // --- matching
  float match_ratio = 0.8f;        // Lowe ratio on Hamming distance
  int match_max_dist = 80;         // absolute Hamming limit
  // --- PnP
  double reproj_thresh_px = 3.0;   // RANSAC threshold (isotropic); the final inlier test is a Mahalanobis gate of the same size
  double huber_k = 2.0;            // Huber threshold [sigma] of the anisotropic refinement
  int ransac_iters = 300;
  double ransac_conf = 0.999;
  int min_pnp_points = 12;
  // --- status thresholds (inliers = RANSAC inliers after refinement; ratio = inliers / matches). The inlier counts were
  //     set after looking at s01 (healthy textured frames have >= ~150 inliers; the grey corridor gives 45-80 "perfect" matches).

  int ok_min_inliers = 100;
  double ok_min_ratio = 0.40;
  int degraded_min_inliers = 60;
  double degraded_min_ratio = 0.25;
  // geometric (depth) consistency of the PnP solution: the kf point moved into the current frame must have the depth the
  // sensor measures at the matched pixel. Catches appearance-only matches (static image artefacts, textureless scenes).
  double depth_consist_abs = 0.05, depth_consist_rel = 0.03;   // tolerance = abs + rel * z  [m]
  double ok_min_depth_consistency = 0.75;
  double degraded_min_depth_consistency = 0.50;  // below this the frame is LOST
  // pose conditioning: number of occupied cells of the (grid_cols x grid_rows) grid among the inliers
  int ok_min_cells = 8;
  int degraded_min_cells = 4;
  // --- keyframe policy
  int kf_min_points = 60;          // min valid keypoints for a frame to become keyframe
  int kf_inliers_below = 150;      // new keyframe when inliers drop below min(this, kf_inlier_fraction * keyframe points).
  double kf_inlier_fraction = 0.5; // The relative term stops a sparse scene (e.g. 80 keyframe points) from replacing the keyframe
                                   // every frame: with sub-pixel parallax per frame (ORB keypoints are integer-pixel) that
                                   // chains zero-motion estimates (observed in the bare corridor).
  double kf_trans = 0.30;          // [m] parallax proxy: translation w.r.t. keyframe
  double kf_rot_deg = 10.0;        // rotation w.r.t. keyframe
  int lost_reinit_frames = 3;      // consecutive LOST frames before the keyframe is re-initialised on the current frame
  // --- covariance
  double sigma_px = 1.0;           // floor for the per-match pixel sigma (and prior used to scale by the residual rms)
  // Per-keypoint anisotropic localisation information from the COARSE structure tensor (Gaussian-smoothed image,
  // box-summed; eigenvalues l1 >= l2, edge normal n): Lambda_i = (n n^T + rho t t^T) / sigma_px^2 with
  // rho = l2/l1 (<= 1), or min_tangent_trust when l2/l1 < edge_ratio. Only the component of image motion across an edge is trusted fully;
  // the component along it is trusted in proportion to how corner-like the patch is (the aperture problem). Points on
  // a straight edge (e.g. the floor/wall junction of a bare corridor, whose pixel pattern is invariant under motion
  // along it) therefore carry ~no information about translation along the corridor, although they match perfectly.
  // Per-match pixel covariance = 0.5 (Lambda_cur^-1 + Lambda_kf^-1); pose information = sum J^T Sigma_i^-1 J.
  // Patches with l2/l1 < edge_ratio are treated as pure edges (rho = min_tangent_trust): without the dead zone the many
  // tiny along-edge informations of hundreds of edge points would add up to a fake constraint.
  double edge_ratio = 0.02;
  double min_tangent_trust = 1e-4;
  double tensor_blur_sigma = 2.0;  // [px] smoothing before the structure tensor
  int tensor_window = 15;          // [px] summation window
  // Translation observability gate on the PnP covariance of T_kf_curr: sigma_t_max = sqrt(largest eigenvalue of the
  // 3x3 translational covariance block) [m]. Larger than ok -> at most DEGRADED; larger than degraded -> LOST.
  double ok_max_sigma_t = 0.05;
  double degraded_max_sigma_t = 0.25;
};

struct Result
{
  double stamp = 0.0;
  Status status = Status::LOST;
  Eigen::Isometry3d T_prev_curr = Eigen::Isometry3d::Identity();   // camera frame: x_prev = T_prev_curr * x_curr
  Eigen::Isometry3d T_kf_curr = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_origin_curr = Eigen::Isometry3d::Identity(); // chained from the first frame (held while LOST)
  int n_features = 0;     // bucketed keypoints with valid depth in the current frame
  int n_matches = 0;      // matches that passed ratio + mutual check
  int inliers = 0;
  double inlier_ratio = 0.0;   // inliers / n_matches
  double rms_px = 0.0;         // reprojection RMS over inliers
  double depth_consistency = 0.0;  // fraction of inliers whose measured depth agrees with the PnP-predicted depth
  double median_sigma_px = 0.0;    // median over inliers of the worst-direction pixel sigma sqrt(lambda_max(Sigma_i)) (aperture/texture quality)
  double sigma_t_max = 0.0;        // sqrt(largest eigenvalue of the translational block of the raw PnP covariance) [m]
  int cells = 0;               // occupied grid cells among the inliers (spatial spread)
  double geo_degeneracy = 1.0; // lambda_min / lambda_max of sum(n n^T) over inlier surface normals: ~0 = translation along
                               // one direction is not constrained by the observed geometry (e.g. a bare corridor)
  bool new_keyframe = false;   // current frame became the keyframe
  bool reinitialized = false;  // keyframe re-initialised after tracking loss: chain continuity is a HOLD, not a measurement
  // Covariance of the relative pose, ordering [translation(3), rotation(3)], right (body) perturbation, metres/radians.
  // cov_kf_curr = s^2 (J^T J)^-1 over PnP inliers, J = reprojection Jacobian w.r.t. a left perturbation of T_curr_kf,
  // s = max(sigma_px, rms_px) (documented heuristic: residual-scaled, ignores depth noise and match correlation), then
  // multiplied by max(1, ok_min_inliers/inliers)^2 and by 4 when DEGRADED (reprojection residuals are over-confident when
  // few matches survive: observed in the textureless corridor, where a handful of image-fixed matches fit perfectly).
  // cov_prev_curr = cov_kf_curr + Ad * cov_kf_prev * Ad^T (treats the two as independent: conservative).
  // When LOST both are set to a large diagonal (1e3).
  Matrix6d cov_kf_curr = Matrix6d::Identity() * 1e3;
  Matrix6d cov_prev_curr = Matrix6d::Identity() * 1e3;
};

class RgbdOdometry
{
public:
  RgbdOdometry(const Intrinsics & K, const Params & p = Params());

  // gray: CV_8UC1; depth: CV_32FC1 in metres (same size). Returns the per-frame result.
  Result track(const cv::Mat & gray, const cv::Mat & depth, double stamp);

  void reset();
  const Params & params() const {return p_;}

private:
  struct Frame
  {
    std::vector<cv::Point2f> pts;     // pixel coords
    std::vector<cv::Point3f> xyz;     // camera-frame 3D from depth
    std::vector<cv::Point3f> nrm;     // unit surface normal from the +-2 px depth neighbours (camera frame)
    std::vector<Eigen::Matrix2d> info; // per-keypoint 2x2 pixel information matrix [1/px^2] (structure-tensor Cramer-Rao bound)
    cv::Mat desc;                     // CV_8U, rows = pts.size()
  };

  Frame extract(const cv::Mat & gray, const cv::Mat & depth) const;
  void match(const Frame & cur, std::vector<int> & kf_idx, std::vector<int> & cur_idx) const;
  Eigen::Isometry3d refineWeighted(const std::vector<cv::Point3f> & X, const std::vector<cv::Point2f> & x,
    const std::vector<Eigen::Matrix2d> & Linfo, const std::vector<int> & idx, Eigen::Isometry3d T) const;
  Matrix6d covariance(const std::vector<cv::Point3f> & X, const std::vector<Eigen::Matrix2d> & Linfo,
    const std::vector<int> & inl, const Eigen::Isometry3d & T_cur_kf, double rms) const;
  void setKeyframe(Frame && f, const Eigen::Isometry3d & T_origin_curr);

  Intrinsics K_;
  Params p_;
  cv::Mat Kmat_;
  cv::Ptr<cv::ORB> orb_;
  cv::Ptr<cv::DescriptorMatcher> matcher_;

  Frame kf_;
  bool have_kf_ = false;
  Eigen::Isometry3d T_origin_kf_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_origin_prev_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_kf_prev_ = Eigen::Isometry3d::Identity();
  Matrix6d cov_kf_prev_ = Matrix6d::Zero();
  bool started_ = false;
  int lost_count_ = 0;
};

}  // namespace storeyloc_vo
