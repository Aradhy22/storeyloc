// Visual-inertial odometry pipeline: IMU + RGB-D visual-odometry relative poses through the robocentric ESKF.
// Pure Eigen (no ROS, no OpenCV); used by vio_node and vio_bag_tool.
//
// Frames
//   body  = IMU frame (the ESKF body). base = base_link, cam = OPTICAL camera frame (x right, y down, z forward).
//   odom  = gravity-aligned (z up) frame, yaw 0 of the IMU at initialisation, base_link positioned at the origin.
// VO input: T_prev_curr (x_prev = T_prev_curr * x_curr, optical frame) with the covariance in the VO ordering
//   [translation; rotation], right perturbation. It is converted to the ESKF convention [rotation; additive position in
//   the previous frame] (e = R_delta * rho), mapped to the body frame with sensorDeltaToBody (extrinsic T_body_cam).
//
// Reference-frame bookkeeping (matches storeyloc_vo::RgbdOdometry): the VO delta of a frame is relative to the VO's
// "anchor" frame = the last non-LOST frame (a LOST frame holds the pose), or the LOST frame on which the VO
// re-initialised its keyframe. The ESKF reference is therefore shifted on every non-LOST frame (also rejected/skipped
// ones), on re-initialisation frames and on chain starts, and NOT on other LOST frames: the next measurement then
// spans exactly [anchor, now] and the IMU bridges the gap.
#pragma once

#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "storeyloc_vio/eskf.hpp"

namespace storeyloc_vio
{

enum class VoQuality { kOk = 0, kDegraded = 1, kLost = 2 };
const char * toString(VoQuality q);
const char * toString(UpdateStatus s);

struct VioConfig
{
  // Static initialisation guarantees a still window: velocity prior std 0.02 m/s (EskfConfig default 0.1).
  VioConfig() {eskf.init_velocity_std = 0.02;}

  EskfConfig eskf;
  double init_window_s = 1.0;      // still window used for static initialisation
  double init_timeout_s = 15.0;    // IMU time (after the pipeline can initialise) without a still window -> failure
  double vo_cov_scale = 1.0;       // multiplies the VO covariance (tuned on dev data only)
  bool use_degraded = true;        // feed DEGRADED frames (their covariance already encodes the lost directions)
  double max_buffer_s = 30.0;      // IMU kept while waiting for VO frames
  // Causal moving average of the raw IMU over this window before the filter (0 = off). The simulator rig vibrates at
  // 50 Hz (+100 Hz harmonic) along x with 1-2 m/s^2 amplitude; interpolating such samples to camera stamps injects
  // errors the white-noise model does not cover. A 20 ms boxcar (4 samples at 200 Hz) nulls both frequencies exactly.
  // Samples are stamped at the mean time of the window (zero lag).
  double imu_avg_window_s = 0.0;   // off by default: no measurable effect on the dev recording (see eval notes)
  std::size_t max_pending_vo = 200;   // queued VO frames waiting for the IMU to reach their stamp
  bool freeze_biases = false;      // evaluation switch: bias estimation (practically) off

  // Named parameter sets. "default": generic. "sim_rig": the StoreyLoc simulator recordings: the gantry rig shakes along its travel
  // axis (accel x: broadband vibration, std 1.6 m/s^2 in c01 vs 0.03 modelled, ~0.11 m/s^2/sqrt(Hz) equivalent white density
  // = 55x the nominal 0.002), the VO covariance is conservative (median NEES 0.43 of 3), and the IMU bias is constant per
  // run (4 s init window, bias walk 2e-6, gyro-bias prior from the window statistics). Tuned on c01 (dev) only.
  // Returns false for an unknown name.
  bool applyProfile(const std::string & name);

  // Sets a named parameter (used by the tool's --param and by the node). Returns false if the name is unknown.
  bool set(const std::string & key, double value);
  static std::vector<std::string> keys();
  std::map<std::string, double> asMap() const;
};

struct Extrinsics
{
  Eigen::Isometry3d T_base_imu = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_base_cam = Eigen::Isometry3d::Identity();   // base -> OPTICAL camera frame
};

struct VoMeasurement
{
  double stamp = 0.0;
  VoQuality quality = VoQuality::kLost;
  // First frame of a VO chain (VO start or restart): there is no delta, the frame only becomes the reference.
  bool chain_start = false;
  // LOST frame on which the VO re-initialised its keyframe (the following delta is relative to this frame).
  bool reinitialized = false;
  Eigen::Isometry3d T_prev_curr = Eigen::Isometry3d::Identity();   // optical camera frame
  Matrix6d cov_prev_curr = Matrix6d::Identity() * 1e3;             // [translation; rotation], right perturbation
};

enum class PipelineState { kWaitingForInit, kRunning, kInitFailed };

struct VioOutput
{
  double stamp = 0.0;
  Eigen::Isometry3d T_odom_base = Eigen::Isometry3d::Identity();
  // [x y z roll pitch yaw] errors expressed in the odom axes (ROS Odometry convention), accumulated from the
  // covariances of the shifted deltas (+ the pending ESKF pose covariance), successive deltas treated as independent.
  Eigen::Matrix<double, 6, 6> cov_pose = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Vector3d v_odom = Eigen::Vector3d::Zero();   // base_link origin velocity in odom axes
  Eigen::Vector3d v_base = Eigen::Vector3d::Zero();   // in base_link axes
  Eigen::Vector3d omega_base = Eigen::Vector3d::Zero();   // bias-corrected gyro (base axes == imu axes if aligned)
  Eigen::Matrix3d cov_v_base = Eigen::Matrix3d::Zero();
  Eigen::Vector3d bias_gyro = Eigen::Vector3d::Zero();
  Eigen::Vector3d bias_accel = Eigen::Vector3d::Zero();
  Eigen::Vector3d sigma_bias_gyro = Eigen::Vector3d::Zero();
  Eigen::Vector3d sigma_bias_accel = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity_odom = Eigen::Vector3d::Zero();

  VoQuality vo_quality = VoQuality::kLost;
  bool chain_start = false;
  bool updated = false;           // VO measurement entered the filter
  bool gate_rejected = false;
  bool skipped_degraded = false;
  UpdateStatus update_status = UpdateStatus::kNotInitialized;
  double mahalanobis2 = 0.0;      // innovation chi^2 (6 dof) of the update, 0 if none
  Vector6d residual = Vector6d::Zero();   // innovation [rot rad; pos m] in the previous body frame (0 if no update attempted)
  bool shifted = false;           // reference frame moved with this frame
  double bridging_s = 0.0;        // time since the last frame that carried a measurement (or chain start)
  // Delta of the IMU body since the previous shift (valid if shifted): T_prevbody_newbody and its ESKF covariance
  // [rotation (local); translation (in the previous body frame)].
  Eigen::Isometry3d delta_body = Eigen::Isometry3d::Identity();
  Matrix6d delta_cov = Matrix6d::Zero();
};

// Composition of error covariances. C_old = [psi; e] (rotation and position errors, both in the outer-frame axes) of
// the pose T_old; delta (T_prevbody_newbody) with covariance Cd = [phi (local); e (previous-body axes)].
Matrix6d composePoseCov(const Matrix6d & C_old, const Eigen::Isometry3d & T_old, const Eigen::Isometry3d & delta,
  const Matrix6d & Cd);

// VO covariance [translation; rotation] (right perturbation) -> ESKF convention [rotation; position], R_delta = rotation
// of the VO delta (e = R_delta * rho).
Matrix6d voCovToEskf(const Matrix6d & cov_vo, const Eigen::Matrix3d & R_delta);

class VioPipeline
{
public:
  explicit VioPipeline(const VioConfig & cfg = VioConfig());

  // Must be called before the pipeline can initialise (may be called any time before that).
  void setExtrinsics(const Extrinsics & ex);
  bool hasExtrinsics() const {return have_extrinsics_;}

  void addImu(const ImuSample & imu);
  // Processed as soon as the IMU has reached the frame stamp, otherwise queued.
  void addVo(const VoMeasurement & m);

  // Outputs generated since the last call (one per processed VO frame).
  std::vector<VioOutput> takeOutputs();

  PipelineState state() const {return state_;}
  bool running() const {return state_ == PipelineState::kRunning;}
  const std::string & failureReason() const {return failure_;}
  const std::string & initSummary() const {return init_summary_;}
  const StaticInitResult & initResult() const {return init_result_;}
  double initTime() const {return init_time_;}
  const Eskf & filter() const {return eskf_;}
  const VioConfig & config() const {return cfg_;}
  std::size_t droppedVo() const {return dropped_vo_;}
  std::size_t pendingVo() const {return pending_.size();}
  std::size_t imuBuffered() const {return imu_.size();}

private:
  void tryInit();
  ImuSample averaged(const ImuSample & raw);
  void drain();
  void feedImuUntil(double t);
  void processVo(const VoMeasurement & m);
  VioOutput makeOutput(const VoMeasurement & m) const;

  VioConfig cfg_;
  Extrinsics ex_;
  Eigen::Isometry3d T_imu_cam_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_imu_base_ = Eigen::Isometry3d::Identity();
  bool have_extrinsics_{false};

  Eskf eskf_;
  PoseChain chain_;                 // T_odom_imu
  Matrix6d cov_chain_ = Matrix6d::Zero();   // [psi; e] in odom axes of chain_.pose()
  PipelineState state_{PipelineState::kWaitingForInit};
  std::string failure_, init_summary_;
  StaticInitResult init_result_;
  double anchor_stamp_{-1.0};       // stamp of the last shift (= ESKF reference time)
  double init_time_{-1.0};
  double init_wait_start_{-1.0};
  std::size_t init_attempt_counter_{0};

  std::deque<ImuSample> raw_;       // raw IMU samples inside the averaging window
  std::deque<ImuSample> imu_;       // not yet fed to the filter (running) / still-window candidates (init)
  double fed_until_{-1.0};          // filter has IMU up to this time
  ImuSample last_fed_;              // last sample fed (for interpolation at VO stamps)
  bool have_last_fed_{false};
  std::deque<VoMeasurement> pending_;
  std::vector<VioOutput> out_;
  bool have_reference_frame_{false};   // a VO frame was already used as reference after init
  double last_meas_stamp_{-1.0};
  std::size_t dropped_vo_{0};
};

}  // namespace storeyloc_vio
