// Ported from Stereo-inertial-slam (MIT) commit 3dee4bc0db261bdeb069d9b0407f9c0a2e5e9839
// (include/Estimator.hpp, src/Estimator.cpp). See THIRD_PARTY_NOTICES.md.
// Changes vs upstream:
//  - namespace storeyloc_vio, class Estimator -> Eskf, own ImuSample type;
//  - no std::cout: status structs and counters instead;
//  - every noise parameter / threshold lives in EskfConfig (no hard-coded constants);
//  - measurement covariance (6x6) is passed per update;
//  - specific force rotated with the mid-point orientation of each interval;
//  - |g| is not re-normalized at every shift (upstream does; it breaks consistency);
//  - ESKF reset Jacobian G = I - [dtheta/2]x applied after error injection (optional);
//  - initializeStatic() from a stationary IMU window (gravity + gyro bias, static check);
//  - shiftReferenceFrame() also returns the 6x6 covariance of the delta; PoseChain
//    chains the deltas into a gravity-aligned z-up world pose;
//  - timestamped relative-pose update (start time must match the reference frame time);
//  - helper to convert a sensor-frame delta to a body-frame delta (T_body_sensor);
//  - optional per-axis scale of the accelerometer noise density (accel_noise_axis_scale, default 1: no change).
#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include "storeyloc_vio/so3.hpp"

namespace storeyloc_vio
{
/*
  Robocentric error-state Kalman filter.

  The reference frame W is NOT a fixed world frame: it is the IMU/body frame at the
  last call of shiftReferenceFrame() (normally the previous measurement). After each
  measurement the estimated motion (R, p) is handed out and the reference moves to the
  current body frame (R = I, p = 0, velocity and gravity rotated along). Absolute pose
  and heading are unobservable from relative measurements, so they are not in the
  state; the absolute pose is the chain of the handed-out deltas (see PoseChain).

  Error state (18): [dtheta, dp, dv, dbg, dba, dg], true = nominal (+) error with
  q_true = q * Exp(dtheta) (local perturbation). Frames: W = reference, B = body (IMU).
  Measurements: relative pose of the body at t_to expressed in the body frame at t_from:
  rotation R_from_to, translation p_from_to expressed in the from frame.
  Covariance order of all 6x6 matrices: [rotation (rad, local/right perturbation);
  translation (m)].
*/
using CovarianceMatrix = Eigen::Matrix<double, 18, 18>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;

struct ImuSample
{
  double timestamp_s = 0.0;
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();   // rad/s, body frame
  Eigen::Vector3d accel = Eigen::Vector3d::Zero();  // m/s^2 specific force, body frame
};

struct EskfConfig
{
  // IMU noise, continuous-time densities (sigma per sqrt(Hz)); bias walk per sqrt(s).
  double gyro_noise_density = 2.0e-4;     // rad/s/sqrt(Hz)
  double accel_noise_density = 2.0e-3;    // m/s^2/sqrt(Hz)
  // Per-axis multiplier of accel_noise_density (body axes). Default 1. Lets a vibrating axis (e.g. the simulator rig
  // shakes along its travel axis) be down-weighted without discarding the clean axes.
  Eigen::Vector3d accel_noise_axis_scale = Eigen::Vector3d::Ones();
  double gyro_bias_walk = 2.0e-5;         // rad/s^2/sqrt(Hz)
  double accel_bias_walk = 3.0e-4;        // m/s^3/sqrt(Hz)

  // IMU dropouts (see handleImuGap): covariance inflation, gate skipped once.
  double max_gap_s = 0.25;
  double gap_rotation_std_rad = 0.2;
  double gap_velocity_std = 1.0;          // m/s
  bool skip_gate_after_gap = true;

  // Measurement gate: chi^2, 6 dof. 22.46 = 99.9 %.
  double chi2_gate = 22.46;

  // Tolerance between the update's start time and the reference-frame time.
  double reference_time_tolerance_s = 1e-3;

  // Apply the ESKF reset Jacobian after error injection.
  bool use_reset_jacobian = true;

  double gravity_magnitude = 9.81;
  // Re-normalize |g| to gravity_magnitude at every shift (upstream behaviour). Off by
  // default: it makes the filter overconfident (see Eskf::shiftReferenceFrame).
  bool renormalize_gravity = false;

  // Initial 1-sigma (pose part is exactly zero: the reference IS the current pose).
  double init_velocity_std = 0.1;         // m/s
  double init_gyro_bias_std = 0.3 * 3.14159265358979323846 / 180.0;  // rad/s
  double init_accel_bias_std = 0.1;       // m/s^2
  double init_gravity_std = 0.085;        // m/s^2 (~0.5 deg)

  // Static initialization checks.
  std::size_t static_min_samples = 50;
  double static_max_accel_norm_var = 0.25;   // (m/s^2)^2, variance of |accel| over the window
  double static_max_gyro_mean_norm = 0.1;    // rad/s, |mean gyro| (a bias is allowed)
  double static_max_gyro_rms = 0.05;         // rad/s, RMS deviation of gyro from its mean
  double static_gyro_bias_std_floor = 1e-3;  // rad/s, lower bound of the gyro-bias std after static init
  double static_max_gravity_error = 1.0;     // m/s^2, | |mean accel| - g |
};

enum class UpdateStatus
{
  kAccepted,
  kNotInitialized,
  kStartTimeMismatch,   // t_from does not match the reference-frame time
  kGateRejected,
  kSingular,            // innovation covariance not invertible
};

struct UpdateResult
{
  UpdateStatus status = UpdateStatus::kNotInitialized;
  bool accepted = false;
  bool gate_skipped = false;      // accepted without gate because of a preceding IMU gap
  double mahalanobis2 = 0.0;      // r^T S^-1 r (chi^2, 6 dof if the model is right)
  Vector6d residual = Vector6d::Zero();    // [rot rad; pos m]
  Vector6d correction = Vector6d::Zero();  // injected [dtheta; dp] (zero if rejected)
};

enum class StaticInitStatus
{
  kOk,
  kTooFewSamples,
  kAccelNotConstant,
  kGyroNotStill,
  kGravityMagnitude,
};

struct StaticInitResult
{
  StaticInitStatus status = StaticInitStatus::kTooFewSamples;
  bool ok() const {return status == StaticInitStatus::kOk;}
  double accel_norm_var = 0.0;
  double gyro_mean_norm = 0.0;
  double gyro_rms = 0.0;
  Eigen::Vector3d gravity_body = Eigen::Vector3d::Zero();   // |g| = gravity_magnitude
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  // Gravity-aligned initial orientation of the body in a z-up world (yaw = 0 by choice).
  Eigen::Quaterniond q_world_body = Eigen::Quaterniond::Identity();
};

struct FilterState
{
  double timestamp_s = -1.0;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();     // in W
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();     // in W
  Eigen::Quaterniond q_wb = Eigen::Quaterniond::Identity();
  Eigen::Vector3d bias_gyro = Eigen::Vector3d::Zero();
  Eigen::Vector3d bias_accel = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity = Eigen::Vector3d(0.0, 0.0, -9.81);  // in W
};

struct ShiftResult
{
  Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();  // T_prevbody_newbody
  // Covariance of [rotation (local); translation (in the previous body frame)] of delta.
  Matrix6d covariance = Matrix6d::Zero();
};

class Eskf
{
public:
  explicit Eskf(const EskfConfig & config = EskfConfig());

  // Start with velocity and gravity expressed in the CURRENT body frame.
  void initialize(double timestamp_s, const Eigen::Vector3d & velocity_body,
    const Eigen::Vector3d & gravity_body);

  // Stationary window: gravity direction from the mean accel, gyro bias from the mean
  // gyro. On success the filter is initialized (v = 0, reference = body at the last
  // sample). On failure the filter is left untouched. Accel bias is not observable
  // here and stays 0.
  StaticInitResult initializeStatic(const std::vector<ImuSample> & window);

  bool initialized() const {return initialized_;}

  void imuPropagate(const ImuSample & imu);
  void propagateTo(double timestamp_s);

  // Relative-pose measurement of body motion between t_from and t_to (t_from must be
  // the reference-frame time, i.e. initialization or the previous shift). Propagates the
  // state to t_to first. R: 6x6 covariance of [rot; pos] of the measurement.
  UpdateResult updateRelativePose(double t_from, double t_to,
    const Eigen::Quaterniond & delta_rotation, const Eigen::Vector3d & delta_position,
    const Matrix6d & measurement_cov);

  // Same, without time bookkeeping (state assumed already propagated to the measurement time).
  UpdateResult updateRelativePose(const Eigen::Quaterniond & delta_rotation,
    const Eigen::Vector3d & delta_position, const Matrix6d & measurement_cov);

  // Ends the interval: returns motion since the reference and moves the reference to the
  // current body frame. Call once per measurement interval (also after a rejected update).
  ShiftResult shiftReferenceFrame();

  const CovarianceMatrix & covariance() const {return P_;}
  const FilterState & state() const {return x_;}
  double referenceTime() const {return reference_time_s_;}
  const EskfConfig & config() const {return cfg_;}
  void setConfig(const EskfConfig & c) {cfg_ = c;}

  std::size_t imuGaps() const {return imu_gaps_;}
  std::size_t droppedImuSamples() const {return dropped_imu_;}   // non-increasing timestamps
  std::size_t acceptedUpdates() const {return accepted_updates_;}
  std::size_t rejectedUpdates() const {return rejected_updates_;}

private:
  void integrate(const Eigen::Vector3d & gyro_meas, const Eigen::Vector3d & acc_meas, double dt);
  void propagateCovariance(const Eigen::Vector3d & gyro, const Eigen::Vector3d & acc, double dt);
  void handleImuGap(double gap_s);

  EskfConfig cfg_;
  bool initialized_{false};
  bool imu_seen_{false};
  bool skip_gate_once_{false};
  std::size_t imu_gaps_{0}, dropped_imu_{0}, accepted_updates_{0}, rejected_updates_{0};
  double reference_time_s_{-1.0};
  FilterState x_;
  ImuSample prev_imu_;
  CovarianceMatrix P_ = CovarianceMatrix::Identity() * 1e-3;
};

// Chains the deltas of shiftReferenceFrame() into a world pose. World frame is REP-103
// (z up), gravity-aligned at initialization.
class PoseChain
{
public:
  PoseChain() = default;
  explicit PoseChain(const Eigen::Isometry3d & T_world_body0)
  : T_wb_(T_world_body0) {}

  // Initial pose from a static initialization: position 0, roll/pitch from gravity, yaw 0.
  static PoseChain fromStaticInit(const StaticInitResult & init)
  {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = init.q_world_body.toRotationMatrix();
    return PoseChain(T);
  }

  void apply(const ShiftResult & shift)
  {
    T_wb_ = T_wb_ * shift.delta;
    T_wb_.linear() = Eigen::Quaterniond(T_wb_.linear()).normalized().toRotationMatrix();
    last_delta_ = shift.delta;
    last_cov_ = shift.covariance;
    ++count_;
  }

  const Eigen::Isometry3d & pose() const {return T_wb_;}
  const Eigen::Isometry3d & lastDelta() const {return last_delta_;}
  // 6x6 covariance [rot; pos] of the latest delta, in the previous body frame.
  const Matrix6d & lastDeltaCovariance() const {return last_cov_;}
  std::size_t count() const {return count_;}

private:
  Eigen::Isometry3d T_wb_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d last_delta_ = Eigen::Isometry3d::Identity();
  Matrix6d last_cov_ = Matrix6d::Zero();
  std::size_t count_{0};
};

// Sensor-frame relative pose (new sensor pose in the old sensor frame) -> body-frame
// relative pose with T_body_sensor: T_b = E S E^-1. Covariance [rot; pos] is propagated
// with the exact first-order Jacobian (lever arm included).
struct BodyDelta
{
  Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Matrix6d covariance = Matrix6d::Zero();
};
BodyDelta sensorDeltaToBody(const Eigen::Isometry3d & T_body_sensor,
  const Eigen::Isometry3d & sensor_delta, const Matrix6d & sensor_cov);

}  // namespace storeyloc_vio
