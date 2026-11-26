// Ported from Stereo-inertial-slam (MIT) commit 3dee4bc0db261bdeb069d9b0407f9c0a2e5e9839
// (src/Estimator.cpp). See THIRD_PARTY_NOTICES.md and the header comment of eskf.hpp
// for the list of changes (no cout, config struct, per-update covariance, reset
// Jacobian, static init, shift covariance, timestamped update, sensor->body helper).
//
// Prediction (every IMU sample):  nominal integrated (mid-point), P = Phi P Phi^T + G Q G^T dt
// Update:  r = [Log(q^-1 q_meas); p_meas - p],  H = [I 0 .. ; 0 I ..], Joseph form,
//          inject, then reset Jacobian P = G_r P G_r^T with G_r = I - [dtheta/2]x.
// Shift:   new reference = current body frame; v' = R^T v, g' = R^T g.
#include "storeyloc_vio/eskf.hpp"

#include <algorithm>
#include <cmath>

namespace storeyloc_vio
{
namespace
{
constexpr int kTheta = 0;
constexpr int kPos = 3;
constexpr int kVel = 6;
constexpr int kBg = 9;
constexpr int kBa = 12;
constexpr int kGrav = 15;
}  // namespace

Eskf::Eskf(const EskfConfig & config)
: cfg_(config)
{
  x_.gravity = Eigen::Vector3d(0.0, 0.0, -cfg_.gravity_magnitude);
}

void Eskf::initialize(double timestamp_s, const Eigen::Vector3d & velocity_body,
  const Eigen::Vector3d & gravity_body)
{
  x_ = FilterState{};
  x_.timestamp_s = timestamp_s;
  x_.velocity = velocity_body;
  x_.gravity = gravity_body.normalized() * cfg_.gravity_magnitude;
  reference_time_s_ = timestamp_s;

  const auto sq = [](double v) {return v * v;};
  P_.setZero();
  P_.block<3, 3>(kVel, kVel).diagonal().setConstant(sq(cfg_.init_velocity_std));
  P_.block<3, 3>(kBg, kBg).diagonal().setConstant(sq(cfg_.init_gyro_bias_std));
  P_.block<3, 3>(kBa, kBa).diagonal().setConstant(sq(cfg_.init_accel_bias_std));
  P_.block<3, 3>(kGrav, kGrav).diagonal().setConstant(sq(cfg_.init_gravity_std));
  skip_gate_once_ = false;
  initialized_ = true;
}

StaticInitResult Eskf::initializeStatic(const std::vector<ImuSample> & window)
{
  StaticInitResult res;
  if (window.size() < cfg_.static_min_samples || window.empty()) {
    res.status = StaticInitStatus::kTooFewSamples;
    return res;
  }
  const double n = static_cast<double>(window.size());
  Eigen::Vector3d acc_mean = Eigen::Vector3d::Zero(), gyro_mean = Eigen::Vector3d::Zero();
  for (const auto & s : window) {
    acc_mean += s.accel;
    gyro_mean += s.gyro;
  }
  acc_mean /= n;
  gyro_mean /= n;

  double norm_mean = 0.0;
  for (const auto & s : window) {norm_mean += s.accel.norm();}
  norm_mean /= n;
  double norm_var = 0.0, gyro_sq = 0.0;
  for (const auto & s : window) {
    norm_var += std::pow(s.accel.norm() - norm_mean, 2);
    gyro_sq += (s.gyro - gyro_mean).squaredNorm();
  }
  norm_var /= n;
  res.accel_norm_var = norm_var;
  res.gyro_mean_norm = gyro_mean.norm();
  res.gyro_rms = std::sqrt(gyro_sq / n);

  if (norm_var > cfg_.static_max_accel_norm_var) {
    res.status = StaticInitStatus::kAccelNotConstant;
    return res;
  }
  if (res.gyro_mean_norm > cfg_.static_max_gyro_mean_norm || res.gyro_rms > cfg_.static_max_gyro_rms) {
    res.status = StaticInitStatus::kGyroNotStill;
    return res;
  }
  if (std::abs(acc_mean.norm() - cfg_.gravity_magnitude) > cfg_.static_max_gravity_error) {
    res.status = StaticInitStatus::kGravityMagnitude;
    return res;
  }

  // Static: specific force f = -R^T g  =>  g_body = -f.
  res.gravity_body = -acc_mean.normalized() * cfg_.gravity_magnitude;
  res.gyro_bias = gyro_mean;
  // R_world_body maps g_body onto world (0,0,-|g|).
  {
    // Shortest rotation taking g_body onto world -z (avoids Eigen::FromTwoVectors, which
    // triggers a -Wmaybe-uninitialized warning inside Eigen with GCC).
    const Eigen::Vector3d a = res.gravity_body.normalized(), b(0.0, 0.0, -1.0);
    const Eigen::Vector3d axis = a.cross(b);
    const double s = axis.norm(), c = a.dot(b);
    if (s < 1e-12) {
      res.q_world_body = c > 0 ? Eigen::Quaterniond::Identity() :
        Eigen::Quaterniond(Eigen::AngleAxisd(EIGEN_PI, Eigen::Vector3d::UnitX()));
    } else {
      res.q_world_body = Eigen::Quaterniond(Eigen::AngleAxisd(std::atan2(s, c), axis / s));
    }
  }
  res.status = StaticInitStatus::kOk;

  initialize(window.back().timestamp_s, Eigen::Vector3d::Zero(), res.gravity_body);
  x_.bias_gyro = res.gyro_bias;

  // Covariance from what the window actually tells us. The mean specific force is
  // f = -g + b_a + noise, so with b_a assumed 0 the gravity error equals the accel-bias
  // error plus the mean noise: dg = db_a + n_mean (fully correlated, only the combination
  // g - b_a is known). Gyro bias error = mean gyro noise (floored).
  const auto sq = [](double v) {return v * v;};
  const double span = std::max(window.back().timestamp_s - window.front().timestamp_s, 1e-3);
  const double acc_mean_var = sq(cfg_.accel_noise_density) / span;
  const double ba_var = sq(cfg_.init_accel_bias_std);
  P_.block<3, 3>(kBa, kBa).diagonal().setConstant(ba_var);
  P_.block<3, 3>(kGrav, kGrav).diagonal().setConstant(ba_var + acc_mean_var);
  P_.block<3, 3>(kGrav, kBa).diagonal().setConstant(ba_var);
  P_.block<3, 3>(kBa, kGrav).diagonal().setConstant(ba_var);
  P_.block<3, 3>(kBg, kBg).diagonal().setConstant(
    std::max(sq(cfg_.gyro_noise_density) / span, sq(cfg_.static_gyro_bias_std_floor)));
  prev_imu_ = window.back();
  imu_seen_ = true;
  return res;
}

void Eskf::imuPropagate(const ImuSample & imu)
{
  if (!imu_seen_ || !initialized_) {
    prev_imu_ = imu;
    imu_seen_ = true;
    return;
  }
  const double dt = imu.timestamp_s - x_.timestamp_s;
  if (dt <= 0.0) {
    ++dropped_imu_;
    return;
  }
  // Mid-point rule: average of the readings at both ends of the interval.
  integrate(0.5 * (prev_imu_.gyro + imu.gyro), 0.5 * (prev_imu_.accel + imu.accel), dt);

  const double sample_gap = imu.timestamp_s - prev_imu_.timestamp_s;
  if (sample_gap > cfg_.max_gap_s) {handleImuGap(sample_gap);}

  x_.timestamp_s = imu.timestamp_s;
  prev_imu_ = imu;
}

void Eskf::propagateTo(double timestamp_s)
{
  if (!initialized_ || !imu_seen_) {return;}
  const double dt = timestamp_s - x_.timestamp_s;
  if (dt <= 0.0) {return;}
  integrate(prev_imu_.gyro, prev_imu_.accel, dt);  // zero-order hold of the last reading
  x_.timestamp_s = timestamp_s;
  if (timestamp_s - prev_imu_.timestamp_s > cfg_.max_gap_s) {handleImuGap(dt);}
}

void Eskf::handleImuGap(double gap_s)
{
  ++imu_gaps_;
  const double scale = std::min(1.0, gap_s / cfg_.max_gap_s);
  const double rot_var = cfg_.gap_rotation_std_rad * cfg_.gap_rotation_std_rad * scale;
  const double vel_var = cfg_.gap_velocity_std * cfg_.gap_velocity_std * scale;
  P_.block<3, 3>(kTheta, kTheta).diagonal().array() += rot_var;
  P_.block<3, 3>(kVel, kVel).diagonal().array() += vel_var;
  P_.block<3, 3>(kPos, kPos).diagonal().array() += vel_var * gap_s * gap_s;
  if (cfg_.skip_gate_after_gap) {skip_gate_once_ = true;}
}

void Eskf::integrate(const Eigen::Vector3d & gyro_meas, const Eigen::Vector3d & acc_meas, double dt)
{
  const Eigen::Vector3d acc = acc_meas - x_.bias_accel;
  const Eigen::Vector3d gyro = gyro_meas - x_.bias_gyro;

  propagateCovariance(gyro, acc, dt);  // F uses the orientation at the start of the interval

  // Mid-point: the rotation used for the specific force is the one half-way through the
  // interval (upstream uses the orientation at the start of the interval).
  const Eigen::Quaterniond q_mid = x_.q_wb * so3Exp(0.5 * gyro * dt);
  const Eigen::Vector3d acc_w = q_mid * acc + x_.gravity;
  x_.position += x_.velocity * dt + 0.5 * acc_w * dt * dt;
  x_.velocity += acc_w * dt;
  x_.q_wb = (x_.q_wb * so3Exp(gyro * dt)).normalized();
}

void Eskf::propagateCovariance(const Eigen::Vector3d & gyro, const Eigen::Vector3d & acc, double dt)
{
  const Eigen::Matrix3d I3 = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d R = x_.q_wb.toRotationMatrix();

  CovarianceMatrix F = CovarianceMatrix::Zero();
  F.block<3, 3>(kTheta, kTheta) = -skew(gyro);
  F.block<3, 3>(kTheta, kBg) = -I3;
  F.block<3, 3>(kPos, kVel) = I3;
  F.block<3, 3>(kVel, kTheta) = -R * skew(acc);
  F.block<3, 3>(kVel, kBa) = -R;
  F.block<3, 3>(kVel, kGrav) = I3;

  // n = [gyro noise, accel noise, gyro bias walk, accel bias walk]
  Eigen::Matrix<double, 18, 12> G = Eigen::Matrix<double, 18, 12>::Zero();
  G.block<3, 3>(kTheta, 0) = -I3;
  G.block<3, 3>(kVel, 3) = -R;
  G.block<3, 3>(kBg, 6) = I3;
  G.block<3, 3>(kBa, 9) = I3;

  Eigen::Matrix<double, 12, 12> Q = Eigen::Matrix<double, 12, 12>::Zero();
  Q.block<3, 3>(0, 0) = I3 * (cfg_.gyro_noise_density * cfg_.gyro_noise_density);
  Q.block<3, 3>(3, 3) = (cfg_.accel_noise_density * cfg_.accel_noise_axis_scale).cwiseAbs2().asDiagonal();
  Q.block<3, 3>(6, 6) = I3 * (cfg_.gyro_bias_walk * cfg_.gyro_bias_walk);
  Q.block<3, 3>(9, 9) = I3 * (cfg_.accel_bias_walk * cfg_.accel_bias_walk);

  const CovarianceMatrix Phi = CovarianceMatrix::Identity() + F * dt;
  P_ = Phi * P_ * Phi.transpose() + G * Q * G.transpose() * dt;
  P_ = 0.5 * (P_ + P_.transpose());
}

UpdateResult Eskf::updateRelativePose(double t_from, double t_to,
  const Eigen::Quaterniond & delta_rotation, const Eigen::Vector3d & delta_position,
  const Matrix6d & measurement_cov)
{
  UpdateResult res;
  if (!initialized_) {return res;}
  if (std::abs(t_from - reference_time_s_) > cfg_.reference_time_tolerance_s) {
    res.status = UpdateStatus::kStartTimeMismatch;
    return res;
  }
  propagateTo(t_to);
  return updateRelativePose(delta_rotation, delta_position, measurement_cov);
}

UpdateResult Eskf::updateRelativePose(const Eigen::Quaterniond & delta_rotation,
  const Eigen::Vector3d & delta_position, const Matrix6d & R)
{
  UpdateResult res;
  if (!initialized_) {return res;}

  Vector6d r;
  r.head<3>() = so3Log(x_.q_wb.conjugate() * delta_rotation);
  r.tail<3>() = delta_position - x_.position;
  res.residual = r;

  Eigen::Matrix<double, 6, 18> H = Eigen::Matrix<double, 6, 18>::Zero();
  H.block<3, 3>(0, kTheta).setIdentity();
  H.block<3, 3>(3, kPos).setIdentity();

  const Matrix6d S = H * P_ * H.transpose() + R;
  const Eigen::LDLT<Matrix6d> ldlt(S);
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {
    res.status = UpdateStatus::kSingular;
    ++rejected_updates_;
    return res;
  }
  res.mahalanobis2 = r.dot(ldlt.solve(r));
  if (res.mahalanobis2 > cfg_.chi2_gate && !skip_gate_once_) {
    res.status = UpdateStatus::kGateRejected;
    ++rejected_updates_;
    return res;
  }
  res.gate_skipped = res.mahalanobis2 > cfg_.chi2_gate;
  skip_gate_once_ = false;

  const Eigen::Matrix<double, 18, 6> K = ldlt.solve(H * P_).transpose();
  const Eigen::Matrix<double, 18, 1> dx = K * r;

  // Joseph form.
  const CovarianceMatrix IKH = CovarianceMatrix::Identity() - K * H;
  P_ = IKH * P_ * IKH.transpose() + K * R * K.transpose();

  // Inject the error into the nominal state.
  const Eigen::Vector3d dtheta = dx.segment<3>(kTheta);
  x_.q_wb = (x_.q_wb * so3Exp(dtheta)).normalized();
  x_.position += dx.segment<3>(kPos);
  x_.velocity += dx.segment<3>(kVel);
  x_.bias_gyro += dx.segment<3>(kBg);
  x_.bias_accel += dx.segment<3>(kBa);
  x_.gravity += dx.segment<3>(kGrav);

  // ESKF reset: the error frame moves with the injected rotation, G = I - [dtheta/2]x
  // on the rotation block (Sola, "Quaternion kinematics for the ESKF", eq. 285). Upstream
  // skips this; it is O(|dtheta|) and small for 15 Hz updates but systematically makes
  // P slightly optimistic/pessimistic in rotation correlations, so it is applied here.
  if (cfg_.use_reset_jacobian) {
    CovarianceMatrix Gr = CovarianceMatrix::Identity();
    Gr.block<3, 3>(kTheta, kTheta) = Eigen::Matrix3d::Identity() - skew(0.5 * dtheta);
    P_ = Gr * P_ * Gr.transpose();
  }
  P_ = 0.5 * (P_ + P_.transpose());

  res.correction.head<3>() = dtheta;
  res.correction.tail<3>() = dx.segment<3>(kPos);
  res.status = UpdateStatus::kAccepted;
  res.accepted = true;
  ++accepted_updates_;
  return res;
}

// New reference W' = current body frame: v' = R^T v, g' = R^T g, R' = I, p' = 0.
// Errors: dv' = R^T dv + [v']x dtheta, dg' = R^T dg + [g']x dtheta, dtheta' = dp' = 0.
ShiftResult Eskf::shiftReferenceFrame()
{
  ShiftResult out;
  if (!initialized_) {return out;}
  const Eigen::Matrix3d R = x_.q_wb.toRotationMatrix();
  out.delta.linear() = R;
  out.delta.translation() = x_.position;
  out.covariance = P_.block<6, 6>(0, 0);

  const Eigen::Vector3d v_new = R.transpose() * x_.velocity;
  const Eigen::Vector3d g_new = R.transpose() * x_.gravity;

  CovarianceMatrix J = CovarianceMatrix::Zero();
  J.block<3, 3>(kVel, kVel) = R.transpose();
  J.block<3, 3>(kVel, kTheta) = skew(v_new);
  J.block<3, 3>(kBg, kBg).setIdentity();
  J.block<3, 3>(kBa, kBa).setIdentity();
  J.block<3, 3>(kGrav, kGrav) = R.transpose();
  J.block<3, 3>(kGrav, kTheta) = skew(g_new);
  P_ = J * P_ * J.transpose();
  P_ = 0.5 * (P_ + P_.transpose());

  x_.q_wb = Eigen::Quaterniond::Identity();
  x_.position.setZero();
  x_.velocity = v_new;
  // Upstream re-normalizes |g| here. That silently discards the part of the joint
  // (dv, dg) correction that lies along g without touching P, which made the filter
  // overconfident in velocity (stationary test: mean velocity NEES 7.5 vs ~3 expected).
  // Default: only rotate g (norm preserved by the rotation); optional via config.
  x_.gravity = cfg_.renormalize_gravity ? Eigen::Vector3d(g_new.normalized() * cfg_.gravity_magnitude) : g_new;
  reference_time_s_ = x_.timestamp_s;
  return out;
}

BodyDelta sensorDeltaToBody(const Eigen::Isometry3d & T_body_sensor,
  const Eigen::Isometry3d & sensor_delta, const Matrix6d & sensor_cov)
{
  const Eigen::Matrix3d Re = T_body_sensor.linear();
  const Eigen::Vector3d pe = T_body_sensor.translation();
  const Eigen::Isometry3d Tb = T_body_sensor * sensor_delta * T_body_sensor.inverse();
  const Eigen::Matrix3d Rb = Tb.linear();

  // S' = S * Exp(phi) with additive position noise; body: dphi_b = Re phi,
  // dp_b = Re dp + Rb [pe]x Re phi.
  Matrix6d J = Matrix6d::Zero();
  J.block<3, 3>(0, 0) = Re;
  J.block<3, 3>(3, 3) = Re;
  J.block<3, 3>(3, 0) = Rb * skew(pe) * Re;

  BodyDelta out;
  out.rotation = Eigen::Quaterniond(Rb).normalized();
  out.position = Tb.translation();
  out.covariance = J * sensor_cov * J.transpose();
  return out;
}

}  // namespace storeyloc_vio
