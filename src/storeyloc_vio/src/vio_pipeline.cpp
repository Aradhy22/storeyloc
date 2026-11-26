#include "storeyloc_vio/vio_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace storeyloc_vio
{

const char * toString(VoQuality q)
{
  switch (q) {
    case VoQuality::kOk: return "OK";
    case VoQuality::kDegraded: return "DEGRADED";
    case VoQuality::kLost: return "LOST";
  }
  return "?";
}

const char * toString(UpdateStatus s)
{
  switch (s) {
    case UpdateStatus::kAccepted: return "accepted";
    case UpdateStatus::kNotInitialized: return "none";
    case UpdateStatus::kStartTimeMismatch: return "start_time_mismatch";
    case UpdateStatus::kGateRejected: return "gate_rejected";
    case UpdateStatus::kSingular: return "singular";
  }
  return "?";
}

namespace
{
struct Param
{
  const char * name;
  double * (*ptr)(VioConfig &);
};
#define VIO_PARAM(NAME, EXPR) {NAME, [](VioConfig & c) -> double * {return &(EXPR);}}
const Param kDoubleParams[] = {
  VIO_PARAM("gyro_noise_density", c.eskf.gyro_noise_density),
  VIO_PARAM("accel_noise_density", c.eskf.accel_noise_density),
  VIO_PARAM("gyro_bias_walk", c.eskf.gyro_bias_walk),
  VIO_PARAM("accel_bias_walk", c.eskf.accel_bias_walk),
  VIO_PARAM("max_gap_s", c.eskf.max_gap_s),
  VIO_PARAM("static_gyro_bias_std_floor", c.eskf.static_gyro_bias_std_floor),
  VIO_PARAM("chi2_gate", c.eskf.chi2_gate),
  VIO_PARAM("gravity_magnitude", c.eskf.gravity_magnitude),
  VIO_PARAM("init_velocity_std", c.eskf.init_velocity_std),
  VIO_PARAM("init_accel_bias_std", c.eskf.init_accel_bias_std),
  VIO_PARAM("init_gravity_std", c.eskf.init_gravity_std),
  VIO_PARAM("static_max_accel_norm_var", c.eskf.static_max_accel_norm_var),
  VIO_PARAM("static_max_gyro_mean_norm", c.eskf.static_max_gyro_mean_norm),
  VIO_PARAM("static_max_gyro_rms", c.eskf.static_max_gyro_rms),
  VIO_PARAM("init_window_s", c.init_window_s),
  VIO_PARAM("init_timeout_s", c.init_timeout_s),
  VIO_PARAM("vo_cov_scale", c.vo_cov_scale),
  VIO_PARAM("max_buffer_s", c.max_buffer_s),
  VIO_PARAM("imu_avg_window_s", c.imu_avg_window_s),
  VIO_PARAM("accel_noise_scale_x", c.eskf.accel_noise_axis_scale.x()),
  VIO_PARAM("accel_noise_scale_y", c.eskf.accel_noise_axis_scale.y()),
  VIO_PARAM("accel_noise_scale_z", c.eskf.accel_noise_axis_scale.z()),
};
#undef VIO_PARAM
}  // namespace

bool VioConfig::set(const std::string & key, double value)
{
  for (const Param & p : kDoubleParams) {
    if (key == p.name) {
      *p.ptr(*this) = value;
      return true;
    }
  }
  if (key == "use_degraded") {use_degraded = value != 0.0; return true;}
  if (key == "freeze_biases") {freeze_biases = value != 0.0; return true;}
  if (key == "use_reset_jacobian") {eskf.use_reset_jacobian = value != 0.0; return true;}
  if (key == "renormalize_gravity") {eskf.renormalize_gravity = value != 0.0; return true;}
  return false;
}

bool VioConfig::applyProfile(const std::string & name)
{
  if (name == "default") {return true;}
  if (name == "sim_rig") {
    eskf.accel_noise_axis_scale.x() = 50.0;
    vo_cov_scale = 0.4;
    // The simulated IMU bias is constant per run: longer still window for the gyro bias, tiny bias walk, and the gyro-bias
    // prior std taken from the window statistics (noise/sqrt(N) = 1e-4 rad/s; the generic floor of 1e-3 let the filter absorb
    // VO yaw drift into the gyro bias: c01 ATE 2.07 -> 0.70 m).
    init_window_s = 4.0;
    eskf.gyro_bias_walk = 2e-6;
    eskf.static_gyro_bias_std_floor = 1e-6;
    return true;
  }
  return false;
}

std::vector<std::string> VioConfig::keys()
{
  std::vector<std::string> k;
  for (const Param & p : kDoubleParams) {k.emplace_back(p.name);}
  for (const char * n : {"use_degraded", "freeze_biases", "use_reset_jacobian", "renormalize_gravity"}) {k.emplace_back(n);}
  return k;
}

std::map<std::string, double> VioConfig::asMap() const
{
  std::map<std::string, double> m;
  VioConfig copy = *this;
  for (const Param & p : kDoubleParams) {m[p.name] = *p.ptr(copy);}
  m["use_degraded"] = use_degraded ? 1.0 : 0.0;
  m["freeze_biases"] = freeze_biases ? 1.0 : 0.0;
  m["use_reset_jacobian"] = eskf.use_reset_jacobian ? 1.0 : 0.0;
  m["renormalize_gravity"] = eskf.renormalize_gravity ? 1.0 : 0.0;
  return m;
}

Matrix6d composePoseCov(const Matrix6d & C_old, const Eigen::Isometry3d & T_old, const Eigen::Isometry3d & delta,
  const Matrix6d & Cd)
{
  const Eigen::Matrix3d R_old = T_old.linear();
  const Eigen::Matrix3d R_new = R_old * delta.linear();
  Matrix6d Jo = Matrix6d::Identity();
  Jo.block<3, 3>(3, 0) = -skew(R_old * delta.translation());
  Matrix6d Jd = Matrix6d::Zero();
  Jd.block<3, 3>(0, 0) = R_new;
  Jd.block<3, 3>(3, 3) = R_old;
  Matrix6d C = Jo * C_old * Jo.transpose() + Jd * Cd * Jd.transpose();
  return 0.5 * (C + C.transpose());
}

Matrix6d voCovToEskf(const Matrix6d & cov_vo, const Eigen::Matrix3d & R_delta)
{
  Matrix6d M = Matrix6d::Zero();
  M.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();   // phi <- rotation part of the VO ordering
  M.block<3, 3>(3, 0) = R_delta;                       // e = R rho
  Matrix6d C = M * cov_vo * M.transpose();
  return 0.5 * (C + C.transpose());
}

VioPipeline::VioPipeline(const VioConfig & cfg)
: cfg_(cfg), eskf_([&cfg]() {
      EskfConfig e = cfg.eskf;
      if (cfg.freeze_biases) {
        e.gyro_bias_walk = 0.0;
        e.accel_bias_walk = 0.0;
        e.init_accel_bias_std = 1e-6;
        e.static_gyro_bias_std_floor = 1e-6;
      }
      return e;
    }())
{
  if (cfg_.freeze_biases) {cfg_.eskf = eskf_.config();}
}

void VioPipeline::setExtrinsics(const Extrinsics & ex)
{
  ex_ = ex;
  T_imu_cam_ = ex.T_base_imu.inverse() * ex.T_base_cam;
  T_imu_base_ = ex.T_base_imu.inverse();
  have_extrinsics_ = true;
}

ImuSample VioPipeline::averaged(const ImuSample & raw)
{
  if (cfg_.imu_avg_window_s <= 0.0) {return raw;}
  raw_.push_back(raw);
  while (raw_.size() > 1 && raw_.front().timestamp_s <= raw.timestamp_s - cfg_.imu_avg_window_s + 1e-9) {raw_.pop_front();}
  ImuSample m;
  m.timestamp_s = 0.0;
  for (const ImuSample & s : raw_) {
    m.timestamp_s += s.timestamp_s;
    m.gyro += s.gyro;
    m.accel += s.accel;
  }
  const double n = static_cast<double>(raw_.size());
  m.timestamp_s /= n;
  m.gyro /= n;
  m.accel /= n;
  return m;
}

void VioPipeline::addImu(const ImuSample & raw_imu)
{
  if (state_ == PipelineState::kInitFailed) {return;}
  if (!raw_.empty() && raw_imu.timestamp_s <= raw_.back().timestamp_s) {return;}   // non-monotonic: drop
  const ImuSample imu = averaged(raw_imu);
  if (!imu_.empty() && imu.timestamp_s <= imu_.back().timestamp_s) {return;}   // non-monotonic: drop
  imu_.push_back(imu);
  if (state_ == PipelineState::kWaitingForInit) {
    if (have_extrinsics_ && init_wait_start_ < 0.0) {init_wait_start_ = imu.timestamp_s;}
    while (imu_.size() > 1 && imu.timestamp_s - imu_.front().timestamp_s > cfg_.init_window_s + 0.5) {imu_.pop_front();}
    if (++init_attempt_counter_ % 10 == 0) {tryInit();}
  } else if (state_ == PipelineState::kRunning) {
    while (imu_.size() > 1 && imu_.back().timestamp_s - imu_.front().timestamp_s > cfg_.max_buffer_s) {imu_.pop_front();}
  }
  if (state_ == PipelineState::kRunning) {drain();}
}

void VioPipeline::tryInit()
{
  if (!have_extrinsics_ || imu_.empty()) {return;}
  const double t_end = imu_.back().timestamp_s;
  if (t_end - imu_.front().timestamp_s < cfg_.init_window_s) {return;}
  std::vector<ImuSample> window;
  for (const ImuSample & s : imu_) {
    if (s.timestamp_s >= t_end - cfg_.init_window_s) {window.push_back(s);}
  }
  // Gravity magnitude of the nominal state = |mean accel| (not the nominal 9.81): with an accelerometer bias (or a
  // different local g) the mean specific force at rest is not 9.81, and a nominal state that predicts a residual
  // acceleration at rest ("falling") is inconsistent with the zero-mean prior of the bias/gravity states. The plausibility
  // check against the nominal g stays in force.
  Eigen::Vector3d mean_acc = Eigen::Vector3d::Zero();
  for (const ImuSample & w : window) {mean_acc += w.accel;}
  mean_acc /= static_cast<double>(window.size());
  const EskfConfig nominal = eskf_.config();
  EskfConfig init_cfg = nominal;
  if (std::abs(mean_acc.norm() - nominal.gravity_magnitude) <= nominal.static_max_gravity_error) {
    init_cfg.gravity_magnitude = mean_acc.norm();
  }
  eskf_.setConfig(init_cfg);
  const StaticInitResult r = eskf_.initializeStatic(window);
  eskf_.setConfig(nominal);
  if (!r.ok()) {
    if (t_end - init_wait_start_ > cfg_.init_timeout_s) {
      std::ostringstream ss;
      ss << "static initialisation failed: no still IMU window of " << cfg_.init_window_s << " s within "
         << cfg_.init_timeout_s << " s (last check: status " << static_cast<int>(r.status) << ", accel |a| variance "
         << r.accel_norm_var << " [max " << cfg_.eskf.static_max_accel_norm_var << "], |mean gyro| " << r.gyro_mean_norm
         << " [max " << cfg_.eskf.static_max_gyro_mean_norm << "], gyro rms " << r.gyro_rms << " [max "
         << cfg_.eskf.static_max_gyro_rms << "]). The robot must be stationary at start.";
      failure_ = ss.str();
      state_ = PipelineState::kInitFailed;
    }
    return;
  }
  init_result_ = r;
  init_time_ = window.back().timestamp_s;
  Eigen::Isometry3d T_odom_base0 = Eigen::Isometry3d::Identity();
  T_odom_base0.linear() = r.q_world_body.toRotationMatrix() * T_imu_base_.linear();
  chain_ = PoseChain(T_odom_base0 * ex_.T_base_imu);
  cov_chain_.setZero();
  fed_until_ = init_time_;
  last_fed_ = window.back();
  have_last_fed_ = true;
  anchor_stamp_ = init_time_;
  imu_.clear();
  state_ = PipelineState::kRunning;
  std::ostringstream ss;
  ss << "static init at t=" << init_time_ << ": gyro bias [" << r.gyro_bias.transpose() << "] rad/s, gravity (body) ["
     << r.gravity_body.transpose() << "], accel |a| var " << r.accel_norm_var << ", gyro rms " << r.gyro_rms;
  init_summary_ = ss.str();
}

void VioPipeline::addVo(const VoMeasurement & m)
{
  if (state_ == PipelineState::kInitFailed) {return;}
  pending_.push_back(m);
  while (pending_.size() > cfg_.max_pending_vo) {
    pending_.pop_front();
    ++dropped_vo_;
  }
  if (state_ == PipelineState::kRunning) {drain();}
}

void VioPipeline::drain()
{
  while (!pending_.empty()) {
    const VoMeasurement & m = pending_.front();
    if (m.stamp < fed_until_ - 1e-9) {   // before the initialisation / out of order
      pending_.pop_front();
      ++dropped_vo_;
      continue;
    }
    if (imu_.empty() || imu_.back().timestamp_s < m.stamp) {break;}   // IMU not there yet
    const VoMeasurement mm = m;
    pending_.pop_front();
    processVo(mm);
  }
}

void VioPipeline::feedImuUntil(double t)
{
  while (!imu_.empty() && imu_.front().timestamp_s < t) {
    if (imu_.front().timestamp_s > fed_until_) {
      eskf_.imuPropagate(imu_.front());
      last_fed_ = imu_.front();
      fed_until_ = imu_.front().timestamp_s;
    }
    imu_.pop_front();
  }
  if (t <= fed_until_ || imu_.empty()) {return;}
  const ImuSample & nx = imu_.front();   // nx.t >= t
  if (nx.timestamp_s - t < 1e-9) {
    eskf_.imuPropagate(nx);
    last_fed_ = nx;
    fed_until_ = nx.timestamp_s;
    imu_.pop_front();
    return;
  }
  const double span = nx.timestamp_s - last_fed_.timestamp_s;
  const double a = span > 1e-12 ? (t - last_fed_.timestamp_s) / span : 1.0;
  ImuSample s;
  s.timestamp_s = t;
  s.gyro = (1.0 - a) * last_fed_.gyro + a * nx.gyro;
  s.accel = (1.0 - a) * last_fed_.accel + a * nx.accel;
  eskf_.imuPropagate(s);
  last_fed_ = s;
  fed_until_ = t;
}

void VioPipeline::processVo(const VoMeasurement & m)
{
  feedImuUntil(m.stamp);
  UpdateResult upd;
  bool shift = false, updated = false, skipped_degraded = false;
  const bool first = !have_reference_frame_;
  if (first || m.chain_start) {
    shift = true;
    have_reference_frame_ = true;
    last_meas_stamp_ = m.stamp;
  } else if (m.quality == VoQuality::kLost) {
    shift = m.reinitialized;
  } else if (m.quality == VoQuality::kDegraded && !cfg_.use_degraded) {
    shift = true;
    skipped_degraded = true;
  } else {
    const double s2 = cfg_.vo_cov_scale;
    const BodyDelta bd = sensorDeltaToBody(T_imu_cam_, m.T_prev_curr,
        voCovToEskf(m.cov_prev_curr * s2, m.T_prev_curr.linear()));
    upd = eskf_.updateRelativePose(anchor_stamp_, m.stamp, bd.rotation, bd.position, bd.covariance);
    updated = upd.accepted;
    if (updated) {last_meas_stamp_ = m.stamp;}
    shift = true;
  }
  ShiftResult sr;
  if (shift) {
    sr = eskf_.shiftReferenceFrame();
    cov_chain_ = composePoseCov(cov_chain_, chain_.pose(), sr.delta, sr.covariance);
    chain_.apply(sr);
    anchor_stamp_ = m.stamp;
  }
  VioOutput o = makeOutput(m);
  o.chain_start = first || m.chain_start;
  o.updated = updated;
  o.gate_rejected = upd.status == UpdateStatus::kGateRejected;
  o.skipped_degraded = skipped_degraded;
  o.update_status = upd.status;
  o.mahalanobis2 = upd.mahalanobis2;
  o.residual = upd.residual;
  o.shifted = shift;
  o.delta_body = sr.delta;
  o.delta_cov = sr.covariance;
  out_.push_back(o);
}

VioOutput VioPipeline::makeOutput(const VoMeasurement & m) const
{
  const FilterState & x = eskf_.state();
  VioOutput o;
  o.stamp = m.stamp;
  o.vo_quality = m.quality;
  Eigen::Isometry3d d_pending = Eigen::Isometry3d::Identity();
  d_pending.linear() = x.q_wb.toRotationMatrix();
  d_pending.translation() = x.position;
  const Eigen::Isometry3d T_imu = chain_.pose() * d_pending;
  const Matrix6d C_imu = composePoseCov(cov_chain_, chain_.pose(), d_pending, eskf_.covariance().block<6, 6>(0, 0));
  const Eigen::Isometry3d T_base = T_imu * T_imu_base_;
  o.T_odom_base = T_base;
  Matrix6d J = Matrix6d::Identity();
  J.block<3, 3>(3, 0) = -skew(T_imu.linear() * T_imu_base_.translation());
  const Matrix6d C_base = J * C_imu * J.transpose();   // [psi; e]
  o.cov_pose.topLeftCorner<3, 3>() = C_base.bottomRightCorner<3, 3>();
  o.cov_pose.topRightCorner<3, 3>() = C_base.bottomLeftCorner<3, 3>();
  o.cov_pose.bottomLeftCorner<3, 3>() = C_base.topRightCorner<3, 3>();
  o.cov_pose.bottomRightCorner<3, 3>() = C_base.topLeftCorner<3, 3>();

  const Eigen::Matrix3d Rq = x.q_wb.toRotationMatrix();
  const Eigen::Vector3d v_imu_body = Rq.transpose() * x.velocity;
  const Eigen::Vector3d omega = have_last_fed_ ? Eigen::Vector3d(last_fed_.gyro - x.bias_gyro) : Eigen::Vector3d::Zero();
  const Eigen::Vector3d v_base_imuaxes = v_imu_body + omega.cross(T_imu_base_.translation());
  const Eigen::Matrix3d R_ib = T_imu_base_.linear();
  o.v_base = R_ib.transpose() * v_base_imuaxes;
  o.omega_base = R_ib.transpose() * omega;
  o.v_odom = T_imu.linear() * v_base_imuaxes;
  o.cov_v_base = R_ib.transpose() * Rq.transpose() * eskf_.covariance().block<3, 3>(6, 6) * Rq * R_ib;
  o.bias_gyro = x.bias_gyro;
  o.bias_accel = x.bias_accel;
  for (int i = 0; i < 3; ++i) {
    o.sigma_bias_gyro(i) = std::sqrt(std::max(0.0, eskf_.covariance()(9 + i, 9 + i)));
    o.sigma_bias_accel(i) = std::sqrt(std::max(0.0, eskf_.covariance()(12 + i, 12 + i)));
  }
  o.gravity_odom = chain_.pose().linear() * x.gravity;
  o.bridging_s = m.stamp - last_meas_stamp_;
  return o;
}

std::vector<VioOutput> VioPipeline::takeOutputs()
{
  std::vector<VioOutput> r;
  r.swap(out_);
  return r;
}

}  // namespace storeyloc_vio
