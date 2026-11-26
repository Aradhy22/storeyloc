// Tests for storeyloc_vio::VioPipeline on synthetic data: IMU at 200 Hz (stamps not aligned with the camera), VO deltas in
// the OPTICAL camera frame with an extrinsic (lever arm + optical rotation), consistent right-perturbation noise in the VO
// ordering [translation; rotation].
#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <random>

#include "storeyloc_vio/vio_pipeline.hpp"
#include "storeyloc_vo/camera_extrinsics.hpp"

using namespace storeyloc_vio;  // NOLINT

namespace
{
const Eigen::Vector3d kGravityWorld(0.0, 0.0, -9.81);
using Iso = Eigen::Isometry3d;

// Base pose (z up, REP-103): still for t < 3 s, then a smooth trajectory with yaw rotation, roll/pitch wobble.
struct Motion
{
  static double warp(double t)
  {
    const double tau = t - 3.0;
    return tau <= 0.0 ? 0.0 : tau * tau * tau / (tau * tau + 1.0);
  }
  static Iso base(double t)
  {
    const double u = warp(t);
    Iso T = Iso::Identity();
    T.translation() = Eigen::Vector3d(2.0 * std::sin(0.5 * u), 1.5 * std::sin(0.4 * u + 0.5), 0.5 * std::sin(0.3 * u));
    T.linear() = (Eigen::AngleAxisd(0.3 * u, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(0.15 * std::sin(0.6 * u), Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(0.15 * std::sin(0.45 * u + 1.0), Eigen::Vector3d::UnitX())).toRotationMatrix();
    return T;
  }
};

struct Setup
{
  Iso T_base_imu = Iso::Identity();
  Iso T_base_camlink = Iso::Identity();
  Iso T_base_cam = Iso::Identity();   // optical
  Setup()
  {
    T_base_imu.translation() = Eigen::Vector3d(0.05, -0.02, 0.1);
    T_base_camlink.translation() = Eigen::Vector3d(0.2, 0.0, 0.1);
    T_base_cam = storeyloc_vo::resolveCameraExtrinsic(T_base_camlink, storeyloc_vo::OpticalMode::kApply).T_base_optical;
  }
  Iso imu(double t) const {return Motion::base(t) * T_base_imu;}
  Iso cam(double t) const {return Motion::base(t) * T_base_cam;}
};

struct Options
{
  double duration = 40.0;
  Eigen::Vector3d bg = Eigen::Vector3d::Zero(), ba = Eigen::Vector3d::Zero();
  std::vector<std::pair<double, double>> lost;        // [t0, t1): VO LOST (no motion info), delta spans last good frame
  std::vector<std::pair<double, double>> reinit;      // [t0, t1): LOST and keyframe re-initialised on the last frame
  std::vector<std::pair<double, double>> outage;      // [t0, t1): no frames at all, chain restarts afterwards
  bool wrong_extrinsic = false;                       // feed the pipeline the camera_link extrinsic (no optical rotation)
  bool vo_before_imu = false;                         // deliver each frame before the IMU samples reach its stamp
  double vo_noise = 1.0;                              // scales the per-frame VO noise (and the reported covariance)
  bool degraded_cov = false;                          // mark every 5th frame DEGRADED with huge covariance along x
  double vibration = 0.0;                             // m/s^2 amplitude of 50 Hz (+100 Hz) vibration on the x accel (sim rig)
  unsigned seed = 3;
  VioConfig cfg;
};

struct Result
{
  double final_err = 0, max_err = 0, final_rot_err_deg = 0, mean_nees = 0, tilt_err_deg = 0, bg_err = 0, ba_err = 0;
  double final_pos_nees = 0;
  std::size_t updates = 0, gate_rejected = 0, outputs = 0;
  std::vector<VioOutput> out;
  std::vector<Iso> gt_rel;   // base pose of each output relative to the first output
  bool init_ok = false;
};

Result simulate(const Options & o)
{
  const Setup S;
  std::mt19937 rng(o.seed);
  std::normal_distribution<double> nd(0.0, 1.0);
  const auto randv = [&](const Eigen::Vector3d & sd) {
      return Eigen::Vector3d(sd.x() * nd(rng), sd.y() * nd(rng), sd.z() * nd(rng));
    };
  VioPipeline pipe(o.cfg);
  Extrinsics ex;
  ex.T_base_imu = S.T_base_imu;
  ex.T_base_cam = o.wrong_extrinsic ? S.T_base_camlink : S.T_base_cam;
  pipe.setExtrinsics(ex);

  const double dt = 1.0 / 200.0, cam_dt = 1.0 / 15.0, h = 1e-3;
  const double gsd = o.cfg.eskf.gyro_noise_density / std::sqrt(dt), asd = o.cfg.eskf.accel_noise_density / std::sqrt(dt);
  const auto imuSample = [&](double t) {
      const Iso P = S.imu(t);
      const Eigen::Vector3d acc = (S.imu(t + h).translation() - 2.0 * P.translation() + S.imu(t - h).translation()) / (h * h);
      const Eigen::Matrix3d Rd = S.imu(t - h).linear().transpose() * S.imu(t + h).linear();
      ImuSample s;
      s.timestamp_s = t;
      s.gyro = so3Log(Eigen::Quaterniond(Rd)) / (2.0 * h) + o.bg + randv(Eigen::Vector3d::Constant(gsd));
      s.accel = P.linear().transpose() * (acc - kGravityWorld) + o.ba + randv(Eigen::Vector3d::Constant(asd));
      s.accel.x() += o.vibration * (std::sin(2.0 * M_PI * 50.0 * t + 0.3) + 0.4 * std::sin(2.0 * M_PI * 100.0 * t + 1.1));
      return s;
    };
  const Eigen::Vector3d sd_rho = o.vo_noise * Eigen::Vector3d(0.002, 0.012, 0.004),
    sd_phi = o.vo_noise * Eigen::Vector3d(0.002, 0.004, 0.001);
  Matrix6d Cvo = Matrix6d::Zero();
  Cvo.topLeftCorner<3, 3>().diagonal() = sd_rho.cwiseAbs2();
  Cvo.bottomRightCorner<3, 3>().diagonal() = sd_phi.cwiseAbs2();
  const auto inWin = [](const std::vector<std::pair<double, double>> & w, double t) {
      for (const auto & x : w) {if (t >= x.first && t < x.second) {return true;}}
      return false;
    };

  Result R;
  std::vector<VioOutput> all;
  const auto collect = [&]() {for (const auto & x : pipe.takeOutputs()) {all.push_back(x);}};

  double t_anchor_frame = -1.0;   // stamp of the VO anchor frame (last non-LOST frame or reinit frame)
  bool chain_needs_start = true;
  double next_cam = cam_dt;
  long frame_idx = 0;
  const auto makeVo = [&](double tc) {
      VoMeasurement m;
      m.stamp = tc;
      ++frame_idx;
      if (inWin(o.outage, tc)) {return std::pair<bool, VoMeasurement>(false, m);}   // no frame delivered
      if (inWin(o.lost, tc) || inWin(o.reinit, tc)) {
        m.quality = VoQuality::kLost;
        m.T_prev_curr = Iso::Identity();
        if (inWin(o.reinit, tc + cam_dt) == false && inWin(o.reinit, tc)) {
          m.reinitialized = true;      // last frame of the re-init window: keyframe re-created here
          t_anchor_frame = tc;
        }
        return std::pair<bool, VoMeasurement>(true, m);
      }
      if (chain_needs_start) {
        m.quality = VoQuality::kOk;
        m.chain_start = true;
        m.cov_prev_curr.setZero();
        chain_needs_start = false;
        t_anchor_frame = tc;
        return std::pair<bool, VoMeasurement>(true, m);
      }
      const Iso Tp = S.cam(t_anchor_frame), Tc = S.cam(tc);
      Iso d = Tp.inverse() * Tc;
      Matrix6d C = Cvo;
      m.quality = VoQuality::kOk;
      if (o.degraded_cov && frame_idx % 5 == 0) {
        m.quality = VoQuality::kDegraded;
        C(0, 0) = 1e2;   // unobserved direction: huge variance along the camera x axis
      }
      Eigen::Matrix<double, 6, 1> xi;
      xi << sd_rho.x() * nd(rng), sd_rho.y() * nd(rng), sd_rho.z() * nd(rng),
        sd_phi.x() * nd(rng), sd_phi.y() * nd(rng), sd_phi.z() * nd(rng);
      // right perturbation: T' = T Exp(xi), first order: R' = R Exp(phi), p' = p + R rho
      d.translation() += d.linear() * xi.head<3>();
      d.linear() = d.linear() * so3Exp(xi.tail<3>()).toRotationMatrix();
      m.T_prev_curr = d;
      m.cov_prev_curr = C;
      t_anchor_frame = tc;
      return std::pair<bool, VoMeasurement>(true, m);
    };

  std::vector<VoMeasurement> early;   // vo_before_imu: frames delivered 0.05 s early
  const long n = static_cast<long>(o.duration / dt);
  for (long k = 0; k <= n; ++k) {
    const double t = static_cast<double>(k) * dt;
    if (o.vo_before_imu) {
      // deliver the frame as soon as the IMU is ~0.05 s away from its stamp
      while (next_cam < t + 0.05 && next_cam < o.duration) {
        const double tc = next_cam;
        next_cam += cam_dt;
        const bool was_outage = inWin(o.outage, tc);
        const auto r = makeVo(tc);
        if (r.first) {pipe.addVo(r.second);}
        if (was_outage) {chain_needs_start = true;}
      }
    }
    pipe.addImu(imuSample(t));
    if (!o.vo_before_imu) {
      while (next_cam < t - 1e-12) {
        const double tc = next_cam;
        next_cam += cam_dt;
        const bool was_outage = inWin(o.outage, tc);
        const auto r = makeVo(tc);
        if (r.first) {pipe.addVo(r.second);}
        if (was_outage) {chain_needs_start = true;}
      }
    }
    collect();
  }
  collect();
  R.init_ok = pipe.running();
  R.out = all;
  R.outputs = all.size();
  if (all.empty()) {return R;}
  const Iso Pg0 = Motion::base(all.front().stamp);
  const Iso Po0 = all.front().T_odom_base;
  double nees_sum = 0;
  std::size_t nees_n = 0;
  for (const VioOutput & x : all) {
    const Iso Pg = Motion::base(x.stamp);
    R.gt_rel.push_back(Pg0.inverse() * Pg);
    const Iso rel_est = Po0.inverse() * x.T_odom_base;
    const Iso rel_gt = Pg0.inverse() * Pg;
    // compare in the start frame
    const double e = (rel_est.translation() - rel_gt.translation()).norm();
    R.final_err = e;
    R.max_err = std::max(R.max_err, e);
    R.final_rot_err_deg = so3Log(Eigen::Quaterniond(rel_est.linear().transpose() * rel_gt.linear())).norm() * 180.0 / M_PI;
    // gravity alignment: z axis of the base in the world
    const double c = (x.T_odom_base.linear().col(2)).dot(Pg.linear().col(2));
    R.tilt_err_deg = std::max(R.tilt_err_deg, std::acos(std::min(1.0, c)) * 180.0 / M_PI);
    if (x.updated || x.gate_rejected) {
      nees_sum += x.mahalanobis2;
      ++nees_n;
    }
    if (x.updated) {++R.updates;}
    if (x.gate_rejected) {++R.gate_rejected;}
  }
  R.mean_nees = nees_n ? nees_sum / static_cast<double>(nees_n) : 0.0;
  {
    const Iso rel_est = Po0.inverse() * all.back().T_odom_base;
    const Eigen::Vector3d e = Po0.linear() * (rel_est.translation() - R.gt_rel.back().translation());   // odom axes
    R.final_pos_nees = e.dot(all.back().cov_pose.topLeftCorner<3, 3>().inverse() * e);
  }
  R.bg_err = (all.back().bias_gyro - o.bg).norm();
  R.ba_err = (all.back().bias_accel - o.ba).norm();
  return R;
}
}  // namespace

TEST(CameraExtrinsic, OpticalDetection)
{
  Iso link = Iso::Identity();
  link.translation() = Eigen::Vector3d(0.2, 0, 0.1);
  const auto a = storeyloc_vo::resolveCameraExtrinsic(link, storeyloc_vo::OpticalMode::kAuto);
  EXPECT_TRUE(a.optical_applied);
  EXPECT_NEAR((a.T_base_optical.linear() - storeyloc_vo::opticalFromLinkRotation()).norm(), 0.0, 1e-12);
  // p3_trim style: the tf already carries the optical quaternion (-0.5, 0.5, -0.5, 0.5)
  Iso opt = Iso::Identity();
  opt.translation() = link.translation();
  opt.linear() = Eigen::Quaterniond(0.5, -0.5, 0.5, -0.5).toRotationMatrix();
  const auto b = storeyloc_vo::resolveCameraExtrinsic(opt, storeyloc_vo::OpticalMode::kAuto);
  EXPECT_FALSE(b.optical_applied);
  EXPECT_NEAR((b.T_base_optical.matrix() - a.T_base_optical.matrix()).norm(), 0.0, 1e-12);   // same frame either way
  EXPECT_TRUE(storeyloc_vo::resolveCameraExtrinsic(link, storeyloc_vo::OpticalMode::kNone).T_base_optical.linear()
    .isApprox(Eigen::Matrix3d::Identity()));
  EXPECT_THROW(storeyloc_vo::parseOpticalMode("maybe"), std::invalid_argument);
}

TEST(VioCov, VoOrderingToEskf)
{
  Matrix6d C = Matrix6d::Zero();
  C.diagonal() << 1, 2, 3, 4, 5, 6;   // [rho; phi]
  C(0, 4) = C(4, 0) = 0.5;
  const Eigen::Matrix3d R = Eigen::AngleAxisd(0.7, Eigen::Vector3d(1, 2, 3).normalized()).toRotationMatrix();
  const Matrix6d E = voCovToEskf(C, R);
  // rotation block = VO rotation block; position block = R Crho R^T; cross = Cphi,rho R^T
  EXPECT_NEAR((E.topLeftCorner<3, 3>() - C.bottomRightCorner<3, 3>()).norm(), 0.0, 1e-12);
  EXPECT_NEAR((E.bottomRightCorner<3, 3>() - R * C.topLeftCorner<3, 3>() * R.transpose()).norm(), 0.0, 1e-12);
  // cross: E(pos, rot) = R * C(rho, phi)
  EXPECT_NEAR((E.bottomLeftCorner<3, 3>() - R * C.topRightCorner<3, 3>()).norm(), 0.0, 1e-12);
}

TEST(VioCov, ComposeMatchesMonteCarlo)
{
  // Perturb T_old (psi, e in world axes) and delta (phi local, e in the previous body frame); compare the sample
  // covariance of the composed pose error with composePoseCov.
  std::mt19937 rng(11);
  std::normal_distribution<double> nd(0.0, 1.0);
  Iso T_old = Iso::Identity();
  T_old.linear() = (Eigen::AngleAxisd(0.8, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX())).toRotationMatrix();
  T_old.translation() = Eigen::Vector3d(3, -1, 0.5);
  Iso d = Iso::Identity();
  d.linear() = (Eigen::AngleAxisd(-0.3, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ())).toRotationMatrix();
  d.translation() = Eigen::Vector3d(0.7, 0.2, -0.1);
  Matrix6d Co = Matrix6d::Zero(), Cd = Matrix6d::Zero();
  Co.diagonal() << 1e-6, 4e-6, 2e-6, 1e-5, 2e-5, 3e-5;
  Cd.diagonal() << 2e-6, 1e-6, 3e-6, 4e-5, 1e-5, 2e-5;
  Cd(0, 4) = Cd(4, 0) = 2e-6;
  const Matrix6d Cc = composePoseCov(Co, T_old, d, Cd);
  Eigen::LLT<Matrix6d> Lo(Co), Ld(Cd);
  const Iso T_new = T_old * d;
  Matrix6d S = Matrix6d::Zero();
  const int N = 40000;
  for (int i = 0; i < N; ++i) {
    Vector6d zo, zd;
    for (int k = 0; k < 6; ++k) {zo(k) = nd(rng); zd(k) = nd(rng);}
    const Vector6d eo = Lo.matrixL() * zo, ed = Ld.matrixL() * zd;
    Iso To = T_old;   // world-axes rotation error, additive position error
    To.linear() = so3Exp(eo.head<3>()).toRotationMatrix() * T_old.linear();
    To.translation() += eo.tail<3>();
    Iso dd = d;       // local rotation error, additive position error in the previous body frame
    dd.linear() = d.linear() * so3Exp(ed.head<3>()).toRotationMatrix();
    dd.translation() += ed.tail<3>();
    const Iso Tt = To * dd;
    Vector6d err;
    err.head<3>() = so3Log(Eigen::Quaterniond(Tt.linear() * T_new.linear().transpose()));
    err.tail<3>() = Tt.translation() - T_new.translation();
    S += err * err.transpose();
  }
  S /= N;
  const double rel = (S - Cc).norm() / Cc.norm();
  std::cout << "[ComposeMC] relative difference sample vs analytic: " << rel << "\n";
  EXPECT_LT(rel, 0.05);
}

TEST(VioPipeline, InitAlignsGravityAndStartsAtOrigin)
{
  Options o;
  o.duration = 6.0;
  const Result r = simulate(o);
  ASSERT_TRUE(r.init_ok);
  ASSERT_GT(r.outputs, 10u);
  // robot is still until t = 3 s: first outputs sit at the origin with a gravity-aligned orientation
  const VioOutput & f = r.out.front();
  std::cout << "[Init] first output t=" << f.stamp << " pos " << f.T_odom_base.translation().transpose() << "\n";
  EXPECT_LT(f.T_odom_base.translation().norm(), 0.01);
  EXPECT_LT(r.tilt_err_deg, 0.3);
  // gravity direction in odom: straight down
  const Eigen::Vector3d g = f.gravity_odom.normalized();
  EXPECT_LT((g - Eigen::Vector3d(0, 0, -1)).norm(), 0.01);
  // yaw 0 at init: base x axis projected on the horizontal plane points to odom +x
  const Eigen::Vector3d x = f.T_odom_base.linear().col(0);
  EXPECT_NEAR(std::atan2(x.y(), x.x()), 0.0, 0.02);
}

TEST(VioPipeline, InitFailsLoudlyWhenNeverStill)
{
  VioConfig cfg;
  cfg.init_timeout_s = 3.0;
  VioPipeline p(cfg);
  p.setExtrinsics(Extrinsics());
  std::mt19937 rng(1);
  std::normal_distribution<double> nd(0.0, 1.0);
  for (int k = 0; k < 2000; ++k) {   // 10 s of vigorous shaking
    ImuSample s;
    s.timestamp_s = k * 0.005;
    s.gyro = Eigen::Vector3d(0.6 * std::sin(0.02 * k), 0.4 * nd(rng), 0.5 * std::cos(0.013 * k));
    s.accel = Eigen::Vector3d(0.0, 0.0, 9.81) + Eigen::Vector3d(2.0 * nd(rng), 2.0 * nd(rng), 2.0 * nd(rng));
    p.addImu(s);
  }
  EXPECT_EQ(p.state(), PipelineState::kInitFailed);
  EXPECT_FALSE(p.failureReason().empty());
  std::cout << "[InitFail] " << p.failureReason() << "\n";
  EXPECT_TRUE(p.takeOutputs().empty());
}

TEST(VioPipeline, EndToEndFramesBiasFree)
{
  Options o;   // realistic per-frame VO noise (anisotropic): the error is a random walk, compare with the reported covariance
  double nees = 0, pos_nees = 0;
  const int seeds = 5;
  for (int k = 1; k <= seeds; ++k) {
    o.seed = static_cast<unsigned>(k);
    const Result r = simulate(o);
    ASSERT_TRUE(r.init_ok);
    std::cout << "[E2E bias-free seed " << k << "] outputs " << r.outputs << " updates " << r.updates << " gate rejected "
              << r.gate_rejected << "  final pos err " << r.final_err << " m, final rot err " << r.final_rot_err_deg
              << " deg, max tilt err " << r.tilt_err_deg << " deg, mean innovation NEES " << r.mean_nees
              << " (expect ~6), final position NEES " << r.final_pos_nees << " (3 dof)\n";
    nees += r.mean_nees;
    pos_nees += r.final_pos_nees;
    EXPECT_LT(r.final_rot_err_deg, 2.0);
    EXPECT_LT(r.tilt_err_deg, 0.5);
    EXPECT_LE(r.gate_rejected, 3u);
    EXPECT_GT(r.out.back().cov_pose(0, 0) + r.out.back().cov_pose(1, 1), r.out[20].cov_pose(0, 0) + r.out[20].cov_pose(1, 1));
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es(r.out.back().cov_pose);
    EXPECT_GT(es.eigenvalues().minCoeff(), -1e-12);
  }
  nees /= seeds;
  pos_nees /= seeds;
  EXPECT_GT(nees, 4.0);   // the reordered covariance matches the injected noise (axes not permuted)
  EXPECT_LT(nees, 8.0);
  // Known limitation (documented): the chained pose covariance sums the per-frame shift covariances as if the deltas were
  // independent; errors of consecutive deltas are positively correlated (shared velocity/bias error), so the chained
  // position covariance is optimistic over long chains. Only reported here, not asserted.
  std::cout << "[E2E] mean final position NEES of the chained covariance: " << pos_nees << " (3 dof; optimistic by design)\n";
  // low noise: accuracy of the frame conversions themselves (1 mm per frame)
  Options a;
  a.vo_noise = 0.1;
  const Result lo = simulate(a);
  std::cout << "[E2E low noise] max pos err " << lo.max_err << " m\n";
  EXPECT_LT(lo.max_err, 0.06);
}

TEST(VioPipeline, WrongExtrinsicIsDetectable)
{
  // Control: without the optical rotation the very same data must NOT fit (the tests are sensitive to the convention).
  Options o;
  o.vo_noise = 0.1;
  o.duration = 25.0;
  Options w = o;
  w.wrong_extrinsic = true;
  const Result good = simulate(o), bad = simulate(w);
  std::cout << "[Extrinsic control] correct: max err " << good.max_err << " m, wrong (no optical rotation): max err "
            << bad.max_err << " m, gate rejected " << bad.gate_rejected << "\n";
  EXPECT_GT(bad.max_err, 5.0 * good.max_err);
}

TEST(VioPipeline, BiasesRecovered)
{
  Options o;
  o.vo_noise = 0.1;
  o.duration = 60.0;
  o.bg = Eigen::Vector3d(0.004, -0.003, 0.002);
  o.ba = Eigen::Vector3d(-0.04, 0.03, -0.06);
  const Result r = simulate(o);
  ASSERT_TRUE(r.init_ok);
  std::cout << "[Bias] rejected " << r.gate_rejected << " nees " << r.mean_nees << " max pos err " << r.max_err << " m, gyro bias err " << r.bg_err << " rad/s, accel bias err " << r.ba_err
            << " m/s^2 (final)\n";
  EXPECT_LT(r.max_err, 0.08);
  EXPECT_LT(r.bg_err, 0.001);
}

TEST(VioPipeline, LostFramesAreBridgedByImu)
{
  Options o;
  o.vo_noise = 0.1;
  o.duration = 45.0;
  o.lost = {{15.0, 17.0}};          // recovery against the old keyframe: delta spans the last good frame
  Options b = o;
  b.lost.clear();
  b.reinit = {{25.0, 28.0}};        // keyframe re-initialised on the last LOST frame (3 s of unmeasured motion)
  const Result r = simulate(o), q = simulate(b);
  std::cout << "[LOST a] max err " << r.max_err << " final " << r.final_err << " rejected " << r.gate_rejected
            << "; [LOST b reinit] max err " << q.max_err << " final " << q.final_err << " rejected " << q.gate_rejected << "\n";
  EXPECT_LT(r.max_err, 0.08);
  EXPECT_LT(q.max_err, 0.10);
  EXPECT_LE(r.gate_rejected, 3u);
  // during the LOST stretch the pipeline still outputs (predicted) poses and the covariance grows
  double c_start = 0, c_end = 0;
  for (const VioOutput & x : r.out) {
    if (x.vo_quality == VoQuality::kLost && !x.shifted) {
      if (c_start == 0) {c_start = x.cov_pose(0, 0) + x.cov_pose(1, 1);}
      c_end = x.cov_pose(0, 0) + x.cov_pose(1, 1);
      EXPECT_GT(x.bridging_s, 0.0);
    }
  }
  EXPECT_GT(c_end, c_start);
  EXPECT_GT(c_start, 0.0);
}

TEST(VioPipeline, CameraOutageWithChainRestart)
{
  Options o;
  o.vo_noise = 0.1;
  o.duration = 45.0;
  o.outage = {{18.0, 21.0}};
  const Result r = simulate(o);
  ASSERT_TRUE(r.init_ok);
  std::cout << "[Outage 3 s] max err " << r.max_err << " m final " << r.final_err << " rejected " << r.gate_rejected << "\n";
  EXPECT_LT(r.max_err, 0.15);
}

TEST(VioPipeline, DegradedFramesWithHugeCovarianceAreHarmless)
{
  Options o;
  o.vo_noise = 0.1;
  o.degraded_cov = true;
  const Result r = simulate(o);
  Options n = o;
  n.degraded_cov = false;
  const Result base = simulate(n);
  std::cout << "[Degraded] max err " << r.max_err << " vs " << base.max_err << " without degraded frames, rejected "
            << r.gate_rejected << "\n";
  EXPECT_LT(r.max_err, 0.08);
  EXPECT_LE(r.gate_rejected, 3u);
}

TEST(VioPipeline, VoDeliveredBeforeImuGivesSameResult)
{
  Options a;
  a.vo_noise = 0.1;
  a.duration = 20.0;
  Options b = a;
  b.vo_before_imu = true;
  const Result ra = simulate(a), rb = simulate(b);
  ASSERT_TRUE(ra.init_ok && rb.init_ok);
  ASSERT_GT(ra.outputs, 100u);
  // identical noise sequence is not guaranteed (rng consumption order differs), so compare accuracy and counts
  std::cout << "[Queue] imu-first max err " << ra.max_err << ", vo-first max err " << rb.max_err << ", outputs " << ra.outputs
            << " / " << rb.outputs << "\n";
  EXPECT_LT(rb.max_err, 0.08);
  EXPECT_LE(std::abs(static_cast<long>(ra.outputs) - static_cast<long>(rb.outputs)), 2L);
}

TEST(VioPipeline, RigVibrationIsAveragedOut)
{
  Options o;
  o.vo_noise = 0.1;
  o.duration = 30.0;
  o.vibration = 1.7;
  o.cfg.imu_avg_window_s = 0.02;
  Options raw = o;
  raw.cfg.imu_avg_window_s = 0.0;
  const Result a = simulate(o), b = simulate(raw);
  std::cout << "[Vibration 1.7 m/s^2 @50 Hz] with 20 ms averaging: max err " << a.max_err << " m, rejected " << a.gate_rejected
            << "; without: max err " << b.max_err << " m, rejected " << b.gate_rejected << "\n";
  EXPECT_LT(a.max_err, 0.08);
  EXPECT_LE(a.gate_rejected, 3u);
}

TEST(VioPipeline, FrozenBiasesStillRun)
{
  Options o;
  o.vo_noise = 0.1;
  o.duration = 25.0;
  o.cfg.freeze_biases = true;
  const Result r = simulate(o);
  ASSERT_TRUE(r.init_ok);
  EXPECT_LT(r.max_err, 0.08);
  EXPECT_LT(r.out.back().sigma_bias_accel.norm(), 1e-3);
}

TEST(VioConfig, NamedParameters)
{
  VioConfig c;
  EXPECT_TRUE(c.set("vo_cov_scale", 0.4));
  EXPECT_NEAR(c.vo_cov_scale, 0.4, 1e-12);
  EXPECT_TRUE(c.set("accel_noise_density", 1e-3));
  EXPECT_NEAR(c.eskf.accel_noise_density, 1e-3, 1e-12);
  EXPECT_TRUE(c.set("use_degraded", 0.0));
  EXPECT_FALSE(c.use_degraded);
  EXPECT_TRUE(c.applyProfile("sim_rig"));
  EXPECT_NEAR(c.eskf.accel_noise_axis_scale.x(), 50.0, 1e-12);
  EXPECT_NEAR(c.init_window_s, 4.0, 1e-12);
  EXPECT_FALSE(c.applyProfile("nope"));
  EXPECT_TRUE(c.set("accel_noise_scale_y", 2.0));
  EXPECT_FALSE(c.set("no_such_param", 1.0));
  EXPECT_EQ(c.asMap().size(), VioConfig::keys().size());
}
