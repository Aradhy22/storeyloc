// Synthetic tests for storeyloc_vio::Eskf. All use fixed RNG seeds and an analytic
// trajectory; specific force = R^T (a - g), gyro = body angular rate.
#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <random>

#include "storeyloc_vio/eskf.hpp"

using namespace storeyloc_vio;  // NOLINT

namespace
{
const Eigen::Vector3d kGravityWorld(0.0, 0.0, -9.81);

// Smooth 3D trajectory with yaw rotation and small roll/pitch wobble (z up).
struct Trajectory
{
  Eigen::Vector3d pos(double t) const
  {
    return {2.0 * std::sin(0.5 * t), 1.5 * std::sin(0.4 * t + 0.5), 0.5 * std::sin(0.3 * t)};
  }
  Eigen::Vector3d vel(double t) const
  {
    return {1.0 * std::cos(0.5 * t), 0.6 * std::cos(0.4 * t + 0.5), 0.15 * std::cos(0.3 * t)};
  }
  Eigen::Vector3d acc(double t) const
  {
    return {-0.5 * std::sin(0.5 * t), -0.24 * std::sin(0.4 * t + 0.5), -0.045 * std::sin(0.3 * t)};
  }
  Eigen::Matrix3d rot(double t) const
  {
    return (Eigen::AngleAxisd(0.3 * t, Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(0.15 * std::sin(0.6 * t), Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(0.15 * std::sin(0.45 * t + 1.0), Eigen::Vector3d::UnitX()))
           .toRotationMatrix();
  }
  Eigen::Vector3d gyro(double t) const  // body angular rate, central difference
  {
    const double h = 1e-5;
    const Eigen::Matrix3d d = rot(t - h).transpose() * rot(t + h);
    return so3Log(Eigen::Quaterniond(d)) / (2.0 * h);
  }
  Eigen::Vector3d specificForce(double t) const {return rot(t).transpose() * (acc(t) - kGravityWorld);}
  Eigen::Isometry3d pose(double t) const
  {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = rot(t);
    T.translation() = pos(t);
    return T;
  }
};

struct Scenario
{
  double duration = 60.0;
  bool updates = true;
  double imu_rate = 200.0, cam_rate = 15.0;
  Eigen::Vector3d bg = Eigen::Vector3d::Zero(), ba = Eigen::Vector3d::Zero();
  double meas_rot_std = 0.002, meas_pos_std = 0.003;
  double imu_noise_scale = 1.0;  // 0 = noise-free IMU
  double meas_noise_scale = 1.0;
  unsigned seed = 1;
  EskfConfig cfg;
};

struct Outcome
{
  double final_pos_err = 0, max_pos_err = 0, final_rot_err = 0;
  double bg_err = 0, ba_err = 0, gravity_err_deg = 0;
  std::size_t accepted = 0, rejected = 0, gaps = 0;
  double min_eig = 1e9, max_asym = 0;
  bool llt_ok = true;
};

Matrix6d measCov(const Scenario & s)
{
  Matrix6d R = Matrix6d::Zero();
  R.topLeftCorner<3, 3>().diagonal().setConstant(s.meas_rot_std * s.meas_rot_std);
  R.bottomRightCorner<3, 3>().diagonal().setConstant(s.meas_pos_std * s.meas_pos_std);
  return R;
}

void checkCov(const Eskf & f, Outcome & o)
{
  const CovarianceMatrix & P = f.covariance();
  o.max_asym = std::max(o.max_asym, (P - P.transpose()).cwiseAbs().maxCoeff());
  Eigen::SelfAdjointEigenSolver<CovarianceMatrix> es(P);
  o.min_eig = std::min(o.min_eig, es.eigenvalues().minCoeff());
  Eigen::LLT<CovarianceMatrix> llt(P + 1e-12 * CovarianceMatrix::Identity());
  if (llt.info() != Eigen::Success) {o.llt_ok = false;}
}

// Runs the scenario; the filter starts at t = 0 with the true velocity and gravity.
Outcome run(const Scenario & s, Eskf & filter, PoseChain & chain, const Trajectory & traj)
{
  std::mt19937 rng(s.seed);
  std::normal_distribution<double> nd(0.0, 1.0);
  const auto randv = [&](double sd) {
      return Eigen::Vector3d(sd * nd(rng), sd * nd(rng), sd * nd(rng));
    };
  Outcome o;
  const double dt = 1.0 / s.imu_rate;
  const EskfConfig & c = filter.config();
  const double gyro_sd = s.imu_noise_scale * c.gyro_noise_density / std::sqrt(dt);
  const double acc_sd = s.imu_noise_scale * c.accel_noise_density / std::sqrt(dt);

  const Eigen::Isometry3d T0 = traj.pose(0.0);
  filter.initialize(0.0, T0.linear().transpose() * traj.vel(0.0),
    T0.linear().transpose() * kGravityWorld);
  chain = PoseChain(T0);
  const Matrix6d R = measCov(s);

  double t_ref = 0.0, next_cam = 1.0 / s.cam_rate;
  const auto world_pos_est = [&]() {
      return s.updates ? Eigen::Vector3d(chain.pose().translation()) :
             Eigen::Vector3d(T0 * filter.state().position);
    };
  const auto world_rot_est = [&]() {
      return s.updates ? Eigen::Matrix3d(chain.pose().linear()) :
             Eigen::Matrix3d(T0.linear() * filter.state().q_wb.toRotationMatrix());
    };
  const auto record = [&](double t) {
      const double e = (world_pos_est() - traj.pos(t)).norm();
      o.final_pos_err = e;
      o.max_pos_err = std::max(o.max_pos_err, e);
      o.final_rot_err = so3Log(Eigen::Quaterniond(world_rot_est().transpose() * traj.rot(t))).norm();
    };

  const long n = static_cast<long>(s.duration * s.imu_rate);
  for (long k = 0; k <= n; ++k) {
    const double t = static_cast<double>(k) * dt;
    while (s.updates && next_cam < t - 1e-12) {
      const double tc = next_cam;
      const Eigen::Isometry3d d = traj.pose(t_ref).inverse() * traj.pose(tc);
      const Eigen::Vector3d rn = randv(s.meas_noise_scale * s.meas_rot_std);
      const Eigen::Vector3d pn = randv(s.meas_noise_scale * s.meas_pos_std);
      const Eigen::Quaterniond q = Eigen::Quaterniond(d.linear()) * so3Exp(rn);
      // Emulate an IMU reading interpolated to the camera time (as a node would do).
      ImuSample ic;
      ic.timestamp_s = tc;
      ic.gyro = traj.gyro(tc) + s.bg + randv(gyro_sd);
      ic.accel = traj.specificForce(tc) + s.ba + randv(acc_sd);
      filter.imuPropagate(ic);
      const auto res = filter.updateRelativePose(t_ref, tc, q, d.translation() + pn, R);
      if (res.accepted) {++o.accepted;} else {++o.rejected;}
      chain.apply(filter.shiftReferenceFrame());
      checkCov(filter, o);
      t_ref = tc;
      next_cam += 1.0 / s.cam_rate;
      record(tc);
    }
    ImuSample imu;
    imu.timestamp_s = t;
    imu.gyro = traj.gyro(t) + s.bg + randv(gyro_sd);
    imu.accel = traj.specificForce(t) + s.ba + randv(acc_sd);
    filter.imuPropagate(imu);
  }
  if (!s.updates) {record(s.duration);}
  o.gaps = filter.imuGaps();
  o.bg_err = (filter.state().bias_gyro - s.bg).norm();
  o.ba_err = (filter.state().bias_accel - s.ba).norm();
  return o;
}

double angleDeg(const Eigen::Vector3d & a, const Eigen::Vector3d & b)
{
  return std::acos(std::min(1.0, a.normalized().dot(b.normalized()))) * 180.0 / M_PI;
}
}  // namespace

// Stationary scenario shared by the accuracy test and the consistency test.
struct StationaryOut
{
  double g0 = 0, bg0 = 0, align = 0, g_end = 0, bg_end = 0, max_drift = 0, v_nees = 0;
  std::size_t accepted = 0, rejected = 0;
};

StationaryOut runStationary(unsigned seed, double duration)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> nd(0.0, 1.0);
  EskfConfig cfg;
  const double dt = 0.005;
  const Eigen::Matrix3d R0 =
    (Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()) *
    Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY())).toRotationMatrix();
  const Eigen::Vector3d g_body = R0.transpose() * kGravityWorld;
  const Eigen::Vector3d bg(0.004, -0.002, 0.003);
  const double gsd = cfg.gyro_noise_density / std::sqrt(dt), asd = cfg.accel_noise_density / std::sqrt(dt);
  const auto sample = [&](double t) {
      ImuSample s;
      s.timestamp_s = t;
      s.gyro = bg + Eigen::Vector3d(nd(rng), nd(rng), nd(rng)) * gsd;
      s.accel = -g_body + Eigen::Vector3d(nd(rng), nd(rng), nd(rng)) * asd;
      return s;
    };
  std::vector<ImuSample> window;
  for (int k = 0; k < 200; ++k) {window.push_back(sample(k * dt));}

  StationaryOut o;
  Eskf f(cfg);
  const StaticInitResult init = f.initializeStatic(window);
  EXPECT_TRUE(init.ok());
  o.g0 = angleDeg(init.gravity_body, g_body);
  o.bg0 = (init.gyro_bias - bg).norm();
  const PoseChain chain0 = PoseChain::fromStaticInit(init);
  o.align = angleDeg(chain0.pose().linear() * init.gravity_body, Eigen::Vector3d(0, 0, -1));

  Matrix6d R = Matrix6d::Zero();
  R.topLeftCorner<3, 3>().diagonal().setConstant(0.002 * 0.002);
  R.bottomRightCorner<3, 3>().diagonal().setConstant(0.003 * 0.003);
  PoseChain chain = chain0;
  double t_ref = window.back().timestamp_s, next_cam = t_ref + 1.0 / 15.0;
  const double t_end = t_ref + duration;
  for (double t = t_ref + dt; t <= t_end; t += dt) {
    while (next_cam < t) {
      f.imuPropagate(sample(next_cam));   // reading at the camera time
      const Eigen::Vector3d pn(nd(rng), nd(rng), nd(rng)), rn(nd(rng), nd(rng), nd(rng));
      f.updateRelativePose(t_ref, next_cam, so3Exp(0.002 * rn), 0.003 * pn, R);
      chain.apply(f.shiftReferenceFrame());
      t_ref = next_cam;
      next_cam += 1.0 / 15.0;
      o.max_drift = std::max(o.max_drift, chain.pose().translation().norm());
    }
    f.imuPropagate(sample(t));
  }
  o.g_end = angleDeg(f.state().gravity, g_body);
  o.bg_end = (f.state().bias_gyro - bg).norm();
  const Eigen::Vector3d v = f.state().velocity;   // true velocity is zero
  o.v_nees = v.dot(f.covariance().block<3, 3>(6, 6).inverse() * v);
  o.accepted = f.acceptedUpdates();
  o.rejected = f.rejectedUpdates();
  return o;
}

// a. Stationary: static init + identity relative-pose updates.
TEST(Eskf, Stationary)
{
  const StationaryOut o = runStationary(7, 30.0);
  std::cout << "[Stationary] init gravity err " << o.g0 << " deg (<0.5), gyro bias err " << o.bg0
            << " (<0.002), world alignment err " << o.align << " deg (<0.5); after 30 s: gravity err "
            << o.g_end << " deg (<0.5), max position drift " << o.max_drift << " m (<0.5), gyro bias err "
            << o.bg_end << " (<0.002), accepted " << o.accepted << " rejected " << o.rejected << "\n";
  EXPECT_LT(o.g0, 0.5);
  EXPECT_LT(o.bg0, 0.002);
  EXPECT_LT(o.align, 0.5);
  EXPECT_LT(o.g_end, 0.5);
  EXPECT_LT(o.max_drift, 0.5);
  EXPECT_LT(o.bg_end, 0.002);
  EXPECT_LE(o.rejected, 2u);
}

// Consistency: the final velocity error (truth 0) normalized by P_vv over 30 seeds.
// A consistent filter gives a mean NEES of ~3 (3 dof).
TEST(Eskf, StationaryVelocityConsistency)
{
  double sum = 0, drift = 0;
  const int n = 30;
  for (int k = 0; k < n; ++k) {
    const StationaryOut o = runStationary(100 + k, 30.0);
    sum += o.v_nees;
    drift = std::max(drift, o.max_drift);
  }
  std::cout << "[StationaryVelocityConsistency] mean velocity NEES over " << n << " seeds " << sum / n
            << " (expected ~3, asserted in [1.5, 6]), worst max drift " << drift << " m\n";
  EXPECT_GT(sum / n, 1.5);
  EXPECT_LT(sum / n, 6.0);
}

TEST(Eskf, StaticInitRejectsMotion)
{
  std::mt19937 rng(3);
  std::normal_distribution<double> nd(0.0, 1.0);
  const auto make = [&](double rot_rate, double acc_amp) {
      std::vector<ImuSample> w;
      for (int k = 0; k < 200; ++k) {
        ImuSample s;
        s.timestamp_s = k * 0.005;
        s.gyro = Eigen::Vector3d(0, 0, rot_rate) + 0.01 * Eigen::Vector3d(nd(rng), nd(rng), nd(rng));
        s.accel = Eigen::Vector3d(0, 0, 9.81 + acc_amp * std::sin(8.0 * s.timestamp_s)) +
          0.02 * Eigen::Vector3d(nd(rng), nd(rng), nd(rng));
        w.push_back(s);
      }
      return w;
    };
  Eskf f;
  EXPECT_EQ(f.initializeStatic(make(0.0, 0.0)).status, StaticInitStatus::kOk);
  Eskf f2;
  EXPECT_EQ(f2.initializeStatic(make(0.5, 0.0)).status, StaticInitStatus::kGyroNotStill);
  EXPECT_FALSE(f2.initialized());
  EXPECT_EQ(f2.initializeStatic(make(0.0, 3.0)).status, StaticInitStatus::kAccelNotConstant);
  EXPECT_FALSE(f2.initialized());
  auto small = make(0.0, 0.0);
  small.resize(10);
  EXPECT_EQ(f2.initializeStatic(small).status, StaticInitStatus::kTooFewSamples);
}

// b. Bias recovery with a 3D trajectory and 15 Hz relative-pose updates.
TEST(Eskf, BiasRecovery)
{
  Trajectory traj;
  Scenario s;
  s.duration = 60.0;
  s.bg = Eigen::Vector3d(0.01, 0.01, 0.01);
  s.ba = Eigen::Vector3d(0.1, 0.1, 0.1) / std::sqrt(3.0);  // |ba| = 0.1 m/s^2
  Eskf f(s.cfg);
  PoseChain chain;
  const Outcome o = run(s, f, chain, traj);
  const Eigen::Vector3d bg_e = f.state().bias_gyro, ba_e = f.state().bias_accel;
  std::cout << "[BiasRecovery] 60 s: gyro bias err " << o.bg_err << " rad/s (<0.001; started at 0, true |bg|="
            << s.bg.norm() << "), accel bias err " << o.ba_err << " m/s^2 (<0.02; true |ba|=" << s.ba.norm()
            << "), final pos err " << o.final_pos_err << " m, accepted " << o.accepted << " rejected "
            << o.rejected << "\n  bg_est " << bg_e.transpose() << " ba_est " << ba_e.transpose() << "\n";
  EXPECT_LT(o.bg_err, 0.001);
  EXPECT_LT(o.ba_err, 0.02);
  // A consistent filter rejects ~0.1 % of good updates at the 99.9 % gate; allow 0.5 %.
  EXPECT_LE(o.rejected, (o.accepted + o.rejected) / 200);
}

// c. Dead reckoning vs fused.
TEST(Eskf, DeadReckoningVsFused)
{
  Trajectory traj;
  Scenario s;
  s.duration = 60.0;
  s.bg = Eigen::Vector3d(0.01, 0.01, 0.01);
  s.ba = Eigen::Vector3d(0.1, 0.1, 0.1) / std::sqrt(3.0);
  Scenario sd = s;
  sd.updates = false;
  Eskf fd(sd.cfg), ff(s.cfg);
  PoseChain cd, cf;
  const Outcome od = run(sd, fd, cd, traj);
  const Outcome of = run(s, ff, cf, traj);
  std::cout << "[DeadReckoningVsFused] 60 s: dead-reckoning final pos err " << od.final_pos_err
            << " m (>20), fused max pos err " << of.max_pos_err << " m (<0.5), fused final " << of.final_pos_err
            << " m, fused final rot err " << of.final_rot_err << " rad (<0.1), dead-reckoning final rot err "
            << od.final_rot_err << " rad\n";
  EXPECT_GT(od.final_pos_err, 20.0);
  EXPECT_GT(od.final_pos_err, 20.0 * of.final_pos_err);
  EXPECT_LT(of.max_pos_err, 0.5);
  EXPECT_LT(of.final_rot_err, 0.1);

  // Error growth: dead reckoning error at 60 s exceeds that of a 20 s run.
  Scenario s20 = sd;
  s20.duration = 20.0;
  Eskf f20(s20.cfg);
  PoseChain c20;
  const Outcome o20 = run(s20, f20, c20, traj);
  std::cout << "  dead-reckoning final err at 20 s " << o20.final_pos_err << " m (< err at 60 s)\n";
  EXPECT_LT(o20.final_pos_err, od.final_pos_err);
}

// PoseChain: with perfect IMU and measurements the chained world pose follows the truth.
TEST(Eskf, PoseChainNoiseFree)
{
  Trajectory traj;
  Scenario s;
  s.duration = 20.0;
  s.imu_noise_scale = 0.0;
  s.meas_noise_scale = 0.0;
  Eskf f(s.cfg);
  PoseChain chain;
  const Outcome o = run(s, f, chain, traj);
  const Matrix6d C = chain.lastDeltaCovariance();
  Eigen::SelfAdjointEigenSolver<Matrix6d> es(C);
  std::cout << "[PoseChainNoiseFree] max pos err " << o.max_pos_err << " m (<0.01), final rot err "
            << o.final_rot_err << " rad (<0.01), chain deltas " << chain.count()
            << ", last delta cov min eig " << es.eigenvalues().minCoeff() << " (>=0), trace " << C.trace() << "\n";
  EXPECT_LT(o.max_pos_err, 0.01);
  EXPECT_LT(o.final_rot_err, 0.01);
  EXPECT_GT(chain.count(), 250u);
  EXPECT_GE(es.eigenvalues().minCoeff(), -1e-15);
  EXPECT_GT(C.trace(), 0.0);
  EXPECT_LT((C - C.transpose()).cwiseAbs().maxCoeff(), 1e-15);
}

// d. IMU gap.
TEST(Eskf, GapHandling)
{
  Trajectory traj;
  Scenario s;
  s.duration = 10.0;
  Eskf f(s.cfg);
  PoseChain chain;
  run(s, f, chain, traj);   // warm up, then continue manually
  ASSERT_EQ(f.imuGaps(), 0u);
  const double t0 = f.state().timestamp_s;
  const double t_ref = f.referenceTime();
  // last IMU sample at t0; next one arrives 0.5 s later (no samples in between).
  const double t1 = t0 + 0.5;
  const double tr_before = f.covariance().trace();
  const Eigen::Matrix3d Pth_before = f.covariance().block<3, 3>(0, 0);
  ImuSample imu;
  imu.timestamp_s = t1;
  imu.gyro = traj.gyro(t1) + s.bg;
  imu.accel = traj.specificForce(t1) + s.ba;
  f.imuPropagate(imu);
  const Eigen::Matrix3d Pth_after = f.covariance().block<3, 3>(0, 0);
  const Eigen::Isometry3d d = traj.pose(t_ref).inverse() * traj.pose(t1);
  Matrix6d R = Matrix6d::Zero();
  R.topLeftCorner<3, 3>().diagonal().setConstant(0.002 * 0.002);
  R.bottomRightCorner<3, 3>().diagonal().setConstant(0.003 * 0.003);
  const auto res = f.updateRelativePose(t_ref, t1, Eigen::Quaterniond(d.linear()), d.translation(), R);
  std::cout << "[GapHandling] gaps " << f.imuGaps() << " (==1), rot cov trace before " << Pth_before.trace()
            << " after gap " << Pth_after.trace() << " (>0.1: 3*0.2^2=0.12 added), total trace " << tr_before
            << " -> " << f.covariance().trace() << ", update status accepted=" << res.accepted
            << " mahalanobis2 " << res.mahalanobis2 << " (gate " << f.config().chi2_gate << ", skipped="
            << res.gate_skipped << ")\n";
  EXPECT_EQ(f.imuGaps(), 1u);
  EXPECT_GT(Pth_after.trace() - Pth_before.trace(), 0.1);
  EXPECT_TRUE(res.accepted);
}

// e. Chi2 gate.
TEST(Eskf, Chi2Gate)
{
  Trajectory traj;
  Scenario s;
  s.duration = 10.0;
  Eskf f(s.cfg);
  PoseChain chain;
  const Outcome o = run(s, f, chain, traj);
  EXPECT_LE(o.rejected, (o.accepted + o.rejected) / 200);  // normal updates accepted
  const double t_ref = f.referenceTime();
  const double t1 = t_ref + 1.0 / 15.0;
  ImuSample imu;
  for (double t = f.state().timestamp_s + 0.005; t < t1; t += 0.005) {
    imu.timestamp_s = t;
    imu.gyro = traj.gyro(t) + s.bg;
    imu.accel = traj.specificForce(t) + s.ba;
    f.imuPropagate(imu);
  }
  f.propagateTo(t1);
  const Eigen::Isometry3d d = traj.pose(t_ref).inverse() * traj.pose(t1);
  const Matrix6d R = measCov(s);
  const FilterState before = f.state();
  const CovarianceMatrix P_before = f.covariance();
  const auto bad = f.updateRelativePose(t_ref, t1, Eigen::Quaterniond(d.linear()),
      d.translation() + Eigen::Vector3d(2.0, 0, 0), R);
  const bool unchanged = (f.state().position - before.position).norm() == 0.0 &&
    (f.covariance() - P_before).norm() == 0.0 && f.state().q_wb.coeffs() == before.q_wb.coeffs();
  const auto good = f.updateRelativePose(t_ref, t1, Eigen::Quaterniond(d.linear()), d.translation(), R);
  std::cout << "[Chi2Gate] outlier (2 m jump) mahalanobis2 " << bad.mahalanobis2 << " (gate "
            << f.config().chi2_gate << ", must exceed), accepted=" << bad.accepted << ", state unchanged="
            << unchanged << "; normal update mahalanobis2 " << good.mahalanobis2 << " accepted=" << good.accepted
            << "; rejected counter " << f.rejectedUpdates() << "\n";
  EXPECT_FALSE(bad.accepted);
  EXPECT_EQ(bad.status, UpdateStatus::kGateRejected);
  EXPECT_GT(bad.mahalanobis2, f.config().chi2_gate);
  EXPECT_TRUE(unchanged);
  EXPECT_TRUE(good.accepted);
  EXPECT_LT(good.mahalanobis2, f.config().chi2_gate);
  EXPECT_EQ(f.rejectedUpdates(), 1u);

  // Start-time bookkeeping: a measurement not starting at the reference time is refused.
  const auto mism = f.updateRelativePose(t_ref - 0.5, t1, Eigen::Quaterniond::Identity(),
      Eigen::Vector3d::Zero(), R);
  EXPECT_EQ(mism.status, UpdateStatus::kStartTimeMismatch);
}

// f. Covariance health over a long run, with and without reset Jacobian.
TEST(Eskf, CovarianceHealthAndResetJacobian)
{
  Trajectory traj;
  Scenario s;
  s.duration = 300.0;
  s.bg = Eigen::Vector3d(0.01, 0.01, 0.01);
  s.ba = Eigen::Vector3d(0.1, 0.1, 0.1) / std::sqrt(3.0);
  Eskf f(s.cfg);
  PoseChain chain;
  const Outcome o = run(s, f, chain, traj);

  Scenario s2 = s;
  s2.cfg.use_reset_jacobian = false;
  Eskf f2(s2.cfg);
  PoseChain chain2;
  const Outcome o2 = run(s2, f2, chain2, traj);
  const double diff = (f.covariance() - f2.covariance()).norm() / f2.covariance().norm();
  std::cout << "[CovarianceHealth] 300 s with reset: max asymmetry " << o.max_asym << " (<1e-15), min eig "
            << o.min_eig << " (>-1e-12), LLT ok " << o.llt_ok << ", final pos err " << o.final_pos_err
            << " m (<0.5), rejected " << o.rejected << "; without reset: min eig " << o2.min_eig
            << " final pos err " << o2.final_pos_err << " rejected " << o2.rejected << "\n";
  std::cout << "  relative |P_reset - P_noreset| at end " << diff << "\n";
  for (const Outcome * x : {&o, &o2}) {
    EXPECT_LT(x->max_asym, 1e-15);
    EXPECT_GT(x->min_eig, -1e-12);
    EXPECT_TRUE(x->llt_ok);
  }
  EXPECT_LT(o.final_pos_err, 0.5);
  EXPECT_LT(o.bg_err, 0.001);
  EXPECT_LE(o.rejected, (o.accepted + o.rejected) / 200);  // expected ~0.1 % at the 99.9 % gate
  EXPECT_GT(diff, 0.0);  // the reset Jacobian is actually applied
}

// Sensor -> body delta conversion: exact for poses, first-order exact for covariance.
TEST(Eskf, SensorDeltaToBody)
{
  Trajectory traj;
  Eigen::Isometry3d E = Eigen::Isometry3d::Identity();   // T_body_sensor (camera-like, with lever arm)
  E.linear() = (Eigen::AngleAxisd(-M_PI / 2, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(-M_PI / 2, Eigen::Vector3d::UnitX())).toRotationMatrix();
  E.translation() = Eigen::Vector3d(0.3, -0.1, 0.5);
  const double t0 = 3.0, t1 = 3.4;
  const Eigen::Isometry3d Sdelta = (traj.pose(t0) * E).inverse() * (traj.pose(t1) * E);
  const Eigen::Isometry3d Bdelta = traj.pose(t0).inverse() * traj.pose(t1);
  Matrix6d C = Matrix6d::Identity();
  const BodyDelta bd = sensorDeltaToBody(E, Sdelta, C);
  const double rot_err = so3Log(bd.rotation.conjugate() * Eigen::Quaterniond(Bdelta.linear())).norm();
  const double pos_err = (bd.position - Bdelta.translation()).norm();

  // Covariance Jacobian vs finite perturbation of the sensor delta.
  const double eps = 1e-6;
  Vector6d e;
  e << 0.3, -0.5, 0.2, 0.4, 0.1, -0.6;
  e.normalize();
  Eigen::Isometry3d Sp = Sdelta;
  Sp.linear() = Sdelta.linear() * so3Exp(eps * e.head<3>()).toRotationMatrix();
  Sp.translation() = Sdelta.translation() + eps * e.tail<3>();
  const Eigen::Isometry3d Bp = E * Sp * E.inverse();
  Vector6d db;
  db.head<3>() = so3Log(Eigen::Quaterniond(Bdelta.linear().transpose() * Bp.linear()));
  db.tail<3>() = Bp.translation() - Bdelta.translation();
  db /= eps;
  const BodyDelta bd2 = sensorDeltaToBody(E, Sdelta, e * e.transpose());
  const double cov_err = (bd2.covariance - db * db.transpose()).norm();
  std::cout << "[SensorDeltaToBody] rot err " << rot_err << " (<1e-9), pos err " << pos_err
            << " (<1e-9), covariance Jacobian mismatch " << cov_err << " (<1e-4, |db|^2=" << db.squaredNorm()
            << ")\n";
  EXPECT_LT(rot_err, 1e-9);
  EXPECT_LT(pos_err, 1e-9);
  EXPECT_LT(cov_err, 1e-4);
}
