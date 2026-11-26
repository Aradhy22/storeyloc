#include "storeyloc_vo/rgbd_odometry.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

namespace storeyloc_vo
{

namespace
{
Eigen::Matrix3d Matrix3dSym(const Eigen::Matrix3d & m) {return 0.5 * (m + m.transpose());}

Eigen::Matrix3d skew(const Eigen::Vector3d & v)
{
  Eigen::Matrix3d m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}

Eigen::Isometry3d fromRvecTvec(const cv::Mat & rvec, const cv::Mat & tvec)
{
  cv::Mat Rcv;
  cv::Rodrigues(rvec, Rcv);
  Eigen::Matrix3d R;
  cv::cv2eigen(Rcv, R);
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = R;
  T.translation() = Eigen::Vector3d(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
  return T;
}

// Adjoint for ordering [translation, rotation].
Matrix6d adjoint(const Eigen::Isometry3d & T)
{
  Matrix6d A = Matrix6d::Zero();
  A.topLeftCorner<3, 3>() = T.linear();
  A.topRightCorner<3, 3>() = skew(T.translation()) * T.linear();
  A.bottomRightCorner<3, 3>() = T.linear();
  return A;
}

double rotAngleDeg(const Eigen::Isometry3d & T)
{
  return Eigen::AngleAxisd(T.linear()).angle() * 180.0 / M_PI;
}
}  // namespace

const char * toString(Status s)
{
  switch (s) {
    case Status::OK: return "OK";
    case Status::DEGRADED: return "DEGRADED";
    default: return "LOST";
  }
}

RgbdOdometry::RgbdOdometry(const Intrinsics & K, const Params & p)
: K_(K), p_(p)
{
  Kmat_ = (cv::Mat_<double>(3, 3) << K.fx, 0, K.cx, 0, K.fy, K.cy, 0, 0, 1);
  orb_ = cv::ORB::create(p_.orb_max_features, 1.2f, 8, 31, 0, 2, cv::ORB::HARRIS_SCORE, 31, p_.orb_fast_threshold);
  matcher_ = cv::BFMatcher::create(cv::NORM_HAMMING);
}

void RgbdOdometry::reset()
{
  have_kf_ = false;
  started_ = false;
  lost_count_ = 0;
  T_origin_kf_.setIdentity();
  T_origin_prev_.setIdentity();
  T_kf_prev_.setIdentity();
  cov_kf_prev_.setZero();
  kf_ = Frame();
}

RgbdOdometry::Frame RgbdOdometry::extract(const cv::Mat & gray, const cv::Mat & depth) const
{
  Frame f;
  std::vector<cv::KeyPoint> kps;
  cv::Mat desc;
  orb_->detectAndCompute(gray, cv::noArray(), kps, desc);
  if (kps.empty()) {return f;}

  const int W = gray.cols, H = gray.rows;
  cv::Mat Sxx, Sxy, Syy;
  {
    cv::Mat bl, gx, gy, t;
    gray.convertTo(bl, CV_32F);
    cv::GaussianBlur(bl, bl, cv::Size(0, 0), p_.tensor_blur_sigma);
    cv::Sobel(bl, gx, CV_32F, 1, 0, 3, 1.0 / 8.0);
    cv::Sobel(bl, gy, CV_32F, 0, 1, 3, 1.0 / 8.0);
    cv::multiply(gx, gx, t); cv::boxFilter(t, Sxx, CV_32F, cv::Size(p_.tensor_window, p_.tensor_window), cv::Point(-1, -1), false);
    cv::multiply(gx, gy, t); cv::boxFilter(t, Sxy, CV_32F, cv::Size(p_.tensor_window, p_.tensor_window), cv::Point(-1, -1), false);
    cv::multiply(gy, gy, t); cv::boxFilter(t, Syy, CV_32F, cv::Size(p_.tensor_window, p_.tensor_window), cv::Point(-1, -1), false);
  }
  const int ncell = p_.grid_cols * p_.grid_rows;
  std::vector<std::vector<int>> cells(ncell);
  for (int i = 0; i < static_cast<int>(kps.size()); ++i) {
    const int u = static_cast<int>(std::lround(kps[i].pt.x)), v = static_cast<int>(std::lround(kps[i].pt.y));
    if (u < 2 || v < 2 || u >= W - 2 || v >= H - 2) {continue;}
    // depth validity + local-discontinuity check on a 5x5 window
    const float d = depth.at<float>(v, u);
    if (!std::isfinite(d) || d < p_.depth_min || d > p_.depth_max) {continue;}
    // discontinuity check: planar (even strongly slanted) surfaces have affine inverse depth, so test the second
    // difference of 1/z at +-2 px along 4 directions instead of the raw depth range.
    bool ok = true;
    const double iz0 = 1.0 / d;
    static const int dirs[4][2] = {{1, 0}, {0, 1}, {1, 1}, {1, -1}};
    for (const auto & dd : dirs) {
      const float a = depth.at<float>(v + 2 * dd[1], u + 2 * dd[0]);
      const float b = depth.at<float>(v - 2 * dd[1], u - 2 * dd[0]);
      if (!std::isfinite(a) || !std::isfinite(b) || a <= 0.f || b <= 0.f) {ok = false; break;}
      if (std::fabs(1.0 / a + 1.0 / b - 2.0 * iz0) > p_.depth_edge_ratio * iz0) {ok = false; break;}
    }
    if (!ok) {continue;}
    const int cx = std::min(p_.grid_cols - 1, u * p_.grid_cols / W);
    const int cy = std::min(p_.grid_rows - 1, v * p_.grid_rows / H);
    cells[cy * p_.grid_cols + cx].push_back(i);
  }
  std::vector<int> keep;
  for (auto & c : cells) {
    if (static_cast<int>(c.size()) > p_.max_per_cell) {
      std::partial_sort(c.begin(), c.begin() + p_.max_per_cell, c.end(),
        [&](int a, int b) {return kps[a].response > kps[b].response;});
      c.resize(p_.max_per_cell);
    }
    keep.insert(keep.end(), c.begin(), c.end());
  }
  std::sort(keep.begin(), keep.end());
  f.desc = cv::Mat(static_cast<int>(keep.size()), desc.cols, desc.type());
  for (size_t j = 0; j < keep.size(); ++j) {
    const auto & kp = kps[keep[j]];
    const float d = depth.at<float>(static_cast<int>(std::lround(kp.pt.y)), static_cast<int>(std::lround(kp.pt.x)));
    f.pts.push_back(kp.pt);
    {
      // coarse-scale structure tensor (Gaussian-smoothed image, summed over a box window) -> Cramer-Rao information.
      // The smoothing removes pixel-staircase aliasing, so a straight edge keeps ~zero information along itself.
      const int u = static_cast<int>(std::lround(kp.pt.x)), v = static_cast<int>(std::lround(kp.pt.y));
      const double sxx = Sxx.at<float>(v, u), sxy = Sxy.at<float>(v, u), syy = Syy.at<float>(v, u);
      const double tr = sxx + syy, dt = std::sqrt((sxx - syy) * (sxx - syy) + 4 * sxy * sxy);
      const double l1 = 0.5 * (tr + dt), l2 = 0.5 * (tr - dt);
      Eigen::Vector2d n(1, 0);
      if (std::fabs(sxy) > 1e-9 * (1.0 + l1)) {n = Eigen::Vector2d(sxy, l1 - sxx).normalized();}
      else if (syy > sxx) {n = Eigen::Vector2d(0, 1);}
      const double ratio = l1 > 1e-6 ? l2 / l1 : 0.0;
      const double rho = ratio < p_.edge_ratio ? p_.min_tangent_trust : std::min(1.0, ratio);
      const Eigen::Vector2d tg(-n.y(), n.x());
      f.info.push_back((n * n.transpose() + rho * tg * tg.transpose()) / (p_.sigma_px * p_.sigma_px));
    }
    f.xyz.emplace_back(static_cast<float>((kp.pt.x - K_.cx) / K_.fx * d),
      static_cast<float>((kp.pt.y - K_.cy) / K_.fy * d), d);
    {
      // surface normal from the four +-2 px neighbours (camera frame, facing the camera); zero if degenerate
      const int u = static_cast<int>(std::lround(kp.pt.x)), v = static_cast<int>(std::lround(kp.pt.y));
      auto P = [&](int du, int dv) {
          const double z = depth.at<float>(v + dv, u + du);
          return Eigen::Vector3d((u + du - K_.cx) / K_.fx * z, (v + dv - K_.cy) / K_.fy * z, z);
        };
      Eigen::Vector3d n = (P(2, 0) - P(-2, 0)).cross(P(0, 2) - P(0, -2));
      if (n.norm() > 1e-12) {
        n.normalize();
        if (n.z() > 0) {n = -n;}
      } else {
        n.setZero();
      }
      f.nrm.emplace_back(static_cast<float>(n.x()), static_cast<float>(n.y()), static_cast<float>(n.z()));
    }
    desc.row(keep[j]).copyTo(f.desc.row(static_cast<int>(j)));
  }
  return f;
}

void RgbdOdometry::match(const Frame & cur, std::vector<int> & kf_idx, std::vector<int> & cur_idx) const
{
  kf_idx.clear();
  cur_idx.clear();
  if (cur.desc.rows < 2 || kf_.desc.rows < 2) {return;}
  std::vector<std::vector<cv::DMatch>> fwd;
  matcher_->knnMatch(cur.desc, kf_.desc, fwd, 2);
  std::vector<std::vector<cv::DMatch>> bwd;
  matcher_->knnMatch(kf_.desc, cur.desc, bwd, 1);
  for (const auto & m : fwd) {
    if (m.size() < 2) {continue;}
    if (m[0].distance > p_.match_max_dist || m[0].distance > p_.match_ratio * m[1].distance) {continue;}
    const int q = m[0].queryIdx, t = m[0].trainIdx;
    if (bwd[t].empty() || bwd[t][0].trainIdx != q) {continue;}  // mutual check
    cur_idx.push_back(q);
    kf_idx.push_back(t);
  }
}

Matrix6d RgbdOdometry::covariance(
  const std::vector<cv::Point3f> & X, const std::vector<Eigen::Matrix2d> & Linfo,
  const std::vector<int> & inl, const Eigen::Isometry3d & T_cur_kf, double rms) const
{
  Matrix6d H = Matrix6d::Zero();
  for (int i : inl) {
    const Eigen::Vector3d p = T_cur_kf * Eigen::Vector3d(X[i].x, X[i].y, X[i].z);
    if (p.z() < 1e-3) {continue;}
    Eigen::Matrix<double, 2, 3> dproj;
    dproj << K_.fx / p.z(), 0, -K_.fx * p.x() / (p.z() * p.z()),
      0, K_.fy / p.z(), -K_.fy * p.y() / (p.z() * p.z());
    Eigen::Matrix<double, 3, 6> dp;
    dp.leftCols<3>().setIdentity();
    dp.rightCols<3>() = -skew(p);
    const Eigen::Matrix<double, 2, 6> J = dproj * dp;
    H += J.transpose() * Linfo[i] * J;
  }
  const double s = std::max(1.0, rms / p_.sigma_px);
  Eigen::LDLT<Matrix6d> ldlt(H);
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive() || ldlt.rcond() < 1e-12) {
    return Matrix6d::Identity() * 1e3;
  }
  return s * s * ldlt.solve(Matrix6d::Identity());
}

Eigen::Isometry3d RgbdOdometry::refineWeighted(
  const std::vector<cv::Point3f> & X, const std::vector<cv::Point2f> & x,
  const std::vector<Eigen::Matrix2d> & Linfo, const std::vector<int> & idx, Eigen::Isometry3d T) const
{
  for (int it = 0; it < 15; ++it) {
    Matrix6d H = Matrix6d::Zero();
    Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
    for (int i : idx) {
      const Eigen::Vector3d p = T * Eigen::Vector3d(X[i].x, X[i].y, X[i].z);
      if (p.z() < 1e-3) {continue;}
      const Eigen::Vector2d rr(x[i].x - (K_.fx * p.x() / p.z() + K_.cx), x[i].y - (K_.fy * p.y() / p.z() + K_.cy));
      const double m = std::sqrt(rr.dot(Linfo[i] * rr));
      const double w = m <= p_.huber_k ? 1.0 : p_.huber_k / m;
      Eigen::Matrix<double, 2, 3> dproj;
      dproj << K_.fx / p.z(), 0, -K_.fx * p.x() / (p.z() * p.z()),
        0, K_.fy / p.z(), -K_.fy * p.y() / (p.z() * p.z());
      Eigen::Matrix<double, 3, 6> dp;
      dp.leftCols<3>().setIdentity();
      dp.rightCols<3>() = -skew(p);
      const Eigen::Matrix<double, 2, 6> J = dproj * dp;
      H += w * J.transpose() * Linfo[i] * J;
      b += w * J.transpose() * Linfo[i] * rr;
    }
    H += Matrix6d::Identity() * 1e-9;
    const Eigen::Matrix<double, 6, 1> d = H.ldlt().solve(b);
    if (!d.allFinite()) {break;}
    const Eigen::Matrix3d dR = Eigen::AngleAxisd(d.tail<3>().norm(), d.tail<3>().norm() > 1e-12 ?
      Eigen::Vector3d(d.tail<3>().normalized()) : Eigen::Vector3d::UnitX()).toRotationMatrix();
    T.linear() = dR * T.linear();
    T.translation() = dR * T.translation() + d.head<3>();
    if (d.norm() < 1e-9) {break;}
  }
  return T;
}

void RgbdOdometry::setKeyframe(Frame && f, const Eigen::Isometry3d & T_origin_curr)
{
  kf_ = std::move(f);
  have_kf_ = true;
  T_origin_kf_ = T_origin_curr;
  T_kf_prev_.setIdentity();
  cov_kf_prev_.setZero();
}

Result RgbdOdometry::track(const cv::Mat & gray, const cv::Mat & depth, double stamp)
{
  Result r;
  r.stamp = stamp;
  CV_Assert(gray.type() == CV_8UC1 && depth.type() == CV_32FC1 && gray.size() == depth.size());

  Frame cur = extract(gray, depth);
  r.n_features = static_cast<int>(cur.pts.size());

  auto finishLost = [&]() {
      r.status = Status::LOST;
      r.T_origin_curr = T_origin_prev_;  // hold
      r.T_prev_curr.setIdentity();
      r.T_kf_curr = T_kf_prev_;
      r.cov_kf_curr = Matrix6d::Identity() * 1e3;
      r.cov_prev_curr = Matrix6d::Identity() * 1e3;
      cov_kf_prev_ = Matrix6d::Identity() * 1e3;
      ++lost_count_;
      if (lost_count_ >= p_.lost_reinit_frames && r.n_features >= p_.kf_min_points) {
        setKeyframe(std::move(cur), T_origin_prev_);
        cov_kf_prev_ = Matrix6d::Identity() * 1e3;  // the held pose is not a measurement
        r.new_keyframe = true;
        r.reinitialized = true;
        lost_count_ = 0;
      }
      return r;
    };

  if (!have_kf_) {
    if (r.n_features >= p_.kf_min_points) {
      setKeyframe(std::move(cur), Eigen::Isometry3d::Identity());
      started_ = true;
      T_origin_prev_.setIdentity();
      r.status = Status::OK;
      r.new_keyframe = true;
      r.cov_kf_curr.setZero();
      r.cov_prev_curr.setZero();
      return r;
    }
    return finishLost();
  }

  std::vector<int> kfi, curi;
  match(cur, kfi, curi);
  r.n_matches = static_cast<int>(kfi.size());
  if (r.n_matches < p_.min_pnp_points) {return finishLost();}

  std::vector<cv::Point3f> X(kfi.size());
  std::vector<cv::Point2f> x(kfi.size());
  for (size_t i = 0; i < kfi.size(); ++i) {
    X[i] = kf_.xyz[kfi[i]];
    x[i] = cur.pts[curi[i]];
  }

  // per-match pixel covariance: mean of the two keypoint CRB covariances, eigenvalues floored at sigma_px^2
  std::vector<Eigen::Matrix2d> Linfo(X.size());
  std::vector<double> worst(X.size());
  for (size_t i = 0; i < X.size(); ++i) {
    const Eigen::Matrix2d Sc = cur.info[curi[i]].inverse(), Sk = kf_.info[kfi[i]].inverse();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> e2(0.5 * (Sc + Sk));
    Eigen::Vector2d ev = e2.eigenvalues().cwiseMax(p_.sigma_px * p_.sigma_px);
    Linfo[i] = e2.eigenvectors() * ev.cwiseInverse().asDiagonal() * e2.eigenvectors().transpose();
    worst[i] = std::sqrt(ev.maxCoeff());
  }
  cv::Mat rvec, tvec;
  std::vector<int> inl;
  bool solved = false;
  try {
    solved = cv::solvePnPRansac(X, x, Kmat_, cv::noArray(), rvec, tvec, false, p_.ransac_iters,
        static_cast<float>(p_.reproj_thresh_px), p_.ransac_conf, inl, cv::SOLVEPNP_AP3P);
  } catch (const cv::Exception &) {
    solved = false;
  }
  if (!solved || static_cast<int>(inl.size()) < p_.min_pnp_points) {return finishLost();}

  // iterative refinement on the inliers, then re-select inliers with the refined pose
  std::vector<double> err;
  auto residuals = [&]() {
      std::vector<cv::Point2f> proj;
      cv::projectPoints(X, rvec, tvec, Kmat_, cv::noArray(), proj);
      err.resize(X.size());
      for (size_t i = 0; i < X.size(); ++i) {
        err[i] = std::hypot(proj[i].x - x[i].x, proj[i].y - x[i].y);
      }
    };
  // Anisotropic (aperture-aware) robust refinement: the isotropic RANSAC/LM objective would penalise the along-edge
  // displacement of edge points, which carries no information, and biases the motion towards zero in bare corridors.
  {
    Eigen::Isometry3d T = fromRvecTvec(rvec, tvec);
    std::vector<int> cur_set = inl;
    for (int it = 0; it < 2; ++it) {
      T = refineWeighted(X, x, Linfo, cur_set, T);
      cur_set.clear();
      for (size_t i = 0; i < X.size(); ++i) {
        const Eigen::Vector3d p = T * Eigen::Vector3d(X[i].x, X[i].y, X[i].z);
        if (p.z() < 1e-3) {continue;}
        const Eigen::Vector2d rr(x[i].x - (K_.fx * p.x() / p.z() + K_.cx), x[i].y - (K_.fy * p.y() / p.z() + K_.cy));
        if (std::sqrt(rr.dot(Linfo[i] * rr)) * p_.sigma_px < p_.reproj_thresh_px) {cur_set.push_back(static_cast<int>(i));}
      }
      if (static_cast<int>(cur_set.size()) < p_.min_pnp_points) {return finishLost();}
    }
    inl = cur_set;
    cv::Mat Rcv, Rm(3, 3, CV_64F);
    for (int a2 = 0; a2 < 3; ++a2) {for (int b2 = 0; b2 < 3; ++b2) {Rm.at<double>(a2, b2) = T.linear()(a2, b2);}}
    cv::Rodrigues(Rm, rvec);
    tvec = (cv::Mat_<double>(3, 1) << T.translation().x(), T.translation().y(), T.translation().z());
  }
  residuals();
  double sse = 0;
  for (int i : inl) {sse += err[i] * err[i];}
  r.rms_px = std::sqrt(sse / static_cast<double>(inl.size()));
  r.inliers = static_cast<int>(inl.size());
  r.inlier_ratio = static_cast<double>(r.inliers) / static_cast<double>(r.n_matches);

  {
    std::vector<double> sg;
    for (int i : inl) {sg.push_back(worst[i]);}
    std::nth_element(sg.begin(), sg.begin() + sg.size() / 2, sg.end());
    r.median_sigma_px = sg[sg.size() / 2];
    // translation observability from the (metric) PnP information, including depth spread and the weak-texture sigmas
    const Matrix6d Craw = covariance(X, Linfo, inl, fromRvecTvec(rvec, tvec), r.rms_px);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> et(Matrix3dSym(Craw.topLeftCorner<3, 3>()));
    r.sigma_t_max = std::sqrt(std::max(0.0, et.eigenvalues()(2)));
  }

  // depth consistency + spatial spread + geometric conditioning of the inliers
  {
    const Eigen::Isometry3d Tck = fromRvecTvec(rvec, tvec);
    int good = 0;
    std::vector<char> occ(static_cast<size_t>(p_.grid_cols * p_.grid_rows), 0);
    for (int i : inl) {
      const Eigen::Vector3d pc = Tck * Eigen::Vector3d(X[i].x, X[i].y, X[i].z);
      const double zm = cur.xyz[curi[i]].z;
      if (std::fabs(pc.z() - zm) <= p_.depth_consist_abs + p_.depth_consist_rel * zm) {++good;}
      const int cx = std::min(p_.grid_cols - 1, std::max(0, static_cast<int>(x[i].x) * p_.grid_cols / gray.cols));
      const int cy = std::min(p_.grid_rows - 1, std::max(0, static_cast<int>(x[i].y) * p_.grid_rows / gray.rows));
      occ[static_cast<size_t>(cy * p_.grid_cols + cx)] = 1;
    }
    r.depth_consistency = static_cast<double>(good) / static_cast<double>(inl.size());
    r.cells = static_cast<int>(std::count(occ.begin(), occ.end(), 1));
    Eigen::Matrix3d Hn = Eigen::Matrix3d::Zero();
    for (int i : inl) {
      const cv::Point3f & n = cur.nrm[curi[i]];
      const Eigen::Vector3d nv(n.x, n.y, n.z);
      Hn += nv * nv.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(Hn);
    r.geo_degeneracy = es.eigenvalues()(2) > 1e-9 ? es.eigenvalues()(0) / es.eigenvalues()(2) : 0.0;
  }

  if (r.inliers >= p_.ok_min_inliers && r.inlier_ratio >= p_.ok_min_ratio &&
    r.depth_consistency >= p_.ok_min_depth_consistency && r.cells >= p_.ok_min_cells &&
    r.sigma_t_max <= p_.ok_max_sigma_t)
  {
    r.status = Status::OK;
  } else if (r.inliers >= p_.degraded_min_inliers && r.inlier_ratio >= p_.degraded_min_ratio &&
    r.depth_consistency >= p_.degraded_min_depth_consistency && r.cells >= p_.degraded_min_cells &&
    r.sigma_t_max <= p_.degraded_max_sigma_t)
  {
    r.status = Status::DEGRADED;
  } else {
    return finishLost();
  }

  const Eigen::Isometry3d T_cur_kf = fromRvecTvec(rvec, tvec);
  r.T_kf_curr = T_cur_kf.inverse();
  r.cov_kf_curr = covariance(X, Linfo, inl, T_cur_kf, r.rms_px);
  {
    // few inliers => the reprojection-residual covariance is over-confident (false-confident matches): inflate
    const double w = std::max(1.0, static_cast<double>(p_.ok_min_inliers) / r.inliers);
    r.cov_kf_curr *= w * w * (r.status == Status::DEGRADED ? 4.0 : 1.0);
  }
  r.T_origin_curr = T_origin_kf_ * r.T_kf_curr;
  r.T_prev_curr = T_origin_prev_.inverse() * r.T_origin_curr;
  // T_prev_curr uncertainty: right-perturbation propagation, see header
  const Matrix6d Ad = adjoint(r.T_prev_curr.inverse());
  r.cov_prev_curr = r.cov_kf_curr + Ad * cov_kf_prev_ * Ad.transpose();

  lost_count_ = 0;
  T_origin_prev_ = r.T_origin_curr;
  T_kf_prev_ = r.T_kf_curr;
  cov_kf_prev_ = r.cov_kf_curr;

  const bool need_kf = r.inliers < std::min(static_cast<double>(p_.kf_inliers_below),
      p_.kf_inlier_fraction * static_cast<double>(kf_.pts.size())) ||
    r.T_kf_curr.translation().norm() > p_.kf_trans || rotAngleDeg(r.T_kf_curr) > p_.kf_rot_deg;
  if (need_kf && r.n_features >= p_.kf_min_points) {
    setKeyframe(std::move(cur), r.T_origin_curr);
    r.new_keyframe = true;
  }
  return r;
}

}  // namespace storeyloc_vo
