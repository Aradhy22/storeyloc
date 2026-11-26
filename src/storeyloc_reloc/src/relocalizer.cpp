#include "storeyloc_reloc/relocalizer.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>

namespace storeyloc_reloc {

PnpResult estimatePose(const std::vector<cv::KeyPoint>& qkps, const cv::Mat& qdesc, const cv::Mat& db_desc,
                       const std::vector<cv::Point3f>& db_pts, const CameraModel& cam, const cv::Mat& qdepth,
                       const PnpParams& P) {
  PnpResult res;
  if (qdesc.rows < 6 || db_desc.rows < 6) return res;
  cv::BFMatcher matcher(cv::NORM_HAMMING);
  std::vector<std::vector<cv::DMatch>> knn;
  matcher.knnMatch(qdesc, db_desc, knn, 2);
  std::vector<cv::Point3f> obj;
  std::vector<cv::Point2f> img;
  std::vector<int> qidx;
  for (const auto& m : knn) {
    if (m.size() < 2) continue;
    if (m[0].distance < P.ratio * m[1].distance && m[0].distance <= 64) {
      obj.push_back(db_pts[static_cast<size_t>(m[0].trainIdx)]);
      img.push_back(qkps[static_cast<size_t>(m[0].queryIdx)].pt);
      qidx.push_back(m[0].queryIdx);
    }
  }
  res.matches = static_cast<int>(obj.size());
  if (res.matches < P.min_matches) return res;

  const cv::Matx33d K(cam.fx, 0, cam.cx, 0, cam.fy, cam.cy, 0, 0, 1);
  cv::Mat rvec, tvec, inl;
  const bool ok = cv::solvePnPRansac(obj, img, K, cv::noArray(), rvec, tvec, false, P.ransac_iterations,
                                     static_cast<float>(P.reproj_px), 0.995, inl, cv::SOLVEPNP_AP3P);
  if (!ok || inl.rows < 6) return res;
  std::vector<cv::Point3f> io;
  std::vector<cv::Point2f> ii;
  for (int r = 0; r < inl.rows; ++r) {
    io.push_back(obj[static_cast<size_t>(inl.at<int>(r))]);
    ii.push_back(img[static_cast<size_t>(inl.at<int>(r))]);
  }
  cv::solvePnPRefineLM(io, ii, K, cv::noArray(), rvec, tvec);
  // Recount inliers over all matches with the refined pose, then refine once more on them.
  auto recount = [&](std::vector<int>* in) {
    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj, rvec, tvec, K, cv::noArray(), proj);
    in->clear();
    for (size_t i = 0; i < obj.size(); ++i) {
      const double dx = proj[i].x - img[i].x, dy = proj[i].y - img[i].y;
      if (dx * dx + dy * dy < P.reproj_px * P.reproj_px) in->push_back(static_cast<int>(i));
    }
  };
  std::vector<int> in;
  recount(&in);
  if (in.size() >= 6) {
    io.clear(); ii.clear();
    for (int i : in) { io.push_back(obj[static_cast<size_t>(i)]); ii.push_back(img[static_cast<size_t>(i)]); }
    cv::solvePnPRefineLM(io, ii, K, cv::noArray(), rvec, tvec);
    recount(&in);
  }
  res.inliers = static_cast<int>(in.size());
  if (res.inliers < 6) return res;

  cv::Mat Rm;
  cv::Rodrigues(rvec, Rm);
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  cv::cv2eigen(Rm, R);
  cv::cv2eigen(tvec, t);
  Eigen::Isometry3d T_cam_floor = Eigen::Isometry3d::Identity();
  T_cam_floor.linear() = R;
  T_cam_floor.translation() = t;
  res.T_floor_cam = T_cam_floor.inverse();

  if (!qdepth.empty() && qdepth.type() == CV_32FC1) {
    int with = 0, good = 0;
    for (int i : in) {
      const cv::KeyPoint& kp = qkps[static_cast<size_t>(qidx[static_cast<size_t>(i)])];
      const float zm = validDepthAt(qdepth, kp);
      if (!std::isfinite(zm)) continue;
      const cv::Point3f& X = obj[static_cast<size_t>(i)];
      const double zp = R.row(2).dot(Eigen::Vector3d(X.x, X.y, X.z)) + t.z();
      ++with;
      if (std::fabs(zp - zm) < P.depth_tol_rel * zm + P.depth_tol_abs) ++good;
    }
    res.depth_consistency = with >= 8 ? static_cast<double>(good) / with : -1;
  }
  res.ok = true;
  return res;
}

VisualRelocalizer::VisualRelocalizer(VisualDb db, std::shared_ptr<const strataslam::BowVocabulary> vocab,
                                     RelocParams params)
    : db_(std::move(db)), vocab_(std::move(vocab)), params_(params) {
  for (const auto& f : db_.floors) {
    FloorIndex fi;
    fi.floor_id = f.floor_id;
    fi.bow = std::make_unique<strataslam::BowDatabase>(vocab_);
    for (size_t k = 0; k < f.keyframes.size(); ++k) {
      const auto& kf = f.keyframes[k];
      fi.kf_index[kf.id] = k;
      fi.bow->add(kf.id, 0, kf.stamp_ns, kf.bow);
      Compact c;
      for (size_t i = 0; i < kf.points.size(); ++i) {
        if (!kf.points[i].allFinite()) continue;
        c.desc.push_back(kf.descriptors.row(static_cast<int>(i)));
        c.pts.emplace_back(kf.points[i].x(), kf.points[i].y(), kf.points[i].z());
      }
      fi.compact.push_back(std::move(c));
    }
    index_.push_back(std::move(fi));
  }
}

std::unique_ptr<VisualRelocalizer> VisualRelocalizer::load(const std::string& dir, const RelocParams& params,
                                                           std::string* err) {
  VisualDb db;
  if (!VisualDb::load(dir + "/visual_db.bin", &db, err)) return nullptr;
  auto v = strataslam::BowVocabulary::load(dir + "/vocabulary.bin");
  if (!v.ok()) {
    if (err) *err = "vocabulary: " + v.error().message;
    return nullptr;
  }
  return std::make_unique<VisualRelocalizer>(
      std::move(db), std::make_shared<const strataslam::BowVocabulary>(std::move(v.value())), params);
}

RelocResult VisualRelocalizer::query(const cv::Mat& rgb, const cv::Mat& depth, int floor_id) const {
  RelocResult out;
  std::vector<cv::KeyPoint> kps;
  cv::Mat desc;
  extractOrb(rgb, params_.orb, &kps, &desc);
  out.n_keypoints = static_cast<int>(kps.size());
  if (kps.size() < 50) { out.reason = "too few keypoints"; return out; }
  const strataslam::BowVector qbow = vocab_->transform(toDescriptors(desc));

  struct Verified {
    int floor_id;
    uint64_t kf;
    double bow;
    PnpResult pnp;
    Eigen::Isometry3d T_floor_base;
  };
  struct Cand { size_t fidx; uint64_t kf; double score; };
  std::vector<Cand> cands;
  for (size_t fi = 0; fi < index_.size(); ++fi) {
    if (floor_id >= 0 && index_[fi].floor_id != floor_id) continue;
    for (const auto& c : index_[fi].bow->query(qbow, 0xFFFFFFFFu, 0, 0.0, params_.min_bow_score, static_cast<size_t>(params_.top_k)))
      cands.push_back({fi, c.id, c.score});
  }
  if (cands.empty()) { out.reason = "no bow candidates"; return out; }
  std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.score > b.score; });
  out.best_bow_score = cands.front().score;
  {  // second-best BoW score at a distinct place
    const auto& fb = db_.floors[cands.front().fidx];
    const Eigen::Vector3d p0 = fb.keyframes[index_[cands.front().fidx].kf_index.at(cands.front().kf)].T_floor_base.translation();
    for (size_t i = 1; i < cands.size(); ++i) {
      const auto& fc = db_.floors[cands[i].fidx];
      const Eigen::Vector3d p = fc.keyframes[index_[cands[i].fidx].kf_index.at(cands[i].kf)].T_floor_base.translation();
      if (cands[i].fidx != cands.front().fidx || (p - p0).norm() > 3.0) { out.second_bow_score = cands[i].score; break; }
    }
  }
  const Eigen::Isometry3d T_cam_base = db_.T_base_cam.inverse();
  std::vector<Verified> ver;
  for (const auto& c : cands) {
    const auto& cp = index_[c.fidx].compact[index_[c.fidx].kf_index.at(c.kf)];
    PnpResult r = estimatePose(kps, desc, cp.desc, cp.pts, db_.camera, depth, params_.pnp);
    ++out.candidates_verified;
    {
      const auto& kfv = db_.floors[c.fidx].keyframes[index_[c.fidx].kf_index.at(c.kf)];
      out.candidate_info.push_back({index_[c.fidx].floor_id, c.kf, c.score, r.matches, r.ok ? r.inliers : 0,
                                    kfv.T_floor_base.translation(),
                                    r.ok ? Eigen::Vector3d((r.T_floor_cam * T_cam_base).translation()) : Eigen::Vector3d::Zero()});
    }
    if (!r.ok) continue;
    ver.push_back({index_[c.fidx].floor_id, c.kf, c.score, r, r.T_floor_cam * T_cam_base});
  }
  if (ver.empty()) { out.reason = "no candidate verified geometrically"; return out; }
  std::sort(ver.begin(), ver.end(), [](const Verified& a, const Verified& b) { return a.pnp.inliers > b.pnp.inliers; });
  const Verified& best = ver.front();
  out.raw_floor_id = best.floor_id;
  out.raw_T_floor_base = best.T_floor_base;
  out.floor_id = best.floor_id;
  out.T_floor_base = best.T_floor_base;
  out.inliers = best.pnp.inliers;
  out.matches = best.pnp.matches;
  out.depth_consistency = best.pnp.depth_consistency;
  out.best_keyframe = best.kf;
  for (size_t i = 1; i < ver.size(); ++i) {
    const bool other_floor = ver[i].floor_id != best.floor_id;
    if (other_floor) out.second_inliers_other_floor = std::max(out.second_inliers_other_floor, ver[i].pnp.inliers);
    if (other_floor || (ver[i].T_floor_base.translation() - best.T_floor_base.translation()).norm() > params_.distinct_dist_m)
      out.second_inliers = std::max(out.second_inliers, ver[i].pnp.inliers);
    if (!other_floor && (ver[i].T_floor_base.translation() - best.T_floor_base.translation()).norm() > params_.distinct_dist_m &&
        ver[i].pnp.inliers >= params_.ambiguity_ratio * best.pnp.inliers)
      out.ambiguous = true;
  }
  out.floor_ambiguous = out.second_inliers_other_floor >= params_.ambiguity_ratio * best.pnp.inliers;
  const double dc = best.pnp.depth_consistency < 0 ? 1.0 : best.pnp.depth_consistency;
  out.confidence = std::min(1.0, best.pnp.inliers / 100.0) * dc * (out.ambiguous ? 0.5 : 1.0);

  if (best.pnp.inliers < params_.min_inliers) { out.reason = "too few inliers"; return out; }
  if (best.pnp.depth_consistency >= 0 && best.pnp.depth_consistency < params_.min_depth_consistency) {
    out.reason = "inliers inconsistent with query depth"; return out;
  }
  if (out.ambiguous) { out.reason = "ambiguous: distinct place verified comparably"; return out; }
  if (params_.reject_cross_floor_ambiguity && out.floor_ambiguous) { out.reason = "ambiguous floor"; return out; }
  out.valid = true;
  out.reason = "ok";
  return out;
}

}  // namespace storeyloc_reloc
