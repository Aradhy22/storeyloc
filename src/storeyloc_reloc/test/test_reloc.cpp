#include <gtest/gtest.h>

#include <cstdio>
#include <opencv2/calib3d.hpp>
#include <random>

#include "storeyloc_reloc/relocalizer.hpp"
#include "storeyloc_reloc/visual_db.hpp"

using namespace storeyloc_reloc;

namespace {
cv::Mat randomDescriptors(int n, std::mt19937& rng) {
  cv::Mat d(n, 32, CV_8U);
  for (int r = 0; r < n; ++r)
    for (int c = 0; c < 32; ++c) d.at<uint8_t>(r, c) = static_cast<uint8_t>(rng() & 0xFF);
  return d;
}
}  // namespace

TEST(VisualDb, RoundTrip) {
  std::mt19937 rng(1);
  VisualDb db;
  db.camera = {554.38, 554.38, 320, 240, 640, 480};
  db.T_base_cam = poseFromXyzQuat(0.2, 0, 0.1, -0.5, 0.5, -0.5, 0.5);
  for (int fl = 0; fl < 2; ++fl) {
    FloorDb f;
    f.floor_id = fl;
    for (int k = 0; k < 3; ++k) {
      KeyframeVisual kv;
      kv.id = static_cast<uint64_t>(10 * fl + k);
      kv.stamp_ns = 1000000000LL * (k + 1);
      kv.match_dt_ms = 3.5 + k;
      kv.T_floor_base = poseFromXyzQuat(k, 2 * k, 0.1, 0, 0, 0.3826834, 0.9238795);
      const int n = 40 + k;
      kv.descriptors = randomDescriptors(n, rng);
      for (int i = 0; i < n; ++i)
        kv.points.push_back(i % 5 == 0 ? Eigen::Vector3f(NAN, NAN, NAN) : Eigen::Vector3f(float(i), float(k), float(fl)));
      kv.bow = {{3, 0.25f}, {17, 0.75f}};
      f.keyframes.push_back(kv);
    }
    db.floors.push_back(f);
  }
  const std::string path = std::string(::testing::TempDir()) + "rt_visual_db.bin";
  std::string err;
  ASSERT_TRUE(db.save(path, &err)) << err;
  VisualDb back;
  ASSERT_TRUE(VisualDb::load(path, &back, &err)) << err;
  EXPECT_TRUE(back.camera == db.camera);
  EXPECT_LT((back.T_base_cam.matrix() - db.T_base_cam.matrix()).norm(), 1e-12);
  ASSERT_EQ(back.floors.size(), 2u);
  for (size_t f = 0; f < 2; ++f) {
    ASSERT_EQ(back.floors[f].keyframes.size(), 3u);
    EXPECT_EQ(back.floors[f].floor_id, db.floors[f].floor_id);
    for (size_t k = 0; k < 3; ++k) {
      const auto& a = db.floors[f].keyframes[k];
      const auto& b = back.floors[f].keyframes[k];
      EXPECT_EQ(a.id, b.id);
      EXPECT_EQ(a.stamp_ns, b.stamp_ns);
      EXPECT_DOUBLE_EQ(a.match_dt_ms, b.match_dt_ms);
      EXPECT_LT((a.T_floor_base.matrix() - b.T_floor_base.matrix()).norm(), 1e-12);
      EXPECT_EQ(cv::norm(a.descriptors, b.descriptors, cv::NORM_HAMMING), 0.0);
      ASSERT_EQ(a.points.size(), b.points.size());
      for (size_t i = 0; i < a.points.size(); ++i) {
        EXPECT_EQ(a.points[i].allFinite(), b.points[i].allFinite());
        if (a.points[i].allFinite()) {
          EXPECT_EQ(a.points[i], b.points[i]);
        }
      }
      EXPECT_EQ(a.bow, b.bow);
      EXPECT_EQ(a.validPoints(), b.validPoints());
    }
  }
  std::remove(path.c_str());
}

TEST(VisualDb, RejectsBadFile) {
  const std::string path = std::string(::testing::TempDir()) + "bad_visual_db.bin";
  FILE* f = std::fopen(path.c_str(), "wb");
  std::fputs("not a database", f);
  std::fclose(f);
  VisualDb db;
  std::string err;
  EXPECT_FALSE(VisualDb::load(path, &db, &err));
  EXPECT_FALSE(err.empty());
  std::remove(path.c_str());
}

// Synthetic scene: 3D points in front of a known camera pose; 25 % of the matches have a random wrong 3D point.
TEST(Pnp, SyntheticScenePose) {
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0.0, 0.5);
  std::uniform_real_distribution<double> ux(-3, 3), uy(-2, 2), uz(3, 9);
  const CameraModel cam{554.38, 554.38, 320, 240, 640, 480};
  // Ground-truth camera pose (optical frame) in the floor frame.
  const Eigen::Isometry3d T_floor_cam = poseFromXyzQuat(1.5, -0.7, 1.1, -0.5, 0.5, -0.5, 0.5) *
                                        Eigen::Isometry3d(Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitY()));
  const Eigen::Isometry3d T_cam_floor = T_floor_cam.inverse();
  const int n = 300;
  cv::Mat ddesc = randomDescriptors(n, rng), qdesc = ddesc.clone();
  std::vector<cv::Point3f> pts;
  std::vector<cv::KeyPoint> qkps;
  for (int i = 0; i < n; ++i) {
    const Eigen::Vector3d pc(ux(rng), uy(rng), uz(rng));  // point in the camera frame
    const Eigen::Vector3d pf = T_floor_cam * pc;
    pts.emplace_back(float(pf.x()), float(pf.y()), float(pf.z()));
    double u = cam.fx * pc.x() / pc.z() + cam.cx + noise(rng), v = cam.fy * pc.y() / pc.z() + cam.cy + noise(rng);
    qkps.emplace_back(float(u), float(v), 7.f);
    // a few flipped bits so that matching is not trivially exact
    qdesc.at<uint8_t>(i, 0) ^= 0x03;
  }
  // 25 % outliers: shuffle the 3D points of some correspondences.
  for (int i = 0; i < n; i += 4) pts[static_cast<size_t>(i)] = cv::Point3f(float(ux(rng)), float(uy(rng)), float(uz(rng)));
  PnpParams pp;
  const PnpResult r = estimatePose(qkps, qdesc, ddesc, pts, cam, cv::Mat(), pp);
  ASSERT_TRUE(r.ok);
  EXPECT_GT(r.inliers, 180);
  EXPECT_LT((r.T_floor_cam.translation() - T_floor_cam.translation()).norm(), 0.03);
  const double ang = Eigen::AngleAxisd(r.T_floor_cam.rotation().transpose() * T_floor_cam.rotation()).angle();
  EXPECT_LT(ang, 0.01);
  (void)T_cam_floor;

  // Base pose through the camera extrinsic, as the relocalizer does.
  const Eigen::Isometry3d T_base_cam = poseFromXyzQuat(0.2, 0, 0.1, -0.5, 0.5, -0.5, 0.5);
  const Eigen::Isometry3d T_floor_base_true = T_floor_cam * T_base_cam.inverse();
  const Eigen::Isometry3d T_floor_base = r.T_floor_cam * T_base_cam.inverse();
  EXPECT_LT((T_floor_base.translation() - T_floor_base_true.translation()).norm(), 0.03);
}

TEST(Pnp, ExtrinsicIsOpticalConvention) {
  // /tf_static base_link->camera_link quaternion (-0.5, 0.5, -0.5, 0.5): optical z (forward) = base x, optical x (right) = base -y,
  // optical y (down) = base -z.
  const Eigen::Isometry3d T = poseFromXyzQuat(0.2, 0, 0.1, -0.5, 0.5, -0.5, 0.5);
  EXPECT_LT((T.rotation() * Eigen::Vector3d::UnitZ() - Eigen::Vector3d::UnitX()).norm(), 1e-9);
  EXPECT_LT((T.rotation() * Eigen::Vector3d::UnitX() + Eigen::Vector3d::UnitY()).norm(), 1e-9);
  EXPECT_LT((T.rotation() * Eigen::Vector3d::UnitY() + Eigen::Vector3d::UnitZ()).norm(), 1e-9);
}

TEST(Pnp, TooFewMatchesGivesNoResult) {
  std::mt19937 rng(3);
  const CameraModel cam{554.38, 554.38, 320, 240, 640, 480};
  cv::Mat a = randomDescriptors(100, rng), b = randomDescriptors(100, rng);  // unrelated descriptors
  std::vector<cv::Point3f> pts(100, cv::Point3f(0, 0, 3));
  std::vector<cv::KeyPoint> kps(100, cv::KeyPoint(100, 100, 7));
  EXPECT_FALSE(estimatePose(kps, a, b, pts, cam, cv::Mat(), PnpParams{}).ok);
}
