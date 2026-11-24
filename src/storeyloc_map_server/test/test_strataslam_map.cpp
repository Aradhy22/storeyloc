#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

#include "storeyloc_map_server/strataslam_map.hpp"

using storeyloc::FrameSource;
using storeyloc::LoadOptions;
using storeyloc::StrataMap;
namespace fs = std::filesystem;

static LoadOptions opts(FrameSource f, double voxel = 0.0)
{
  LoadOptions o;
  o.frame_source = f;
  o.voxel_leaf = voxel;
  return o;
}

TEST(StrataMap, LoadsFloorsKeyframesTransitions)
{
  const auto m = StrataMap::load(FIXTURE_DIR, opts(FrameSource::Fused));
  ASSERT_EQ(m.floors().size(), 2u);
  EXPECT_EQ(m.floors()[0].keyframes.size(), 2u);
  EXPECT_EQ(m.floors()[1].keyframes.size(), 1u);
  EXPECT_EQ(m.floors()[0].cloud->size(), 8u);
  ASSERT_EQ(m.transitions().size(), 1u);
  EXPECT_EQ(m.transitions()[0].type, "stairs");
  EXPECT_EQ(m.transitions()[0].from, 0);
  EXPECT_EQ(m.transitions()[0].to, 1);
  EXPECT_EQ(m.transitions()[0].kf_after, 2);
  EXPECT_NEAR(m.transitions()[0].delta_z, 3.0, 1e-9);
}

TEST(StrataMap, FusedTransformApplied)
{
  const auto m = StrataMap::load(FIXTURE_DIR, opts(FrameSource::Fused));
  EXPECT_EQ(m.effectiveFrameSource(), FrameSource::Fused);
  // floor-local (1,0,0) with yaw 90deg + t (10,20,3.5) -> (10,21,3.5)
  const auto & p = m.floors()[1].cloud->points[0];
  EXPECT_NEAR(p.x, 10.0, 1e-4);
  EXPECT_NEAR(p.y, 21.0, 1e-4);
  EXPECT_NEAR(p.z, 3.5, 1e-4);
  // keyframe pose (1,0,0) maps to the same place
  EXPECT_NEAR(m.floors()[1].keyframes[0].pose.translation().y(), 21.0, 1e-9);
  EXPECT_NEAR(m.floors()[1].z_min, 3.5, 1e-4);
  EXPECT_NEAR(m.floors()[1].z_max, 3.7, 1e-4);
}

TEST(StrataMap, PlacementAndFloorLocal)
{
  const auto pl = StrataMap::load(FIXTURE_DIR, opts(FrameSource::Placement));
  const auto & p = pl.floors()[1].cloud->points[0];
  EXPECT_NEAR(p.x, 1.0, 1e-4);
  EXPECT_NEAR(p.y, 3.0, 1e-4);
  EXPECT_NEAR(p.z, 3.0, 1e-4);
  const auto fl = StrataMap::load(FIXTURE_DIR, opts(FrameSource::FloorLocal));
  const auto & q = fl.floors()[1].cloud->points[0];
  EXPECT_NEAR(q.x, 1.0, 1e-6);
  EXPECT_NEAR(q.y, 0.0, 1e-6);
  EXPECT_NEAR(q.z, 0.0, 1e-6);
}

TEST(StrataMap, FusedFallsBackToPlacementWhenMissing)
{
  const fs::path tmp = fs::temp_directory_path() / "storeyloc_nofused";
  fs::remove_all(tmp);
  fs::copy(FIXTURE_DIR, tmp, fs::copy_options::recursive);
  fs::remove_all(tmp / "fused");
  const auto m = StrataMap::load(tmp.string(), opts(FrameSource::Fused));
  EXPECT_EQ(m.effectiveFrameSource(), FrameSource::Placement);
  EXPECT_FALSE(m.warnings().empty());
  fs::remove_all(tmp);
}

TEST(StrataMap, RejectsWrongFormatVersion)
{
  const fs::path tmp = fs::temp_directory_path() / "storeyloc_v2";
  fs::remove_all(tmp);
  fs::copy(FIXTURE_DIR, tmp, fs::copy_options::recursive);
  std::ofstream(tmp / "manifest.yaml") << "format_version: 2\nfloors: []\n";
  try {
    StrataMap::load(tmp.string());
    FAIL() << "expected exception";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("format_version 2"), std::string::npos) << e.what();
  }
  fs::remove_all(tmp);
}

TEST(StrataMap, VoxelFilterReducesPoints)
{
  const auto raw = StrataMap::load(FIXTURE_DIR, opts(FrameSource::Fused, 0.0));
  const auto vox = StrataMap::load(FIXTURE_DIR, opts(FrameSource::Fused, 0.1));
  EXPECT_EQ(raw.floors()[0].cloud->size(), 8u);
  EXPECT_EQ(vox.floors()[0].cloud->size(), 3u);
}

TEST(StrataMap, CropZ)
{
  const auto m = StrataMap::load(FIXTURE_DIR, opts(FrameSource::Fused));
  const auto c = storeyloc::cropZ(*m.floors()[0].cloud, -0.1, 0.1);
  EXPECT_EQ(c->size(), 7u);
}

TEST(StrataMap, BadFrameSourceName)
{
  EXPECT_THROW(storeyloc::parseFrameSource("bogus"), std::invalid_argument);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
