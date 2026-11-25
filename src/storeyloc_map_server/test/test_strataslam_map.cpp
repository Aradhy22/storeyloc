#include <gtest/gtest.h>

#include <pcl/io/pcd_io.h>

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

// Floor 0 of a copy of the fixture gets 4 main keyframes (ids 0-3, odometry chain) and a 3-keyframe island
// (ids 10-12) joined to the main group only by a weak `bridge` edge. Each keyframe has a 1-point cloud at
// (id, 0, 0) in its base frame, identity rotation, pose x = id.
static fs::path makeIslandMap(const std::string & name, bool with_clouds = true)
{
  const fs::path tmp = fs::temp_directory_path() / name;
  fs::remove_all(tmp);
  fs::copy(FIXTURE_DIR, tmp, fs::copy_options::recursive);
  const fs::path fd = tmp / "floor_000";
  std::ofstream kf(fd / "keyframes.csv");
  kf << "id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n";
  const int ids[] = {0, 1, 2, 3, 10, 11, 12};
  for (int id : ids) {kf << id << "," << id * 1000000000LL << "," << (id >= 10 ? 1 : 0) << "," << id << ",0,0,0,0,0,1\n";}
  kf.close();
  std::ofstream ed(fd / "edges.csv");
  ed << "type,from,to,measurement,info_dim,information\n"
     << "odometry,1,0,0,6,0\nodometry,2,1,0,6,0\nodometry,3,2,0,6,0\n"
     << "bridge,10,3,0,6,0\nodometry,11,10,0,6,0\nodometry,12,11,0,6,0\n";
  ed.close();
  if (with_clouds) {
    fs::create_directories(fd / "clouds");
    for (int id : ids) {
      pcl::PointCloud<pcl::PointXYZ> c;
      c.push_back(pcl::PointXYZ(0.f, 0.f, 0.f));  // base-frame point at the keyframe origin -> floor x = id
      pcl::io::savePCDFileBinary((fd / "clouds" / (std::to_string(id) + ".pcd")).string(), c);
    }
  }
  return tmp;
}

TEST(StrataMap, DropsSmallDisconnectedGroup)
{
  const fs::path tmp = makeIslandMap("storeyloc_island");
  LoadOptions o = opts(FrameSource::FloorLocal);
  o.min_component_keyframes = 20;
  const auto m = StrataMap::load(tmp.string(), o);
  const auto & f = m.floors()[0];
  EXPECT_EQ(f.n_components, 2);
  EXPECT_EQ(f.keyframes.size(), 4u);
  ASSERT_EQ(f.dropped_keyframes.size(), 3u);
  EXPECT_EQ(f.dropped_keyframes[0], 10);
  ASSERT_EQ(f.cloud->size(), 4u);  // rebuilt from the kept keyframes' clouds
  for (const auto & p : *f.cloud) {EXPECT_LT(p.x, 3.5f);}
  // the other floor has no edges.csv: untouched
  EXPECT_EQ(m.floors()[1].dropped_keyframes.size(), 0u);
  EXPECT_EQ(m.floors()[1].keyframes.size(), 1u);
  fs::remove_all(tmp);
}

TEST(StrataMap, ThresholdZeroKeepsIsland)
{
  const fs::path tmp = makeIslandMap("storeyloc_island0");
  LoadOptions o = opts(FrameSource::FloorLocal);
  o.min_component_keyframes = 0;
  const auto m = StrataMap::load(tmp.string(), o);
  EXPECT_EQ(m.floors()[0].keyframes.size(), 7u);
  EXPECT_TRUE(m.floors()[0].dropped_keyframes.empty());
  EXPECT_EQ(m.floors()[0].cloud->size(), 8u);  // original floor_cloud.pcd untouched
  fs::remove_all(tmp);
}

TEST(StrataMap, IslandAtOrAboveThresholdKeptWithWarning)
{
  const fs::path tmp = makeIslandMap("storeyloc_island3");
  LoadOptions o = opts(FrameSource::FloorLocal);
  o.min_component_keyframes = 3;  // island has exactly 3: kept
  const auto m = StrataMap::load(tmp.string(), o);
  EXPECT_EQ(m.floors()[0].keyframes.size(), 7u);
  EXPECT_TRUE(m.floors()[0].dropped_keyframes.empty());
  EXPECT_NE(m.warnings().find("disconnected group of 3"), std::string::npos) << m.warnings();
  fs::remove_all(tmp);
}

TEST(StrataMap, IslandNotDroppedWithoutKeyframeClouds)
{
  const fs::path tmp = makeIslandMap("storeyloc_island_nocl", false);
  const auto m = StrataMap::load(tmp.string(), opts(FrameSource::FloorLocal));
  EXPECT_EQ(m.floors()[0].keyframes.size(), 7u);
  EXPECT_TRUE(m.floors()[0].dropped_keyframes.empty());
  EXPECT_FALSE(m.warnings().empty());
  fs::remove_all(tmp);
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
