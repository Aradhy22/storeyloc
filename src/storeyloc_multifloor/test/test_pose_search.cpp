#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "storeyloc_multifloor/pose_search.hpp"

using namespace storeyloc;
using V = Eigen::Vector3d;

namespace
{
void wall(std::vector<V> & m, V a, V b, double h = 2.5)
{
  const double L = (b - a).norm();
  for (double s = 0; s <= L; s += 0.05) {
    for (double z = 0; z <= h; z += 0.25) {m.push_back(a + (b - a) * (s / L) + V(0, 0, z));}
  }
}

std::vector<V> room(bool asymmetric)
{
  std::vector<V> m;
  wall(m, V(-6, -4, 0), V(6, -4, 0)); wall(m, V(6, -4, 0), V(6, 4, 0));
  wall(m, V(6, 4, 0), V(-6, 4, 0)); wall(m, V(-6, 4, 0), V(-6, -4, 0));
  if (asymmetric) {
    wall(m, V(2, 1, 0), V(3.5, 1, 0)); wall(m, V(3.5, 1, 0), V(3.5, 2.2, 0));   // L-shaped pillar
    wall(m, V(-4, -4, 0), V(-4, -2.5, 0));                                        // short spur
  }
  return m;
}

/// Scan taken at base pose (x, y, yaw): map points within 14 m, in the lidar frame (0.3 m above base).
std::vector<V> scanAt(const std::vector<V> & map, double x, double y, double yaw, unsigned seed = 3)
{
  std::mt19937 g(seed);
  std::normal_distribution<double> n(0, 0.01);
  std::vector<V> out;
  const double c = std::cos(yaw), s = std::sin(yaw);
  for (const auto & p : map) {
    const double dx = p.x() - x, dy = p.y() - y;
    V q(c * dx + s * dy, -s * dx + c * dy, p.z() - 0.3);
    if (q.norm() < 14.0) {out.push_back(q + V(n(g), n(g), n(g)));}
  }
  return out;
}

Seed seed(double x, double y, double yaw)
{
  Seed s;
  s.pose.linear() = Eigen::AngleAxisd(yaw, V::UnitZ()).toRotationMatrix();
  s.pose.translation() = V(x, y, 0.0);
  return s;
}
double yawOf(const Eigen::Isometry3d & T) {return std::atan2(T.linear()(1, 0), T.linear()(0, 0));}
}  // namespace

TEST(DistanceField, MatchesNearestPoint)
{
  DistanceField df;
  df.build({V(0, 0, 0), V(3, 0, 0)}, 0.1, 2.0);
  EXPECT_NEAR(df.at(V(0.0, 0.0, 0.0)), 0.0, 0.11);
  EXPECT_NEAR(df.at(V(1.0, 0.0, 0.0)), 1.0, 0.15);
  EXPECT_NEAR(df.at(V(1.5, 0.5, 0.0)), std::hypot(1.5, 0.5), 0.2);
  EXPECT_NEAR(df.at(V(100, 0, 0)), 2.0, 1e-9);   // outside the grid: max distance
}

TEST(PoseSearch, RecoversPoseFromOffsetSeed)
{
  const auto map = room(true);
  DistanceField df;
  df.build(map, 0.1, 0.6);
  const double tx = 0.8, ty = -1.0, tyaw = 0.4;
  const auto scan = scanAt(map, tx, ty, tyaw);
  // seed 2 m / 30 deg away
  const Seed sd = seed(tx + 2.0 * std::cos(0.7), ty + 2.0 * std::sin(0.7), tyaw + 30.0 * M_PI / 180.0);
  SearchParams p;
  const auto r = searchPose(df, scan, {sd}, p);
  ASSERT_TRUE(r.ok) << r.why << " inlier " << r.inlier << " cost " << r.cost << " far " << r.far_cost;
  EXPECT_NEAR(r.pose.translation().x(), tx, 0.1);
  EXPECT_NEAR(r.pose.translation().y(), ty, 0.1);
  EXPECT_NEAR(yawOf(r.pose), tyaw, 2.0 * M_PI / 180.0);
  EXPECT_GT(r.inlier, 0.8);
}

TEST(PoseSearch, SecondSeedMayBeTheRightOne)
{
  const auto map = room(true);
  DistanceField df;
  df.build(map, 0.1, 0.6);
  const auto scan = scanAt(map, -2.0, 1.5, -1.0);
  SearchParams p;
  const auto r = searchPose(df, scan, {seed(5, -3, 0), seed(-1.5, 1.0, -0.9)}, p);
  ASSERT_TRUE(r.ok) << r.why;
  EXPECT_NEAR(r.pose.translation().x(), -2.0, 0.1);
  EXPECT_NEAR(r.pose.translation().y(), 1.5, 0.1);
}

TEST(PoseSearch, GlobalFindsPoseWithoutAnySeedAndAnyYaw)
{
  const auto map = room(true);
  DistanceField df;
  df.build(map, 0.1, 0.6);
  const double tx = -3.1, ty = 2.2, tyaw = 2.6;   // far from where any local seed would be, facing backwards
  const auto scan = scanAt(map, tx, ty, tyaw);
  SearchParams p;
  p.min_inlier = 0.85;
  p.max_cost = 0.05;
  // a local search around a wrong seed with +-45 deg yaw cannot find it
  const auto local = searchPose(df, scan, {seed(4.0, -2.5, 0.0)}, p, 1.5);
  EXPECT_FALSE(local.ok && std::abs(local.pose.translation().x() - tx) < 0.2);
  const auto g = searchPoseGlobal(df, scan, 0.0, p);
  ASSERT_TRUE(g.ok) << g.why << " inlier " << g.inlier << " cost " << g.cost << " far " << g.far_cost;
  EXPECT_NEAR(g.pose.translation().x(), tx, 0.1);
  EXPECT_NEAR(g.pose.translation().y(), ty, 0.1);
  EXPECT_NEAR(yawOf(g.pose), tyaw, 2.0 * M_PI / 180.0);
}

TEST(PoseSearch, GlobalKeepsTheAmbiguityTest)
{
  const auto map = room(false);   // 180-degree symmetric empty room: the pose is ambiguous
  DistanceField df;
  df.build(map, 0.1, 0.6);
  const auto scan = scanAt(map, 1.0, 0.5, 0.3);
  SearchParams p;
  const auto g = searchPoseGlobal(df, scan, 0.0, p);
  EXPECT_FALSE(g.ok);
  EXPECT_NE(g.why.find("ambiguous"), std::string::npos) << g.why;
}

TEST(PoseSearch, MaxCostRejectsMediocreFit)
{
  const auto map = room(true);
  DistanceField df;
  df.build(map, 0.1, 0.6);
  const auto scan = scanAt(map, 0.8, -1.0, 0.4);
  SearchParams p;
  p.max_cost = 1e-6;   // unreachable with 1 cm sensor noise
  const auto r = searchPose(df, scan, {seed(0.8, -1.0, 0.4)}, p);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.why.find("poor fit"), std::string::npos) << r.why;
}

TEST(PoseSearch, RejectsAmbiguousSymmetricMap)
{
  const auto map = room(false);   // empty rectangle: robot at the centre looks the same rotated by 180 deg
  DistanceField df;
  df.build(map, 0.1, 0.6);
  const auto scan = scanAt(map, 0.0, 0.0, 0.0);
  SearchParams p;
  p.yaw_range = M_PI;
  const auto r = searchPose(df, scan, {seed(0.3, -0.2, 0.2)}, p);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.why.find("ambiguous"), std::string::npos) << r.why;
}

TEST(PoseSearch, RejectsPoorFit)
{
  const auto map = room(true);
  DistanceField df;
  df.build(map, 0.1, 0.6);
  // a scan of a completely different place (random points) fits nowhere
  std::mt19937 g(1);
  std::uniform_real_distribution<double> u(-12, 12);
  std::vector<V> junk;
  for (int i = 0; i < 2000; ++i) {junk.emplace_back(u(g), u(g), u(g) * 0.2);}
  SearchParams p;
  const auto r = searchPose(df, junk, {seed(0, 0, 0)}, p);
  EXPECT_FALSE(r.ok);
}

TEST(PoseSearch, StageZeroCeilingsRejectAMediocreFitThatLaxDefaultsAccept)
{
  // 12 % of the scan is clutter (not in the map): inlier fraction ~0.88, which the lax default (min_inlier 0.5, no cost
  // ceiling) accepts, the production ceilings (inlier >= 0.9, cost <= 0.05) do not (s08_drift: accepted 0.83 / cost 0.08)
  const auto map = room(true);
  DistanceField df;
  df.build(map, 0.1, 0.6);
  auto scan = scanAt(map, 0.8, -1.0, 0.4);
  std::mt19937 g(5);
  std::uniform_real_distribution<double> u(-9, 9);
  const size_t n = scan.size() / 8;
  for (size_t i = 0; i < n; ++i) {scan.emplace_back(u(g), u(g), u(g) * 0.1);}
  SearchParams lax;
  const auto a = searchPose(df, scan, {seed(0.8, -1.0, 0.4)}, lax);
  SearchParams strict;
  strict.min_inlier = 0.9; strict.max_cost = 0.05;
  const auto b = searchPose(df, scan, {seed(0.8, -1.0, 0.4)}, strict);
  EXPECT_LT(b.inlier, 0.9) << "inlier " << b.inlier;
  EXPECT_TRUE(a.ok) << a.why;
  EXPECT_FALSE(b.ok);
  EXPECT_NE(b.why.find("poor fit"), std::string::npos) << b.why;
  // a clean scan passes the strict ceilings
  const auto clean = scanAt(map, 0.8, -1.0, 0.4);
  const auto c = searchPose(df, clean, {seed(0.8, -1.0, 0.4)}, strict);
  EXPECT_TRUE(c.ok) << c.why << " cost " << c.cost << " inlier " << c.inlier;
}

TEST(PoseSearch, ScorePoseSeparatesTheRightPoseFromAnOffsetOne)
{
  const auto map = room(true);
  DistanceField df;
  df.build(map, 0.1, 0.6);
  const auto scan = scanAt(map, 0.8, -1.0, 0.4);
  SearchParams p;
  double c0, i0, c1, i1;
  Eigen::Isometry3d T0 = seed(0.8, -1.0, 0.4).pose, T1 = seed(2.3, -1.0, 0.4).pose;
  ASSERT_TRUE(scorePose(df, scan, T0, p, &c0, &i0));
  ASSERT_TRUE(scorePose(df, scan, T1, p, &c1, &i1));
  EXPECT_LT(c0, 0.09);
  EXPECT_GT(i0, 0.95);
  EXPECT_GT(c1, 2.0 * c0);
  EXPECT_LT(i1, i0);
  // the local search around the wrong pose finds the right one (the map verification of the coordinator)
  SearchParams sp;
  sp.min_inlier = 0.0; sp.max_cost = 1e9; sp.ambiguity_ratio = 0.0; sp.yaw_range = 20.0 * M_PI / 180.0;
  const auto r = searchPose(df, scan, {seed(2.3, -1.0, 0.4)}, sp, 2.5);
  EXPECT_NEAR(r.pose.translation().x(), 0.8, 0.15);
  EXPECT_LT(r.cost, 0.6 * c1);
}

TEST(PoseSearch, VerificationSearchIsAmbiguousInAFeaturelessCorridorAndDistinctiveInARoom)
{
  SearchParams sp;
  sp.min_inlier = 0.0; sp.max_cost = 1e9; sp.ambiguity_ratio = 0.0; sp.yaw_range = 20.0 * M_PI / 180.0;
  sp.far_dist = 0.5; sp.far_yaw = 15.0 * M_PI / 180.0;
  // corridor: two long parallel walls, nothing else (an end wall far outside the 14 m scan range)
  std::vector<V> corr;
  wall(corr, V(-30, -1.5, 0), V(30, -1.5, 0)); wall(corr, V(-30, 1.5, 0), V(30, 1.5, 0));
  DistanceField dfc;
  dfc.build(corr, 0.1, 0.6);
  const auto scan_c = scanAt(corr, 0.0, 0.0, 0.0);
  const auto rc = searchPose(dfc, scan_c, {seed(1.5, 0.0, 0.0)}, sp, 2.5);
  ASSERT_GE(rc.far_cost, 0.0);
  EXPECT_LT(rc.far_cost, 1.3 * rc.cost) << "sliding along the axis fits as well: far_cost " << rc.far_cost << " cost " << rc.cost;
  // distinctive room
  const auto map = room(true);
  DistanceField df;
  df.build(map, 0.1, 0.6);
  const auto scan = scanAt(map, 0.8, -1.0, 0.4);
  const auto r = searchPose(df, scan, {seed(2.3, -1.0, 0.4)}, sp, 2.5);
  EXPECT_NEAR(r.pose.translation().x(), 0.8, 0.15);
  if (r.far_cost >= 0.0) {EXPECT_GT(r.far_cost, 1.3 * r.cost) << "far " << r.far_cost << " cost " << r.cost;}
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
