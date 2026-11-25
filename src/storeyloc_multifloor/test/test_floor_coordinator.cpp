#include <gtest/gtest.h>

#include <cmath>

#include "storeyloc_multifloor/floor_coordinator.hpp"

using namespace storeyloc;

namespace
{
Eigen::Isometry3d pose(double x, double y, double z, double yaw)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, z);
  return T;
}
double yawOf(const Eigen::Isometry3d & T) {return std::atan2(T.linear()(1, 0), T.linear()(0, 0));}

CoordinatorParams params()
{
  CoordinatorParams p;
  // floor 0 = map frame; floor 1 rotated 90 deg and shifted; floor 2 shifted
  p.T_map_floor = {pose(0, 0, 0, 0), pose(10, 20, 3.5, M_PI / 2), pose(1, 2, 7.0, 0.0)};
  p.floor_z = {0.0, 0.05, 0.02};
  return p;
}

/// Drives scans (10 Hz) and localizer poses with a fixed latency of one scan.
struct Sim
{
  FloorCoordinator c;
  double t{0.0};
  int fwd{0}, gated{0};
  Eigen::Isometry3d robot{pose(1, 0, 0, 0)};  // pose the localizer would report in the current floor frame
  explicit Sim(const CoordinatorParams & p)
  : c(p) {}
  void step(const std::string & state, const std::string & kind, int floor)
  {
    t += 0.1;
    c.onBelief(t, floor, state, kind);
    if (c.onScan(t, t)) {
      ++fwd;
      c.onPose(t, t, robot);
    } else {
      ++gated;
    }
    c.tick(t);
  }
};
}  // namespace

TEST(Transform, FloorToFloorUsesFusedTransformsAndFloorZ)
{
  const auto p = params();
  // base at (1, 0) in floor 0 -> floor 1 frame: T1^-1 * (1,0): (1,0)-(10,20) = (-9,-20); Rz(-90)(x,y) = (y, -x)
  const auto T1 = transformPoseBetweenFloors(p, 0, 1, pose(1, 0, 1.7, 0.3));
  EXPECT_NEAR(T1.translation().x(), -20.0, 1e-9);
  EXPECT_NEAR(T1.translation().y(), 9.0, 1e-9);
  EXPECT_NEAR(T1.translation().z(), 0.05, 1e-12);   // z from floor 1, not from the old estimate
  EXPECT_NEAR(yawOf(T1), 0.3 - M_PI / 2, 1e-9);
  // round trip (xy, yaw)
  const auto T0 = transformPoseBetweenFloors(p, 1, 0, T1);
  EXPECT_NEAR(T0.translation().x(), 1.0, 1e-9);
  EXPECT_NEAR(T0.translation().y(), 0.0, 1e-9);
  EXPECT_NEAR(yawOf(T0), 0.3, 1e-9);
  // same floor: identity on xy/yaw
  const auto Ts = transformPoseBetweenFloors(p, 2, 2, pose(3, 4, 9, -1.0));
  EXPECT_NEAR(Ts.translation().x(), 3.0, 1e-12);
  EXPECT_NEAR(yawOf(Ts), -1.0, 1e-12);
}

TEST(Coordinator, TracksAndForwardsOnFloor)
{
  Sim s(params());
  for (int i = 0; i < 20; ++i) {s.step("on_floor", "none", 0);}
  EXPECT_EQ(s.fwd, 20);
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
  int f; Eigen::Isometry3d T;
  ASSERT_TRUE(s.c.hint(&f, &T));
  EXPECT_EQ(f, 0);
}

TEST(Coordinator, ElevatorGatesScansAndSwitchSequence)
{
  Sim s(params());
  s.c.takeActions();
  for (int i = 0; i < 30; ++i) {s.step("on_floor", "none", 0);}
  const int before = s.fwd;
  s.robot = pose(5, 6, 0.0, 0.5);  // the robot has moved to the elevator; this is the last good pose
  for (int i = 0; i < 40; ++i) {s.step("on_floor", "none", 0);}
  const int fwd_before_ride = s.fwd;
  ASSERT_GT(fwd_before_ride, before);
  s.robot = pose(-100, -100, 5, 2.0);  // garbage a scan matcher would report inside the moving cabin
  // ride detected
  s.step("transitioning", "elevator", 0);
  EXPECT_EQ(s.c.state(), CoordState::Gated);
  for (int i = 0; i < 100; ++i) {s.step("transitioning", "elevator", 0);}
  EXPECT_EQ(s.fwd, fwd_before_ride) << "no scan may be forwarded during the ride";
  EXPECT_GE(s.gated, 100);
  // the held hint is the last good pose (floor 0 frame), never the garbage
  int f; Eigen::Isometry3d T;
  ASSERT_TRUE(s.c.hint(&f, &T));
  EXPECT_EQ(f, 0);
  EXPECT_NEAR(T.translation().x(), 5.0, 1e-9);
  s.c.takeActions();
  // floor committed 0 -> 2
  s.step("on_floor", "none", 2);
  auto acts = s.c.takeActions();
  ASSERT_EQ(acts.size(), 1u);
  EXPECT_EQ(acts[0].type, CoordAction::SelectFloor);
  EXPECT_EQ(acts[0].floor, 2);
  EXPECT_EQ(s.c.state(), CoordState::WaitMap);
  // no initialpose until the new map is confirmed
  for (int i = 0; i < 10; ++i) {s.step("on_floor", "none", 2);}
  EXPECT_TRUE(s.c.takeActions().empty());
  EXPECT_EQ(s.c.state(), CoordState::WaitMap);
  s.c.onFloorInfo(s.t, 2);
  acts = s.c.takeActions();
  ASSERT_EQ(acts.size(), 1u);  // "map published" log
  for (int i = 0; i < 4; ++i) {s.step("on_floor", "none", 2);}
  acts = s.c.takeActions();
  ASSERT_EQ(acts.size(), 1u);
  EXPECT_EQ(acts[0].type, CoordAction::InitialPose);
  EXPECT_EQ(acts[0].floor, 2);
  // last good pose (5,6,yaw 0.5) in floor 0 -> floor 2 frame (T2 = shift (1,2), no rotation), z from floor 2
  EXPECT_NEAR(acts[0].pose.translation().x(), 4.0, 1e-9);
  EXPECT_NEAR(acts[0].pose.translation().y(), 4.0, 1e-9);
  EXPECT_NEAR(acts[0].pose.translation().z(), 0.02, 1e-12);
  EXPECT_NEAR(yawOf(acts[0].pose), 0.5, 1e-9);
  EXPECT_EQ(s.c.floor(), 2);
  // scans are still held during the settling delay, then resume
  EXPECT_FALSE(s.c.onScan(s.t, s.t));
  const int fwd0 = s.fwd;
  s.robot = pose(4.0, 4.0, 0.02, 0.5);
  for (int i = 0; i < 6; ++i) {s.step("on_floor", "none", 2);}
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
  EXPECT_GT(s.fwd, fwd0);
}

TEST(Coordinator, StairsGateThenSwitchFromPoseBeforeTheClimb)
{
  Sim s(params());
  s.robot = pose(2, 1, 0, 0.3);
  for (int i = 0; i < 40; ++i) {s.step("on_floor", "none", 0);}
  const auto before_climb = s.robot;
  const int f0 = s.fwd;
  for (int i = 0; i < 50; ++i) {
    s.robot = pose(2 + 0.05 * i, 1, 0.07 * i, 0.3);   // climbing: the (wrong) poses must not be used
    s.step("transitioning", "stairs", 0);
  }
  EXPECT_LE(s.fwd - f0, 6) << "stairs: blind segment, scans gated once the climb is detected";
  EXPECT_EQ(s.c.state(), CoordState::Gated);
  s.c.takeActions();
  s.step("on_floor", "none", 1);   // committed 0 -> 1
  auto a = s.c.takeActions();
  ASSERT_EQ(a.size(), 1u);
  EXPECT_EQ(a[0].type, CoordAction::SelectFloor);
  s.c.onFloorInfo(s.t, 1);
  s.c.takeActions();
  for (int i = 0; i < 4; ++i) {s.step("on_floor", "none", 1);}
  a = s.c.takeActions();
  ASSERT_EQ(a.size(), 1u);
  ASSERT_EQ(a[0].type, CoordAction::InitialPose);
  const auto exp = transformPoseBetweenFloors(params(), 0, 1, before_climb);
  EXPECT_NEAR((a[0].pose.translation().head<2>() - exp.translation().head<2>()).norm(), 0.0, 0.1);
}

TEST(Coordinator, StalePosesFromOldMapAreDroppedAfterSwitch)
{
  Sim s(params());
  for (int i = 0; i < 10; ++i) {s.step("on_floor", "none", 0);}
  s.step("on_floor", "none", 1);
  s.c.onFloorInfo(s.t, 1);
  // advance time with the coordinator only (no scans) until it is tracking again
  while (s.c.state() != CoordState::Tracking) {
    s.t += 0.1;
    s.c.tick(s.t);
  }
  s.c.takeActions();
  const double t_first = s.t + 0.1;
  EXPECT_FALSE(s.c.onPose(s.t, s.t - 0.5, pose(9, 9, 0, 0)));  // in-flight pose of an old scan
  EXPECT_TRUE(s.c.onScan(t_first, t_first));
  EXPECT_FALSE(s.c.onPose(t_first, t_first - 0.1, pose(9, 9, 0, 0)));
  EXPECT_TRUE(s.c.onPose(t_first, t_first, pose(1, 1, 0, 0)));
}

TEST(Coordinator, MapWaitTimeoutStillSendsInitialPose)
{
  auto p = params();
  p.map_wait_timeout_s = 2.0;
  Sim s(p);
  for (int i = 0; i < 10; ++i) {s.step("on_floor", "none", 0);}
  s.step("on_floor", "none", 1);
  for (int i = 0; i < 30; ++i) {s.step("on_floor", "none", 1);}
  bool got = false;
  for (const auto & a : s.c.takeActions()) {got = got || a.type == CoordAction::InitialPose;}
  EXPECT_TRUE(got);
}

TEST(Coordinator, ElevatorFalseAlarmReseedsSameFloor)
{
  Sim s(params());
  s.robot = pose(2, 3, 0, 0.1);
  for (int i = 0; i < 20; ++i) {s.step("on_floor", "none", 0);}
  s.step("transitioning", "elevator", 0);
  ASSERT_EQ(s.c.state(), CoordState::Gated);
  s.c.takeActions();
  s.step("on_floor", "none", 0);
  const auto a = s.c.takeActions();
  bool init = false;
  for (const auto & x : a) {if (x.type == CoordAction::InitialPose && x.floor == 0) {init = true;}}
  EXPECT_TRUE(init);
  for (int i = 0; i < 5; ++i) {s.step("on_floor", "none", 0);}
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
}

TEST(Coordinator, WalkingRobotInElevatorKindIsNotGated)
{
  // The estimator already tells stairs from a cabin (localizer z, walking speed). A robot that walks (localizer xy
  // velocity) while the kind says "elevator" is moving about the cabin recess, not riding: no gate, no remap to stairs
  // (s08_drift: 21 s of blinded scans while the robot walked in the recess).
  Sim s(params());
  for (int i = 0; i < 40; ++i) {
    s.robot = pose(1 + 0.05 * i, 0, 0, 0);   // 0.5 m/s
    s.step("transitioning", "elevator", 0);
  }
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
  EXPECT_EQ(s.gated, 0);
  EXPECT_EQ(s.c.status(), "tracking");
  // standing still in the cabin with the same kind: that IS a ride
  for (int i = 0; i < 40; ++i) {s.step("transitioning", "elevator", 0);}
  EXPECT_EQ(s.c.state(), CoordState::Gated);
  EXPECT_EQ(s.c.gateKind(), "elevator");
}

TEST(Coordinator, StairsKindGatesScansAndPublishesNoPose)
{
  Sim s(params());
  for (int i = 0; i < 10; ++i) {s.step("on_floor", "none", 0);}
  const int f0 = s.fwd;
  s.step("transitioning", "stairs", 0);
  EXPECT_EQ(s.c.state(), CoordState::Gated);
  for (int i = 0; i < 50; ++i) {s.step("transitioning", "stairs", 0);}
  EXPECT_EQ(s.fwd, f0) << "no scan forwarded during the stairs climb";
  EXPECT_FALSE(s.c.onPose(s.t, s.t, pose(50, 50, 0, 0))) << "no pose accepted (published) while gated";
}

namespace
{
struct SearchSim : Sim
{
  std::vector<std::vector<Seed>> calls;
  std::vector<double> radii, yaws;
  std::vector<int> stages;
  std::vector<bool> globals;
  int fail_first{0};
  Eigen::Isometry3d found{pose(7, 8, 0.0, 0.9)};
  static CoordinatorParams make(SearchSim * self, CoordinatorParams p)
  {
    p.search_enabled = true;
    p.arrivals.push_back({1, "stairs", pose(0, 0, 0.0, 0.0), "arrival_stairs"});
    p.arrivals.push_back({2, "stairs", pose(9, 9, 0.0, 0.0), "other_floor"});
    p.search_fn = [self](const SearchRequest & rq) {
      SearchOutcome o;
      self->calls.push_back(rq.seeds);
      self->radii.push_back(rq.radius);
      self->stages.push_back(rq.stage);
      self->globals.push_back(rq.global);
      self->yaws.push_back(rq.yaw_range);
      o.ran = true;
      o.info = "floor " + std::to_string(rq.floor);
      o.ok = static_cast<int>(self->calls.size()) > self->fail_first;
      o.pose = self->found;
      return o;
    };
    return p;
  }
  explicit SearchSim(int fail = 0)
  : Sim(make(this, params())) {fail_first = fail;}
};
}  // namespace

TEST(Coordinator, SwitchRunsSearchWithArrivalSeedsBeforeInitialPose)
{
  SearchSim s;
  for (int i = 0; i < 40; ++i) {s.step("on_floor", "none", 0);}
  s.step("transitioning", "stairs", 0);
  for (int i = 0; i < 20; ++i) {s.step("transitioning", "stairs", 0);}
  s.c.takeActions();
  s.step("on_floor", "none", 1);   // committed 0 -> 1
  s.c.onFloorInfo(s.t, 1);
  for (int i = 0; i < 8; ++i) {s.step("on_floor", "none", 1);}
  ASSERT_EQ(s.calls.size(), 1u);
  // seeds: last good pose transformed + the arrival pose of floor 1 for stairs (not floor 2's)
  ASSERT_EQ(s.calls[0].size(), 2u);
  EXPECT_EQ(s.calls[0][0].label, "last_good");
  EXPECT_EQ(s.calls[0][1].label, "arrival_stairs");
  bool init = false;
  for (const auto & a : s.c.takeActions()) {
    if (a.type == CoordAction::InitialPose) {
      init = true;
      EXPECT_EQ(a.floor, 1);
      EXPECT_NEAR(a.pose.translation().x(), 7.0, 1e-9) << "initialpose is the refined search result";
    }
  }
  EXPECT_TRUE(init);
  EXPECT_EQ(s.c.floor(), 1);
}

TEST(Coordinator, SearchRetriesAndWidensRadius)
{
  SearchSim s(/*fail*/ 40);
  for (int i = 0; i < 40; ++i) {s.step("on_floor", "none", 0);}
  s.step("on_floor", "none", 1);
  s.c.onFloorInfo(s.t, 1);
  for (int i = 0; i < 80; ++i) {s.step("on_floor", "none", 1);}
  EXPECT_EQ(s.c.state(), CoordState::Searching);
  EXPECT_EQ(s.c.status(), "searching");
  EXPECT_GT(s.calls.size(), 10u);
  EXPECT_GT(s.radii.back(), s.radii.front()) << "radius widens while the search keeps failing";
  EXPECT_FALSE(s.c.onScan(s.t, s.t)) << "scans stay gated while searching";
}

TEST(Coordinator, LostLocalizerTriggersSearchAroundLastGoodPose)
{
  SearchSim s;
  s.found = pose(3, 3, 0.0, 0.1);
  for (int i = 0; i < 30; ++i) {s.step("on_floor", "none", 0);}   // tracking, poses flow
  ASSERT_EQ(s.c.state(), CoordState::Tracking);
  // the localizer stops producing poses while scans are forwarded
  for (int i = 0; i < 30; ++i) {
    s.t += 0.1;
    s.c.onBelief(s.t, 0, "on_floor", "none");
    s.c.onScan(s.t, s.t);
    s.c.tick(s.t);
    if (s.c.state() != CoordState::Tracking) {break;}
  }
  EXPECT_EQ(s.c.state(), CoordState::Searching);
  EXPECT_EQ(s.c.status(), "lost");
  s.c.tick(s.t + 0.5);
  ASSERT_GE(s.calls.size(), 1u);
  ASSERT_EQ(s.calls[0].size(), 1u);
  EXPECT_NEAR(s.calls[0][0].pose.translation().x(), 1.0, 1e-9);   // around the last good pose
  EXPECT_EQ(s.c.floor(), 0);   // same floor: no map switch
  bool init = false;
  for (const auto & a : s.c.takeActions()) {
    EXPECT_NE(a.type, CoordAction::SelectFloor);
    init = init || (a.type == CoordAction::InitialPose && a.floor == 0);
  }
  EXPECT_TRUE(init);
}

TEST(Coordinator, PostSwitchLostTimeoutIsShorter)
{
  SearchSim s;
  for (int i = 0; i < 30; ++i) {s.step("on_floor", "none", 0);}
  s.step("on_floor", "none", 1);
  s.c.onFloorInfo(s.t, 1);
  while (s.c.state() != CoordState::Tracking) {s.t += 0.1; s.c.tick(s.t);}
  // forward scans, no poses: lost after 1.0 s (not 1.5 s)
  int n = 0;
  while (s.c.state() == CoordState::Tracking && n < 30) {
    s.t += 0.1; ++n;
    s.c.onScan(s.t, s.t);
    s.c.tick(s.t);
  }
  EXPECT_LE(n, 13);
  EXPECT_EQ(s.c.state(), CoordState::Searching);
}

TEST(Coordinator, SearchEscalatesLocalWiderThenWholeFloor)
{
  SearchSim s(/*fail*/ 1000);
  for (int i = 0; i < 40; ++i) {s.step("on_floor", "none", 0);}
  s.step("on_floor", "none", 1);
  s.c.onFloorInfo(s.t, 1);
  for (int i = 0; i < 100; ++i) {s.step("on_floor", "none", 1);}   // 10 s of failing searches
  ASSERT_GT(s.stages.size(), 10u);
  EXPECT_EQ(s.stages.front(), 0);
  EXPECT_FALSE(s.globals.front());
  EXPECT_EQ(s.stages.back(), 2);
  EXPECT_TRUE(s.globals.back()) << "last resort is the whole-floor search";
  // stages are monotone, stage 1 is wider (radius and yaw) than stage 0
  for (size_t i = 1; i < s.stages.size(); ++i) {EXPECT_GE(s.stages[i], s.stages[i - 1]);}
  double r0 = 0, r1 = 0, y0 = 0, y1 = 0;
  for (size_t i = 0; i < s.stages.size(); ++i) {
    if (s.stages[i] == 0) {r0 = s.radii[i]; y0 = s.yaws[i];}
    if (s.stages[i] == 1) {r1 = s.radii[i]; y1 = s.yaws[i];}
  }
  EXPECT_GT(r1, r0);
  EXPECT_GT(y1, y0);
  // the whole-floor search keeps being retried while lost (periodic retry), and scans stay gated
  size_t n_global = 0;
  for (bool g : s.globals) {n_global += g ? 1 : 0;}
  EXPECT_GT(n_global, 3u);
  EXPECT_EQ(s.c.state(), CoordState::Searching);
  // an eventual success from the global stage re-initialises the localizer
  s.fail_first = static_cast<int>(s.calls.size());
  for (int i = 0; i < 5; ++i) {s.step("on_floor", "none", 1);}
  bool init = false;
  for (const auto & a : s.c.takeActions()) {init = init || a.type == CoordAction::InitialPose;}
  EXPECT_TRUE(init);
}

TEST(Coordinator, FalseAlarmSearchRadiusGrowsWithGatedTime)
{
  SearchSim s;
  s.fail_first = 1000;
  s.robot = pose(2, 3, 0, 0.1);
  for (int i = 0; i < 20; ++i) {s.step("on_floor", "none", 0);}
  s.step("transitioning", "elevator", 0);
  ASSERT_EQ(s.c.state(), CoordState::Gated);
  for (int i = 0; i < 100; ++i) {s.step("transitioning", "elevator", 0);}   // 10 s gated
  s.step("on_floor", "none", 0);
  s.step("on_floor", "none", 0);
  ASSERT_FALSE(s.radii.empty());
  EXPECT_GT(s.radii.front(), 3.0 + 1.2 * 8.0) << "the robot may have walked away while scans were gated";
}

TEST(Coordinator, PoorFitWhileTrackingTriggersSearch)
{
  SearchSim s;
  s.found = pose(3, 3, 0.0, 0.1);
  for (int i = 0; i < 30; ++i) {s.step("on_floor", "none", 0); s.c.onAlignment(s.t, 0.01);}
  ASSERT_EQ(s.c.state(), CoordState::Tracking);
  // poses keep arriving but the matcher reports a poor fit (wrong-but-tracking)
  int n = 0;
  while (s.c.state() == CoordState::Tracking && n < 40) {
    s.step("on_floor", "none", 0);
    s.c.onAlignment(s.t, 0.2);
    ++n;
  }
  EXPECT_EQ(s.c.state(), CoordState::Searching);
  EXPECT_LE(n, 13) << "declared lost after ~fit_bad_s";
  EXPECT_EQ(s.c.status(), "lost");
  // the seed is the last pose accepted before the fit went bad
  s.c.tick(s.t + 0.5);
  ASSERT_GE(s.calls.size(), 1u);
  EXPECT_NEAR(s.calls[0][0].pose.translation().x(), 1.0, 1e-9);
}

TEST(Coordinator, PoorFitBlipOrGraceDoesNotTrigger)
{
  SearchSim s;
  for (int i = 0; i < 30; ++i) {s.step("on_floor", "none", 0); s.c.onAlignment(s.t, 0.01);}
  // a 0.5 s blip is not lost
  for (int i = 0; i < 5; ++i) {s.step("on_floor", "none", 0); s.c.onAlignment(s.t, 0.2);}
  for (int i = 0; i < 10; ++i) {s.step("on_floor", "none", 0); s.c.onAlignment(s.t, 0.01);}
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
  // right after a floor switch the matcher is still converging: bad scores inside the grace period are ignored
  s.step("on_floor", "none", 1);
  s.c.onFloorInfo(s.t, 1);
  while (s.c.state() != CoordState::Tracking) {s.step("on_floor", "none", 1); s.c.onAlignment(s.t, 0.5);}
  const double t_resume = s.t;
  while (s.t < t_resume + 1.0) {s.step("on_floor", "none", 1); s.c.onAlignment(s.t, 0.5);}
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
}

TEST(Coordinator, LongGateIsReleasedAsFalseAlarm)
{
  SearchSim s;
  for (int i = 0; i < 20; ++i) {s.step("on_floor", "none", 0);}
  s.step("transitioning", "stairs", 0);
  ASSERT_EQ(s.c.state(), CoordState::Gated);
  s.t += 100.0;
  s.c.tick(s.t);
  EXPECT_NE(s.c.state(), CoordState::Gated);
}

TEST(Coordinator, LoadsMapParams)
{
  const std::string dir = std::string(STOREYLOC_SOURCE_DIR) + "/../storeyloc_map_server/test/fixtures/two_floor_map";
  const auto p = loadCoordinatorParamsFromMap(dir);
  ASSERT_EQ(p.T_map_floor.size(), 2u);
  EXPECT_NEAR(p.T_map_floor[1].translation().x(), 10.0, 1e-9);
  EXPECT_NEAR(yawOf(p.T_map_floor[1]), M_PI / 2, 1e-9);
  EXPECT_NEAR(p.floor_z[0], 0.0, 1e-9);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

namespace
{
/// Tracking simulator with a map-verification stub.
struct VerifySim : Sim
{
  VerifyOutcome out{[] {VerifyOutcome o; o.loc_inlier = 0.95; o.best_inlier = 0.95; return o;}()};
  int calls{0};
  VerifyRequest last;
  static CoordinatorParams make(VerifySim * self, CoordinatorParams p)
  {
    p.search_enabled = true;
    p.search_fn = [](const SearchRequest &) {
      SearchOutcome o; o.ran = true; o.ok = true; o.pose = pose(2, 2, 0, 0); return o;
    };
    p.verify_fn = [self](const VerifyRequest & rq) {++self->calls; self->last = rq; return self->out;};
    return p;
  }
  VerifySim()
  : Sim(make(this, params())) {}
  /// One scan + alignment score + pose (the score belongs to the same scan stamp).
  bool scanPose(double fit, const Eigen::Isometry3d & T)
  {
    t += 0.1;
    c.onBelief(t, 0, "on_floor", "none");
    c.onScan(t, t);
    c.onAlignment(t, fit, t);
    const bool pub = c.onPose(t, t, T);
    c.tick(t);
    return pub;
  }
};
}  // namespace

TEST(CoordinatorVerify, SuspicionIsRelativeToTheRunningHealthyMedianAndAbsoluteFloor)
{
  VerifySim s;
  s.out.ran = true; s.out.loc_cost = 0.1; s.out.best_cost = 0.1; s.out.best_pose = pose(1, 0, 0, 0);   // inliers 0.95
  for (int i = 0; i < 60; ++i) {EXPECT_TRUE(s.scanPose(0.010, pose(1, 0, 0, 0)));}
  EXPECT_EQ(s.calls, 0) << "healthy scores are never verified";
  s.scanPose(0.035, pose(1, 0, 0, 0));   // 3.5x the median but below the absolute floor 0.04
  EXPECT_EQ(s.calls, 0);
  s.scanPose(0.045, pose(1, 0, 0, 0));
  EXPECT_EQ(s.calls, 1) << "a jump above both max(0.04, 2.5 x median) is verified";
  // a persistently elevated but verified-fine region: still publishes
  for (int i = 0; i < 30; ++i) {EXPECT_TRUE(s.scanPose(0.08, pose(1, 0, 0, 0)));}
  EXPECT_EQ(s.calls, 31);
  EXPECT_EQ(s.c.verifyRejected(), 0);
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
}

TEST(CoordinatorVerify, WrongPoseWithAClearlyBetterNeighbourIsWithheldAndCorrectedWithoutALostSearch)
{
  VerifySim s;
  for (int i = 0; i < 40; ++i) {s.scanPose(0.012, pose(1, 0, 0, 0));}
  s.c.takeActions();
  // the localizer reports a pose 1.9 m off with a mediocre score; the local search finds a pose that fits much better
  s.out.ran = true; s.out.loc_cost = 0.12; s.out.loc_inlier = 0.85;
  s.out.best_cost = 0.03; s.out.best_inlier = 0.96; s.out.best_pose = pose(3.0, 0.0, 0.5, 0.0);
  EXPECT_FALSE(s.scanPose(0.05, pose(1.1, 0, 1.2, 0))) << "the rejected pose is not published";
  EXPECT_EQ(s.c.verifyRejected(), 1);
  bool init = false, lost = false;
  for (const auto & a : s.c.takeActions()) {
    if (a.type == CoordAction::InitialPose) {
      init = true;
      EXPECT_NEAR(a.pose.translation().x(), 3.0, 1e-9);
      EXPECT_NEAR(a.pose.translation().z(), 0.0, 1e-9) << "re-initialised at the floor's base height, not at the search z";
    }
    if (a.text.find("lost") != std::string::npos && a.text.find("no acceptable") == std::string::npos) {lost = true;}
  }
  EXPECT_TRUE(init);
  EXPECT_FALSE(lost) << "a correction is not a lost-localizer event";
  EXPECT_EQ(s.c.state(), CoordState::Settling);
}

TEST(CoordinatorVerify, RejectedPoseWithoutAcceptableCorrectionIsWithheldThenLostAfterThePatience)
{
  VerifySim s;
  for (int i = 0; i < 40; ++i) {s.scanPose(0.012, pose(1, 0, 0, 0));}
  s.c.takeActions();
  s.out.ran = true; s.out.loc_cost = 0.4; s.out.loc_inlier = 0.3;
  s.out.best_cost = 0.09; s.out.best_inlier = 0.7; s.out.best_pose = pose(3.0, 0.0, 0.0, 0.0);   // better, but not an acceptable fit
  const double t0 = s.t + 0.1;
  int n = 0;
  while (s.c.state() == CoordState::Tracking && n < 40) {
    EXPECT_FALSE(s.scanPose(0.2, pose(1.1, 0, 0, 0)));
    ++n;
  }
  bool lost = false;
  for (const auto & a : s.c.takeActions()) {if (a.text.find("localizer lost") != std::string::npos) {lost = true;}}
  EXPECT_TRUE(lost);
  EXPECT_NE(s.c.state(), CoordState::Tracking);
  EXPECT_GE(s.t - t0, 1.0) << "withheld for the patience first";
  EXPECT_LE(s.t - t0, 1.5);
}

TEST(CoordinatorVerify, WithheldPoseIsCorrectedWhenALaterScanOffersAnAcceptableFit)
{
  VerifySim s;
  for (int i = 0; i < 40; ++i) {s.scanPose(0.012, pose(1, 0, 0, 0));}
  s.out.ran = true; s.out.loc_cost = 0.4; s.out.loc_inlier = 0.3;
  s.out.best_cost = 0.09; s.out.best_inlier = 0.7; s.out.best_pose = pose(3.0, 0.0, 0.0, 0.0);
  for (int i = 0; i < 4; ++i) {EXPECT_FALSE(s.scanPose(0.2, pose(1.1, 0, 0, 0)));}
  EXPECT_EQ(s.c.state(), CoordState::Tracking) << "still waiting, not lost";
  s.out.best_cost = 0.03; s.out.best_inlier = 0.95;
  EXPECT_FALSE(s.scanPose(0.2, pose(1.1, 0, 0, 0)));
  EXPECT_EQ(s.c.state(), CoordState::Settling) << "corrected";
}

TEST(CoordinatorVerify, DegenerateButRightPoseIsPublished)
{
  // corridor-like degeneracy: the localizer's own pose is the best one (s08: fitness 0.09 with 0.2 m error)
  VerifySim s;
  for (int i = 0; i < 40; ++i) {s.scanPose(0.012, pose(1, 0, 0, 0));}
  s.out.ran = true; s.out.loc_cost = 0.14; s.out.loc_inlier = 0.83; s.out.best_cost = 0.139; s.out.best_inlier = 0.84;
  s.out.best_pose = pose(1.05, 0.02, 0.0, 0.0);
  EXPECT_TRUE(s.scanPose(0.09, pose(1, 0, 0, 0)));
  // a far candidate that is only marginally better (ratio 0.92) is not a rejection either
  s.out.best_cost = 0.13; s.out.best_pose = pose(2.5, 0, 0, 0);
  EXPECT_TRUE(s.scanPose(0.09, pose(1, 0, 0, 0)));
  EXPECT_EQ(s.c.verifyRejected(), 0);
}

TEST(CoordinatorVerify, UnverifiableScanDoesNotBlockPoses)
{
  VerifySim s;
  for (int i = 0; i < 40; ++i) {s.scanPose(0.012, pose(1, 0, 0, 0));}
  s.out.ran = false;   // no scan with this stamp / no map
  EXPECT_TRUE(s.scanPose(0.06, pose(1, 0, 0, 0))) << "suspicious but unverifiable and below the poor-fit score: published";
  EXPECT_FALSE(s.scanPose(0.3, pose(1, 0, 0, 0))) << "the old poor-fit rule still applies when nothing can be verified";
}

TEST(Coordinator, WrongAcceptedReinitialisationIsDroppedQuickly)
{
  // after a search re-initialisation after a loss the score is watched with a short grace and persistence
  SearchSim s;
  s.found = pose(3, 3, 0.0, 0.1);
  for (int i = 0; i < 30; ++i) {s.step("on_floor", "none", 0); s.c.onAlignment(s.t, 0.01);}
  for (int i = 0; i < 15; ++i) {s.step("on_floor", "none", 0); s.c.onAlignment(s.t, 0.3);}   // lost by poor fit
  while (s.c.state() != CoordState::Tracking) {s.step("on_floor", "none", 0);}
  const double t_resume = s.t;
  int n = 0;
  while (s.c.state() == CoordState::Tracking && n < 60) {s.step("on_floor", "none", 0); s.c.onAlignment(s.t, 0.3); ++n;}
  EXPECT_EQ(s.c.state(), CoordState::Searching);
  EXPECT_LE(s.t - t_resume, 1.2) << "dropped within verify_grace_s + verify_bad_s, not fit_grace_s + fit_bad_s (2.5 s)";
}

TEST(CoordinatorVerify, AmbiguousCorrectionIsNotAppliedAndANonHopelessPoseIsPublished)
{
  // featureless corridor: the "best" pose 2 m along the axis fits only marginally better than other candidates far from it
  VerifySim s;
  for (int i = 0; i < 40; ++i) {s.scanPose(0.012, pose(1, 0, 0, 0));}
  s.c.takeActions();
  s.out.ran = true; s.out.loc_cost = 0.06; s.out.loc_inlier = 0.85;
  s.out.best_cost = 0.03; s.out.best_inlier = 0.95; s.out.best_pose = pose(3.0, 0.0, 0.0, 0.0);
  s.out.far_cost = 0.035;   // ratio 1.17 < 1.3
  EXPECT_TRUE(s.scanPose(0.05, pose(1, 0, 0, 0))) << "cannot tell: the localizer pose is published, no jump";
  for (const auto & a : s.c.takeActions()) {EXPECT_NE(a.type, CoordAction::InitialPose);}
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
  EXPECT_EQ(s.c.verifyAmbiguous(), 1);
  EXPECT_EQ(s.c.verifyRejected(), 0);
  // ambiguous AND hopeless own fit: withheld, never corrected, lost after the patience
  s.out.loc_inlier = 0.3; s.out.loc_cost = 0.3;
  int n = 0;
  while (s.c.state() == CoordState::Tracking && n < 40) {
    EXPECT_FALSE(s.scanPose(0.2, pose(1, 0, 0, 0)));
    ++n;
  }
  bool init_from_verify = false;
  for (const auto & a : s.c.takeActions()) {
    if (a.type == CoordAction::InitialPose && a.text.find("map verification correction") != std::string::npos) {init_from_verify = true;}
  }
  EXPECT_FALSE(init_from_verify);
  EXPECT_NE(s.c.state(), CoordState::Tracking) << "falls through to the lost search";
}

TEST(CoordinatorVerify, DistinctiveCorrectionStillHappens)
{
  VerifySim s;
  for (int i = 0; i < 40; ++i) {s.scanPose(0.012, pose(1, 0, 0, 0));}
  s.out.ran = true; s.out.loc_cost = 0.12; s.out.loc_inlier = 0.85;
  s.out.best_cost = 0.03; s.out.best_inlier = 0.96; s.out.best_pose = pose(3.0, 0.0, 0.0, 0.0);
  s.out.far_cost = 0.09;   // ratio 3
  EXPECT_FALSE(s.scanPose(0.05, pose(1.1, 0, 0, 0)));
  EXPECT_EQ(s.c.state(), CoordState::Settling);
}
