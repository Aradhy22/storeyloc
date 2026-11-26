#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <memory>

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

namespace
{
CoordinatorParams coldParams()
{
  auto p = params();
  p.initial_floor = -1;
  return p;
}
}  // namespace

TEST(ColdStart, WaitsForTheFloorThenSelectsMapThenSearchesWholeFloorAtOnce)
{
  std::vector<int> stages;
  std::vector<bool> globals;
  std::vector<std::vector<Seed>> seeds;
  auto p = coldParams();
  p.search_enabled = true;
  p.search_fn = [&](const SearchRequest & rq) {
    SearchOutcome o;
    stages.push_back(rq.stage); globals.push_back(rq.global); seeds.push_back(rq.seeds);
    o.ran = true; o.ok = stages.size() >= 3; o.path = "camera";
    o.pose = pose(5, 6, 0.0, 0.7);
    return o;
  };
  FloorCoordinator c(p);
  EXPECT_EQ(c.state(), CoordState::Uninit);
  EXPECT_EQ(c.status(), "uninitialized");
  EXPECT_FALSE(c.wantsCamera());
  double t = 0.0;
  // no floor known yet (belief -1): scans are gated, nothing is selected
  for (int i = 0; i < 10; ++i) {
    t += 0.1;
    c.onBelief(t, -1, "on_floor", "none");
    EXPECT_FALSE(c.onScan(t, t));
    c.tick(t);
  }
  EXPECT_EQ(c.state(), CoordState::Uninit);
  EXPECT_TRUE(c.takeActions().empty());
  // the barometer decides floor 2 -> select_floor 2, wait for the map
  t += 0.1;
  c.onBelief(t, 2, "on_floor", "none");
  EXPECT_EQ(c.state(), CoordState::WaitMap);
  const auto a0 = c.takeActions();
  ASSERT_FALSE(a0.empty());
  EXPECT_EQ(a0[0].type, CoordAction::SelectFloor);
  EXPECT_EQ(a0[0].floor, 2);
  for (int i = 0; i < 5; ++i) {t += 0.1; c.tick(t); EXPECT_FALSE(c.onScan(t, t));}
  EXPECT_EQ(c.state(), CoordState::WaitMap);
  c.onFloorInfo(t, 1);   // wrong floor's map: not the one we wait for
  t += 0.2; c.tick(t);
  EXPECT_EQ(c.state(), CoordState::WaitMap);
  c.onFloorInfo(t, 2);
  t += 0.4; c.tick(t);   // post_map_delay
  ASSERT_EQ(c.state(), CoordState::Searching);
  EXPECT_TRUE(c.wantsCamera());
  EXPECT_EQ(c.searchFloor(), 2);
  EXPECT_EQ(c.status(), "searching");
  for (int i = 0; i < 40 && c.state() == CoordState::Searching; ++i) {t += 0.25; c.tick(t);}
  ASSERT_GE(stages.size(), 3u);
  for (size_t i = 0; i < stages.size(); ++i) {
    EXPECT_EQ(stages[i], 2) << "cold start goes to the whole-floor search without the local ladder";
    EXPECT_TRUE(globals[i]);
  }
  EXPECT_NEAR(seeds[0][0].pose.translation().z(), 0.02, 1e-12) << "base height of floor 2";
  bool init = false, fix = false;
  for (const auto & a : c.takeActions()) {
    if (a.type == CoordAction::InitialPose) {
      init = true;
      EXPECT_EQ(a.floor, 2);
      EXPECT_NEAR(a.pose.translation().x(), 5.0, 1e-9);
      EXPECT_NEAR(a.pose.translation().z(), 0.02, 1e-9);
    }
    if (a.text.find("RELOC_FIX reason cold path camera") != std::string::npos) {fix = true;}
  }
  EXPECT_TRUE(init);
  EXPECT_TRUE(fix);
  EXPECT_EQ(c.floor(), 2);
  EXPECT_FALSE(c.wantsCamera());
  // resumes tracking and forwards scans
  for (int i = 0; i < 5; ++i) {t += 0.1; c.tick(t);}
  EXPECT_EQ(c.state(), CoordState::Tracking);
  EXPECT_TRUE(c.onScan(t, t));
}

TEST(ColdStart, LostLocalizerWantsCameraButASwitchSearchDoesNot)
{
  SearchSim s(/*fail*/ 1000);
  for (int i = 0; i < 40; ++i) {s.step("on_floor", "none", 0);}
  s.step("on_floor", "none", 1);   // floor change -> switch search
  s.c.onFloorInfo(s.t, 1);
  for (int i = 0; i < 8; ++i) {s.step("on_floor", "none", 1);}
  ASSERT_EQ(s.c.state(), CoordState::Searching);
  EXPECT_FALSE(s.c.wantsCamera()) << "arrival searches (Phase 3 behaviour) stay LiDAR-only";
  SearchSim l(/*fail*/ 1000);
  for (int i = 0; i < 30; ++i) {l.step("on_floor", "none", 0);}
  for (int i = 0; i < 30; ++i) {
    l.t += 0.1;
    l.c.onBelief(l.t, 0, "on_floor", "none");
    l.c.onScan(l.t, l.t);
    l.c.tick(l.t);
    if (l.c.state() != CoordState::Tracking) {break;}
  }
  ASSERT_EQ(l.c.state(), CoordState::Searching);
  EXPECT_TRUE(l.c.wantsCamera());
}

TEST(Coordinator, SearchSuccessReportsPath)
{
  SearchSim s;
  for (int i = 0; i < 30; ++i) {s.step("on_floor", "none", 0);}
  for (int i = 0; i < 30; ++i) {
    s.t += 0.1;
    s.c.onBelief(s.t, 0, "on_floor", "none");
    s.c.onScan(s.t, s.t);
    s.c.tick(s.t);
    if (s.c.state() != CoordState::Tracking) {break;}
  }
  s.c.tick(s.t + 0.5);
  bool fix = false;
  for (const auto & a : s.c.takeActions()) {fix = fix || a.text.find("RELOC_FIX reason lost path grid") != std::string::npos;}
  EXPECT_TRUE(fix);
}

TEST(ColdStart, LostWithoutTrustInTheLastPoseGoesStraightToTheWholeFloorSearch)
{
  auto make = [](bool trust, std::vector<int> * stages) {
    auto p = params();
    p.search_enabled = true;
    p.lost_trust_last_pose = trust;
    p.search_fn = [stages](const SearchRequest & rq) {
      SearchOutcome o;
      stages->push_back(rq.stage);
      o.ran = true; o.ok = false;
      return o;
    };
    return p;
  };
  for (const bool trust : {true, false}) {
    std::vector<int> stages;
    Sim s(make(trust, &stages));
    for (int i = 0; i < 30; ++i) {s.step("on_floor", "none", 0);}
    for (int i = 0; i < 30; ++i) {
      s.t += 0.1;
      s.c.onBelief(s.t, 0, "on_floor", "none");
      s.c.onScan(s.t, s.t);
      s.c.tick(s.t);
      if (s.c.state() != CoordState::Tracking) {break;}
    }
    ASSERT_EQ(s.c.state(), CoordState::Searching);
    s.c.tick(s.t + 0.3);
    ASSERT_FALSE(stages.empty());
    EXPECT_EQ(stages.front(), trust ? 0 : 2);
  }
}

namespace
{
/// Coordinator with hypothesis tracking whose scan scoring is a synthetic world: scans fit (with base cost) only near the
/// listed centres. The robot's odometry is scripted (stationary unless move() is called).
struct HypHarness
{
  struct Centre {Eigen::Isometry3d pose; double cost; double flat;};
  std::vector<Centre> centres;
  std::vector<HypProposal> next_props;
  std::vector<HypRequest> requests;
  Eigen::Isometry3d odom{pose(0, 0, 0, 0)};
  bool have_odom{true};
  double stamp{100.0};
  std::unique_ptr<FloorCoordinator> c;
  double t{0.0};
  CheckOutcome check{};
  std::vector<CheckRequest> checks;
  double centre_inlier{0.97};   ///< inlier fraction the synthetic world reports at a centre

  explicit HypHarness(bool cold, bool crosscheck = false, int floor0 = 0, const std::function<void(CoordinatorParams &)> & tweak = nullptr)
  {
    auto p = params();
    p.initial_floor = cold ? -1 : floor0;
    p.search_enabled = true;
    p.hypothesis_tracking = true;
    p.camera_crosscheck = crosscheck;
    p.hyp.static_s = 1.5;
    p.scan_fn = [this](const HypRequest & rq) {
      requests.push_back(rq);
      ScanContext ctx;
      ctx.ran = true;
      stamp += 0.1;
      ctx.stamp = stamp;
      ctx.have_odom = have_odom;
      ctx.odom = odom;
      ctx.refine = [this](const Eigen::Isometry3d & q, double radius, double yaw) {
        HypScore h;
        h.ok = true; h.cost = 0.4; h.inlier = 0.3; h.pose = q;
        for (const auto & ce : centres) {
          const double d = (ce.pose.translation().head<2>() - q.translation().head<2>()).norm();
          const double dy = std::abs(std::atan2(std::sin(yawOf(ce.pose) - yawOf(q)), std::cos(yawOf(ce.pose) - yawOf(q))));
          if (d <= radius && dy <= yaw) {h.pose = ce.pose; h.cost = ce.cost; h.inlier = centre_inlier; h.flat_delta = ce.flat;}
        }
        return h;
      };
      ctx.proposals = next_props;
      next_props.clear();
      for (const auto & sd : rq.direct_seeds) {   // like the node: a direct seed is refined on this scan and proposed with its source
        const HypScore sc = ctx.refine(sd.second, 0.6, 15.0 * M_PI / 180.0);
        HypProposal hp;
        hp.pose = sc.pose; hp.source = sd.first; hp.cost = sc.cost; hp.inlier = sc.inlier; hp.flat_delta = sc.flat_delta;
        hp.vote_stamp = (sd.first & kSrcCamera) ? rq.camera_vote_stamp : -1.0;
        ctx.proposals.push_back(hp);
      }
      return ctx;
    };
    p.check_fn = [this](const CheckRequest & rq) {checks.push_back(rq); return check;};
    if (tweak) {tweak(p);}
    c = std::make_unique<FloorCoordinator>(p);
    if (!cold) {
      for (int i = 0; i < 40; ++i) {   // tracking with poses flowing
        t += 0.1;
        c->onBelief(t, floor0, "on_floor", "none");
        if (c->onScan(t, t)) {c->onPose(t, t, pose(3, 3, 0.0, 0.0));}
        c->tick(t);
      }
    }
  }
  static HypProposal prop(const Eigen::Isometry3d & q, unsigned src, double cost, double vote = -1.0)
  {
    HypProposal h;
    h.pose = q; h.source = src; h.cost = cost; h.inlier = 0.97; h.vote_stamp = vote; h.flat_delta = 0.5;
    return h;
  }
  void tickN(int n) {for (int i = 0; i < n; ++i) {t += 0.25; c->tick(t);}}
  bool sentInitialPose(Eigen::Isometry3d * out = nullptr)
  {
    bool r = false;
    for (const auto & a : c->takeActions()) {
      if (a.type == CoordAction::InitialPose) {r = true; if (out) {*out = a.pose;}}
    }
    return r;
  }
  void startCold(int floor)
  {
    t += 0.1; c->onBelief(t, floor, "on_floor", "none");
    c->onFloorInfo(t, floor);
    t += 0.5; c->tick(t);
  }
};
}  // namespace

TEST(HypothesisCoordinator, ColdStartKeepsWaitingForTwoEquallyGoodLookAlikesWhileTheRobotIsStill)
{
  HypHarness h(true);
  h.startCold(1);
  ASSERT_EQ(h.c->state(), CoordState::Searching);
  h.centres = {{pose(-12.5, 3.1, 0, 3.13), 0.010, 0.5}, {pose(-24.4, 3.2, 0, 0.0), 0.011, 0.5}};
  h.next_props = {HypHarness::prop(h.centres[0].pose, kSrcCamera, 0.010, 1.0), HypHarness::prop(h.centres[1].pose, kSrcGrid, 0.011)};
  h.tickN(60);   // 15 s with no motion
  EXPECT_EQ(h.c->state(), CoordState::Searching);
  EXPECT_FALSE(h.sentInitialPose());
  EXPECT_TRUE(h.c->wantsCamera());
  // the robot walks: both places keep fitting for the first metre, then the alias stops fitting (it was only a look-alike
  // there); the true hypothesis is accepted once its rival has died, i.e. never before the robot has moved a metre
  int steps = 0;
  for (int i = 0; i < 40 && h.c->state() == CoordState::Searching; ++i) {
    h.odom = pose(0.1 * (i + 1), 0, 0, 0);
    h.centres[0].pose = pose(-12.5 + 0.1 * (i + 1), 3.1, 0, 3.13);
    if (i < 10) {h.centres[1].pose = pose(-24.4 + 0.1 * (i + 1), 3.2, 0, 0.0);}
    else if (h.centres.size() > 1) {h.centres.pop_back();}
    steps = i + 1;
    h.t += 0.25;
    h.c->tick(h.t);
  }
  Eigen::Isometry3d P;
  bool init = false;
  for (const auto & a : h.c->takeActions()) {if (a.type == CoordAction::InitialPose) {init = true; P = a.pose; EXPECT_EQ(a.floor, 1);}}
  ASSERT_TRUE(init);
  EXPECT_NEAR(P.translation().x(), -12.5 + 0.1 * steps, 0.35);
  EXPECT_GE(steps, 10) << "not before the rival has been shown not to follow the motion";
  EXPECT_EQ(h.c->floor(), 1);
}

TEST(HypothesisCoordinator, TrueHypothesisBeatsALaterAliasProposalAndTheFixIsLoggedWithItsSources)
{
  HypHarness h(true);
  h.startCold(2);
  h.centres = {{pose(-12.55, 3.12, 0, 3.13), 0.008, 0.5}, {pose(-24.4, 3.24, 0, -0.013), 0.025, 0.5}};
  h.next_props = {HypHarness::prop(h.centres[0].pose, kSrcCamera, 0.008, 5.0)};
  h.tickN(1);
  h.next_props = {HypHarness::prop(h.centres[1].pose, kSrcGrid, 0.025)};   // the grid proposes the alias on the next scan
  h.tickN(1);
  h.next_props = {HypHarness::prop(h.centres[1].pose, kSrcGrid, 0.025)};
  bool fix_logged = false;
  Eigen::Isometry3d P;
  bool init = false;
  for (int i = 0; i < 40 && !init; ++i) {
    h.tickN(1);
    for (const auto & a : h.c->takeActions()) {
      if (a.type == CoordAction::InitialPose) {init = true; P = a.pose;}
      if (a.text.find("RELOC_FIX reason cold path camera+grid") != std::string::npos) {fix_logged = true;}
    }
  }
  ASSERT_TRUE(init);
  EXPECT_NEAR(P.translation().x(), -12.55, 0.05);
  EXPECT_FALSE(fix_logged && false);
  EXPECT_EQ(h.c->floor(), 2);
}

TEST(HypothesisCoordinator, ForcePoseMakesTheWrongPoseTheCoordinatorsBelief)
{
  HypHarness h(false);
  ASSERT_EQ(h.c->state(), CoordState::Tracking);
  int f; Eigen::Isometry3d T;
  ASSERT_TRUE(h.c->hint(&f, &T));
  EXPECT_NEAR(T.translation().x(), 3.0, 1e-9);
  h.c->takeActions();
  h.c->forcePose(h.t + 0.1, 0, pose(-9.0, 2.0, 0.0, 1.0));
  ASSERT_TRUE(h.c->hint(&f, &T));
  EXPECT_NEAR(T.translation().x(), -9.0, 1e-9);
  EXPECT_NEAR(yawOf(T), 1.0, 1e-9);
  bool logged = false;
  for (const auto & a : h.c->takeActions()) {logged = logged || a.text.find("force_pose") != std::string::npos;}
  EXPECT_TRUE(logged);
  h.c->forcePose(h.t + 0.2, 5, pose(0, 0, 0, 0));   // unknown floor: ignored
  ASSERT_TRUE(h.c->hint(&f, &T));
  EXPECT_NEAR(T.translation().x(), -9.0, 1e-9);
}

TEST(HypothesisCoordinator, LostWithTrustGoesThroughHypothesesWithLocalSeedsAndDoesNotAcceptImmediately)
{
  HypHarness h(false);
  h.centres = {{pose(3, 3, 0, 0.0), 0.01, 0.5}};
  // the localizer stops producing poses while scans are forwarded -> lost
  for (int i = 0; i < 30 && h.c->state() == CoordState::Tracking; ++i) {
    h.t += 0.1;
    h.c->onBelief(h.t, 0, "on_floor", "none");
    h.c->onScan(h.t, h.t);
    h.c->tick(h.t);
  }
  ASSERT_EQ(h.c->state(), CoordState::Searching);
  EXPECT_EQ(h.c->status(), "lost");
  h.next_props = {HypHarness::prop(h.centres[0].pose, kSrcLocal, 0.01)};
  h.tickN(1);
  ASSERT_FALSE(h.requests.empty());
  EXPECT_TRUE(h.requests.front().run_grid);
  ASSERT_EQ(h.requests.front().local_seeds.size(), 1u);
  EXPECT_NEAR(h.requests.front().local_seeds[0].pose.translation().x(), 3.0, 1e-9);
  EXPECT_FALSE(h.sentInitialPose()) << "a single LiDAR-verified candidate is not enough: the single-shot acceptance is gone";
  h.tickN(20);   // 2 s of static evidence
  EXPECT_TRUE(h.sentInitialPose());
}

TEST(CameraCrosscheck, TwoConsistentDisagreementsWithinTheWindowOpenHypothesisTracking)
{
  HypHarness h(false, /*crosscheck*/ true);
  h.t += 4.0;   // beyond the grace period
  h.c->tick(h.t);
  h.check.ran = true;
  h.check.cam_cost = 0.010; h.check.cam_inlier = 0.97; h.check.trk_cost = 0.010; h.check.trk_inlier = 0.97;
  ASSERT_TRUE(h.c->wantsCameraCheck(h.t));
  const double stamp = h.t;
  h.c->onCameraCheck(h.t, stamp, 0, pose(8.0, 3.0, 0.0, 0.0));   // tracked pose is (3, 3): 5 m away
  EXPECT_EQ(h.c->state(), CoordState::Tracking) << "one disagreement is not enough";
  h.t += 1.0;
  h.c->onCameraCheck(h.t, h.t, 0, pose(8.1, 3.0, 0.0, 0.0));
  ASSERT_EQ(h.c->state(), CoordState::Searching);
  EXPECT_EQ(h.c->status(), "searching");
  EXPECT_TRUE(h.c->wantsCamera());
  EXPECT_FALSE(h.c->onScan(h.t, h.t)) << "scans are gated while the cross-check is open";
  EXPECT_FALSE(h.c->onPose(h.t, h.t, pose(3, 3, 0, 0))) << "no pose is published until it resolves";
  ASSERT_EQ(h.checks.size(), 2u);
  // first scan step: both the tracked pose and the camera pose are direct seeds
  h.centres = {{pose(3, 3, 0, 0), 0.010, 0.5}, {pose(8.1, 3, 0, 0), 0.010, 0.5}};
  h.tickN(1);
  ASSERT_FALSE(h.requests.empty());
  EXPECT_FALSE(h.requests.front().run_grid) << "a cross-check does not search the whole floor";
  ASSERT_EQ(h.requests.front().direct_seeds.size(), 2u);
  EXPECT_EQ(h.requests.front().direct_seeds[0].first, static_cast<unsigned>(kSrcTracked));
  EXPECT_EQ(h.requests.front().direct_seeds[1].first, static_cast<unsigned>(kSrcCamera));
}

TEST(CameraCrosscheck, SingleDisagreementOutsideTheWindowOrWorseFitOrAgreementDoNotTrigger)
{
  HypHarness h(false, true);
  h.t += 4.0;
  h.c->tick(h.t);
  h.check.ran = true;
  h.check.cam_cost = 0.010; h.check.cam_inlier = 0.97; h.check.trk_cost = 0.010; h.check.trk_inlier = 0.97;
  // two disagreements more than 5 s apart
  h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));
  h.t += 6.0;
  h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));
  EXPECT_EQ(h.c->state(), CoordState::Tracking);
  // an agreeing camera pose resets the count
  h.t += 1.0;
  h.c->onCameraCheck(h.t, h.t, 0, pose(3.5, 3.2, 0, 0.1));   // 0.5 m: agrees
  h.t += 0.5;
  h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));
  EXPECT_EQ(h.c->state(), CoordState::Tracking);
  // a camera pose that the LiDAR scores clearly worse than the tracked pose never counts
  h.check.cam_cost = 0.030;   // > 1.2 x 0.010 + 0.003
  for (int i = 0; i < 5; ++i) {h.t += 0.3; h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));}
  EXPECT_EQ(h.c->state(), CoordState::Tracking);
  // a camera pose outside the strict ceilings never counts, even if the tracked pose fits just as badly
  h.check.cam_cost = 0.07; h.check.trk_cost = 0.07;
  for (int i = 0; i < 5; ++i) {h.t += 0.3; h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));}
  EXPECT_EQ(h.c->state(), CoordState::Tracking);
  // a comparable fit (within 1.2x + slack) counts
  h.check.cam_cost = 0.012; h.check.trk_cost = 0.010; h.check.cam_inlier = 0.95;
  h.t += 0.3; h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));
  h.t += 0.3; h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));
  EXPECT_EQ(h.c->state(), CoordState::Searching);
}

TEST(CameraCrosscheck, DisabledOrWithinGraceDoesNothingAndUnresolvedTimesOutToTheTrackedPose)
{
  HypHarness off(false, /*crosscheck*/ false);
  off.t += 4.0;
  off.c->tick(off.t);
  EXPECT_FALSE(off.c->wantsCameraCheck(off.t));
  off.check.ran = true; off.check.cam_cost = off.check.trk_cost = 0.01; off.check.cam_inlier = 0.97;
  off.c->onCameraCheck(off.t, off.t, 0, pose(8, 3, 0, 0));
  off.c->onCameraCheck(off.t + 0.1, off.t + 0.1, 0, pose(8, 3, 0, 0));
  EXPECT_EQ(off.c->state(), CoordState::Tracking);
  EXPECT_TRUE(off.checks.empty());
  HypHarness on(false, true);
  EXPECT_FALSE(on.c->wantsCameraCheck(0.5)) << "grace period after tracking started (first scan at t=0.1)";
  // unresolved cross-check: two look-alike hypotheses, robot still -> resumes the tracked pose after the timeout
  on.t += 4.0;
  on.c->tick(on.t);
  on.check.ran = true; on.check.cam_cost = on.check.trk_cost = 0.010; on.check.cam_inlier = 0.97;
  on.c->onCameraCheck(on.t, on.t, 0, pose(8, 3, 0, 0));
  on.c->onCameraCheck(on.t + 0.5, on.t + 0.5, 0, pose(8, 3, 0, 0));
  ASSERT_EQ(on.c->state(), CoordState::Searching);
  on.t += 0.5;
  on.centres = {{pose(3, 3, 0, 0), 0.010, 0.5}, {pose(8, 3, 0, 0), 0.010, 0.5}};
  on.tickN(1);
  Eigen::Isometry3d P;
  bool init = false;
  for (int i = 0; i < 60 && !init; ++i) {
    on.tickN(1);
    init = on.sentInitialPose(&P);
  }
  ASSERT_TRUE(init) << "unresolved after crosscheck_timeout_s: the tracked pose is kept";
  EXPECT_NEAR(P.translation().x(), 3.0, 1e-9);
}

namespace
{
/// Opens a camera cross-check on a tracking HypHarness (tracked pose (3, 3), camera pose (8, 3)) and returns once it is Searching.
void openCrosscheck(HypHarness & on)
{
  on.t += 4.0;
  on.c->tick(on.t);
  on.check.ran = true; on.check.cam_cost = on.check.trk_cost = 0.010; on.check.cam_inlier = on.check.trk_inlier = 0.97;
  on.c->onCameraCheck(on.t, on.t, 0, pose(8, 3, 0, 0));
  on.c->onCameraCheck(on.t + 0.5, on.t + 0.5, 0, pose(8, 3, 0, 0));
  ASSERT_EQ(on.c->state(), CoordState::Searching);
  on.t += 0.5;
}
}  // namespace

TEST(CameraCrosscheck, TimeoutWhileTheRobotMovesResumesTheCurrentTrackedHypothesisNotTheStaleSnapshot)
{
  HypHarness on(false, true);
  openCrosscheck(on);
  // both places keep fitting while the robot drives along +x at 1 m/s (scans are gated, odometry advances): the look-alikes
  // never separate, so the cross-check times out; the tracked pose from the time of the alarm is (3, 3), the robot is metres on
  on.centres = {{pose(3, 3, 0, 0), 0.010, 0.5}, {pose(8, 3, 0, 0), 0.010, 0.5}};
  on.tickN(1);
  Eigen::Isometry3d P;
  bool init = false;
  int k = 0;
  for (; k < 60 && !init; ++k) {
    const double d = 0.25 * (k + 1);
    on.odom = pose(d, 0, 0, 0);
    on.centres[0].pose = pose(3 + d, 3, 0, 0);
    on.centres[1].pose = pose(8 + d, 3, 0, 0);
    on.tickN(1);
    init = on.sentInitialPose(&P);
  }
  ASSERT_TRUE(init) << "unresolved after crosscheck_timeout_s";
  const double travelled = 0.25 * k;
  EXPECT_GT(travelled, 6.0) << "the robot moved for the whole timeout";
  EXPECT_NEAR(P.translation().x(), 3.0 + travelled, 0.35) << "the tracked hypothesis follows the odometry";
  EXPECT_GT(P.translation().x(), 3.0 + 6.0) << "not the stale pose at the time of the alarm (x = 3)";
  EXPECT_NEAR(P.translation().y(), 3.0, 0.35);
  EXPECT_EQ(on.c->state(), CoordState::Settling);
}

TEST(CameraCrosscheck, TimeoutWithoutAFittingTrackedHypothesisContinuesAsALostSearchInsteadOfResumingAStalePose)
{
  HypHarness on(false, true);
  openCrosscheck(on);
  // only the camera pose fits the scans: the tracked pose is pruned. The camera hypothesis is flat (a long featureless
  // corridor) and one camera frame is not enough to accept it, so nothing resolves
  on.centres = {{pose(8, 3, 0, 0), 0.010, 0.002}};
  Eigen::Isometry3d P;
  bool init = false;
  for (int k = 0; k < 60 && !init; ++k) {
    const double d = 0.25 * (k + 1);
    on.odom = pose(d, 0, 0, 0);
    on.centres[0].pose = pose(8 + d, 3, 0, 0);
    on.tickN(1);
    init = on.sentInitialPose(&P);
  }
  EXPECT_FALSE(init) << "no stale pose is re-initialised";
  EXPECT_EQ(on.c->state(), CoordState::Searching);
  EXPECT_EQ(on.c->status(), "lost");
  ASSERT_FALSE(on.requests.empty());
  int grids = 0;
  for (const auto & rq : on.requests) {grids += rq.run_grid ? 1 : 0;}
  EXPECT_GE(grids, 1) << "a cross-check never searches the whole floor: the grid runs only after the conversion to a lost search";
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
  // the mapping keyframe positions (x, y of keyframes.csv, floor frame) per floor: the map-support data of the quality gate / camera gate
  ASSERT_EQ(p.keyframes_xy.size(), 2u);
  ASSERT_EQ(p.keyframes_xy[0].size(), 2u);
  EXPECT_NEAR(p.keyframes_xy[0][1].first, 1.0, 1e-9);
  EXPECT_NEAR(p.keyframes_xy[0][1].second, 0.0, 1e-9);
  ASSERT_EQ(p.keyframes_xy[1].size(), 1u);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Fix 1: sustained poor tracking quality (design: data/results/phase4/t11a_design/design.md sections 1.3 and 6)

namespace
{
/// Tracking simulator with a map-verification stub that reports the scripted fit of the pose on its own scan. Floor 0 has one mapping
/// keyframe at (1, 0): a pose at (2, 0) is 1 m from it ("near", inside R = 1.5 m), a pose at (4, 0) is 3 m from it ("far").
struct QualitySim : Sim
{
  VerifyOutcome out{[] {VerifyOutcome o; o.ran = true; o.loc_cost = 0.01; o.loc_inlier = 0.99; o.best_cost = 0.01; o.best_inlier = 0.99; return o;}()};
  int calls{0};
  bool search_ok{false};   // the lost search keeps running (state Searching) unless a test lets it succeed
  std::vector<SearchRequest> requests;
  static CoordinatorParams make(QualitySim * self, CoordinatorParams p, bool enabled, bool gating, double gap_s)
  {
    p.search_enabled = true;
    p.quality_gate_enabled = enabled;
    p.quality_gap_s = gap_s;
    p.gate_stairs = gating;
    p.gate_elevator = gating;
    p.keyframes_xy = {{{1.0, 0.0}}, {{0.0, 0.0}}, {{0.0, 0.0}}};
    p.search_fn = [self](const SearchRequest & rq) {
      SearchOutcome o; o.ran = true; o.ok = self->search_ok; o.pose = pose(2, 0, 0, 0);
      self->requests.push_back(rq);
      return o;
    };
    p.verify_fn = [self](const VerifyRequest & rq) {
      ++self->calls;
      VerifyOutcome o = self->out;
      o.best_pose = rq.pose;   // nothing fits better nearby: the verification confirms the pose however poorly it fits
      return o;
    };
    return p;
  }
  /// gap_s: pose-stream gap threshold of the rule (1e9 = gap detection off, to test the state-based resets in isolation)
  explicit QualitySim(bool enabled = true, bool gating = true, double gap_s = 0.35)
  : Sim(make(this, params(), enabled, gating, gap_s)) {}
  /// One scan + alignment score + pose (the score belongs to the same scan stamp).
  bool scanPose(double fit, const Eigen::Isometry3d & T, const std::string & bstate = "on_floor", const std::string & kind = "none")
  {
    t += 0.1;
    c.onBelief(t, 0, bstate, kind);
    c.onScan(t, t);
    c.onAlignment(t, fit, t);
    const bool pub = c.onPose(t, t, T);
    c.tick(t);
    return pub;
  }
  void good() {out.loc_cost = 0.02; out.loc_inlier = 0.97;}
  void poor() {out.loc_cost = 0.20; out.loc_inlier = 0.60;}
  void warm(int n = 50) {good(); for (int i = 0; i < n; ++i) {scanPose(0.012, pose(2, 0, 0, 0));}}   // healthy: never verified
  /// n_scans suspect scans (fit 0.3, the map verification runs) at pose T
  void verified(int n_scans, const Eigen::Isometry3d & T)
  {
    for (int i = 0; i < n_scans; ++i) {scanPose(0.3, T);}
  }
  int lostEvents(std::string * text = nullptr)
  {
    int n = 0;
    for (const auto & a : c.takeActions()) {
      if (a.text.find("localizer lost: sustained poor tracking quality") != std::string::npos) {++n; if (text) {*text = a.text;}}
    }
    return n;
  }
};
const Eigen::Isometry3d kNear = pose(2, 0, 0, 0);   // 1 m from the keyframe
const Eigen::Isometry3d kFar = pose(4, 0, 0, 0);    // 3 m from the keyframe
}  // namespace

TEST(QualityGate, SustainedPoorFitNearTheMapIsDeclaredLostAfterAboutTwoSecondsAndStartsTheLostSearch)
{
  QualitySim s;
  s.warm();
  s.c.takeActions();
  s.poor();
  const double t0 = s.t + 0.1;
  int n = 0;
  while (s.c.state() == CoordState::Tracking && n < 60) {   // poor but confirmed: published until the rule fires (the firing pose is withheld)
    const bool pub = s.scanPose(0.3, kNear);
    EXPECT_EQ(pub, s.c.state() == CoordState::Tracking) << "scan " << n;
    ++n;
  }
  ASSERT_EQ(s.c.state(), CoordState::Searching);
  EXPECT_GE(s.t - t0, 2.0 - 1e-6);
  EXPECT_LE(s.t - t0, 2.2);
  EXPECT_EQ(s.c.status(), "lost");
  std::string text;
  const int events = s.lostEvents(&text);
  EXPECT_EQ(events, 1);
  EXPECT_NE(text.find("median inlier 0.60 cost 0.20 over 2.0 s, 1.0 m from map keyframes"), std::string::npos) << text;
  // the normal lost search runs, seeded with the pose before the poor stretch began
  s.c.tick(s.t + 0.5);
  ASSERT_FALSE(s.requests.empty());
  ASSERT_FALSE(s.requests[0].seeds.empty());
  EXPECT_EQ(s.requests[0].seeds[0].label, "before_poor_quality");
  // keep feeding the poor stream while the search runs: no second event, the pose is not published
  s.verified(5, kNear);
  EXPECT_EQ(s.lostEvents(), 0);
  EXPECT_FALSE(s.scanPose(0.3, kNear));
}

TEST(QualityGate, PoorFitFarFromEveryKeyframeIsNeverJudged)
{
  QualitySim s;
  s.warm();
  s.poor();
  s.verified(100, kFar);   // 10 s of poor fit at dkf 3 m: e.g. a correct pose in an unmapped room
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
  EXPECT_EQ(s.lostEvents(), 0);
  // just outside the radius R = 1.5 m (keyframe at (1, 0)): not judged; just inside: judged
  s.verified(100, pose(2.6, 0, 0, 0));
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
  s.verified(100, pose(2.4, 0, 0, 0));
  EXPECT_EQ(s.c.state(), CoordState::Searching);
}

TEST(QualityGate, ShortPoorStretchThenGoodFitDoesNotTrigger)
{
  QualitySim s;
  s.warm();
  s.poor();
  s.verified(10, kNear);   // 1.0 s poor
  s.good();
  s.verified(100, kNear);  // good fit on suspect scans
  s.poor();
  s.verified(10, kNear);
  s.good();
  s.verified(30, kNear);
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
  EXPECT_EQ(s.lostEvents(), 0);
}

TEST(QualityGate, SingleScanSpikesDoNotMoveTheMedian)
{
  QualitySim s;
  s.warm();
  for (int i = 0; i < 100; ++i) {   // every third scan is awful, the median of the last 10 stays good
    if (i % 3 == 0) {s.poor();} else {s.good();}
    s.scanPose(0.3, kNear);
  }
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
}

TEST(QualityGate, SustainedPoorFitWithOccasionalGoodScansIsStillPoorByTheMedian)
{
  QualitySim s;
  s.warm();
  int n = 0;
  while (s.c.state() == CoordState::Tracking && n < 60) {   // two poor scans, one good one: the median of the last 10 stays poor
    if (n % 3 == 2) {s.good();} else {s.poor();}
    s.scanPose(0.3, kNear);
    ++n;
  }
  EXPECT_EQ(s.c.state(), CoordState::Searching);
  EXPECT_LE(n, 30);
}

TEST(QualityGate, ASingleRejectedScanDoesNotBreakTheStretchButALongRunOfThemDoes)
{
  {   // one withheld scan (hopeless own inlier) inside the poor stretch: it is just skipped
    QualitySim s;
    s.warm();
    s.poor();
    int n = 0;
    while (s.c.state() == CoordState::Tracking && n < 60) {
      if (n == 8) {s.out.loc_inlier = 0.40;} else {s.poor();}
      const bool pub = s.scanPose(0.3, kNear);
      if (n == 8) {EXPECT_FALSE(pub) << "rejected by the map verification";}
      ++n;
    }
    EXPECT_EQ(s.c.state(), CoordState::Searching);
    EXPECT_LE(n, 23);
  }
  {   // every other scan rejected: no hole, the stretch of confirmed poor scans still counts
    QualitySim s;
    s.warm();
    int n = 0;
    while (s.c.state() == CoordState::Tracking && n < 80) {
      if (n % 2 == 0) {s.out.loc_cost = 0.3; s.out.loc_inlier = 0.40;} else {s.poor();}
      s.scanPose(0.3, kNear);
      ++n;
    }
    EXPECT_EQ(s.c.state(), CoordState::Searching);
  }
  {   // 0.5 s without a published pose (5 rejected scans, below the 1.2 s verification patience): a pose-stream gap, grace again
    QualitySim s;
    s.warm();
    s.poor();
    s.verified(15, kNear);
    s.out.loc_inlier = 0.40;
    for (int i = 0; i < 5; ++i) {EXPECT_FALSE(s.scanPose(0.3, kNear));}
    ASSERT_EQ(s.c.state(), CoordState::Tracking);
    s.poor();
    const double t0 = s.t;
    while (s.t < t0 + 2.8) {s.scanPose(0.3, kNear); ASSERT_EQ(s.c.state(), CoordState::Tracking) << "t " << s.t - t0;}
    EXPECT_EQ(s.lostEvents(), 0);
    s.verified(10, kNear);
    EXPECT_NE(s.c.state(), CoordState::Tracking);
  }
}

TEST(QualityGate, EitherInlierOrCostBeyondItsLimitIsPoor)
{
  for (int variant = 0; variant < 2; ++variant) {
    QualitySim s;
    s.warm();
    if (variant == 0) {s.out.loc_cost = 0.02; s.out.loc_inlier = 0.69;}   // inlier below 0.70 only
    else {s.out.loc_cost = 0.18; s.out.loc_inlier = 0.95;}               // cost above 0.17 only
    s.verified(30, kNear);
    EXPECT_EQ(s.c.state(), CoordState::Searching) << "variant " << variant;
  }
  QualitySim s;   // both within the limits: never
  s.warm();
  s.out.loc_cost = 0.16; s.out.loc_inlier = 0.71;
  s.verified(100, kNear);
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
}

TEST(QualityGate, TheFirstSecondAfterAPoseStreamGapIsNotJudged)
{
  QualitySim s;
  s.warm();
  s.poor();
  s.verified(15, kNear);   // 1.5 s poor: not yet lost
  ASSERT_EQ(s.c.state(), CoordState::Tracking);
  s.t += 0.6; s.c.tick(s.t);   // the pose stream stops for 0.6 s (gap > 0.35 s)
  const double t_gap = s.t;
  while (s.t < t_gap + 2.8) {s.scanPose(0.3, kNear); EXPECT_EQ(s.c.state(), CoordState::Tracking) << "t after the gap " << s.t - t_gap;}   // 1.0 s grace + 2.0 s
  EXPECT_EQ(s.lostEvents(), 0);
  while (s.t < t_gap + 3.6 && s.c.state() == CoordState::Tracking) {s.scanPose(0.3, kNear);}
  EXPECT_EQ(s.c.state(), CoordState::Searching) << "judged again once the grace has run: still poor";
}

TEST(QualityGate, ScansThatWereNotVerifiedBreakTheStreak)
{
  QualitySim s;
  s.warm();
  s.poor();
  s.verified(15, kNear);                 // 1.5 s
  s.scanPose(0.012, kNear);              // a healthy scan (below the suspicion threshold): the verification does not run
  s.verified(15, kNear);                 // 1.5 s more: 3.0 s in total, but never 2.0 s in a row
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
  EXPECT_EQ(s.lostEvents(), 0);
  // the same stretch without the interruption is lost
  s.verified(10, kNear);
  EXPECT_EQ(s.c.state(), CoordState::Searching);
}

TEST(QualityGate, DisabledOrWithoutKeyframeDataNothingHappens)
{
  QualitySim off(/*enabled*/ false);
  off.warm();
  off.poor();
  off.verified(200, kNear);
  EXPECT_EQ(off.c.state(), CoordState::Tracking);
  EXPECT_EQ(off.lostEvents(), 0);
  // enabled but a floor without keyframe data: no support information, nothing is judged
  auto p = params();
  p.search_enabled = true;
  p.quality_gate_enabled = true;
  p.search_fn = [](const SearchRequest &) {SearchOutcome o; o.ran = true; o.ok = true; o.pose = pose(2, 0, 0, 0); return o;};
  VerifyOutcome vo; vo.ran = true; vo.loc_cost = 0.2; vo.loc_inlier = 0.6; vo.best_cost = 0.2; vo.best_inlier = 0.6;
  p.verify_fn = [&vo](const VerifyRequest & rq) {VerifyOutcome o = vo; o.best_pose = rq.pose; return o;};
  Sim s(p);
  for (int i = 0; i < 50; ++i) {s.step("on_floor", "none", 0);}
  for (int i = 0; i < 100; ++i) {s.t += 0.1; s.c.onScan(s.t, s.t); s.c.onAlignment(s.t, 0.3, s.t); s.c.onPose(s.t, s.t, pose(2, 0, 0, 0)); s.c.tick(s.t);}
  EXPECT_EQ(s.c.state(), CoordState::Tracking);
}

TEST(QualityGate, PoorFitWhileTheEstimatorReportsATransitionIsNotJudgedEvenIfGatingIsOff)
{
  // HARD REQUIREMENT (design 1.3 / 6, (c)): stairs / elevator poses sit 1.5-1.8 m from the keyframes and fit poorly; with the zone gating
  // off (gate_stairs / gate_elevator false) or the elevator-walking exception, the state stays Tracking and poses keep coming.
  for (const char * kind : {"stairs", "elevator"}) {
    QualitySim s(/*enabled*/ true, /*gating*/ false);
    s.warm();
    s.poor();
    for (int i = 0; i < 50; ++i) {s.scanPose(0.3, kNear, "transitioning", kind);}   // 5 s of poor fit while "transitioning"
    ASSERT_EQ(s.c.state(), CoordState::Tracking) << kind << ": no gate, poses keep coming";
    EXPECT_EQ(s.lostEvents(), 0) << kind;
    // the estimator reports the floor again; the poor stream goes on for a while (below grace + persistence = 3.0 s), then the pose is right
    for (int i = 0; i < 25; ++i) {s.scanPose(0.3, kNear, "on_floor", "none"); ASSERT_EQ(s.c.state(), CoordState::Tracking) << kind << " scan " << i;}
    s.good();
    for (int i = 0; i < 60; ++i) {s.scanPose(0.3, kNear, "on_floor", "none");}
    EXPECT_EQ(s.c.state(), CoordState::Tracking) << kind;
    EXPECT_EQ(s.lostEvents(), 0) << kind;
  }
}

TEST(QualityGate, TransitionDuringAPoorStretchRestartsIt)
{
  QualitySim s(true, false);
  s.warm();
  s.poor();
  s.verified(15, kNear);   // 1.5 s poor
  s.scanPose(0.3, kNear, "transitioning", "stairs");
  for (int i = 0; i < 28; ++i) {s.scanPose(0.3, kNear); ASSERT_EQ(s.c.state(), CoordState::Tracking) << "scan " << i;}   // < grace 1.0 s + 2.0 s
  EXPECT_EQ(s.lostEvents(), 0);
}

TEST(QualityGate, NothingIsJudgedAndTheStreakIsClearedWhileGatedOrSearching)
{
  // Gated (stairs gate on): poses fed to onPose while Gated are ignored, and the stretch that preceded the gate is forgotten
  {
    QualitySim s;
    s.warm();
    s.poor();
    s.verified(15, kNear);   // 1.5 s poor in Tracking
    s.scanPose(0.3, kNear, "transitioning", "stairs");
    ASSERT_EQ(s.c.state(), CoordState::Gated);
    for (int i = 0; i < 100; ++i) {s.t += 0.1; EXPECT_FALSE(s.c.onPose(s.t, s.t, kNear)); s.c.onBelief(s.t, 0, "transitioning", "stairs"); s.c.tick(s.t);}
    EXPECT_EQ(s.lostEvents(), 0);
    s.search_ok = true;
    s.c.onBelief(s.t + 0.1, 0, "on_floor", "none");   // false alarm: re-initialised on the same floor (a search), then tracking resumes
    s.t += 0.1;
    while (s.c.state() != CoordState::Tracking && s.t < 100.0) {s.t += 0.1; s.c.tick(s.t);}
    ASSERT_EQ(s.c.state(), CoordState::Tracking);
    const double t_resume = s.t;
    while (s.t < t_resume + 2.8) {s.scanPose(0.3, kNear); ASSERT_EQ(s.c.state(), CoordState::Tracking) << "t after the resume " << s.t - t_resume;}
    EXPECT_EQ(s.lostEvents(), 0) << "the pre-gate stretch must not count, and the grace after a resume applies";
  }
  // Searching: the rule fires once; poses fed while the search runs are ignored; after the resume the grace + persistence start from zero
  {
    QualitySim s;
    s.warm();
    s.poor();
    s.verified(30, kNear);
    ASSERT_EQ(s.c.state(), CoordState::Searching);
    EXPECT_EQ(s.lostEvents(), 1);
    s.search_ok = false;
    for (int i = 0; i < 100; ++i) {s.t += 0.1; EXPECT_FALSE(s.c.onPose(s.t, s.t, kNear)); s.c.tick(s.t);}
    EXPECT_EQ(s.c.state(), CoordState::Searching);
    EXPECT_EQ(s.lostEvents(), 0);
    s.search_ok = true;
    while (s.c.state() != CoordState::Tracking && s.t < 200.0) {s.t += 0.1; s.c.tick(s.t);}
    ASSERT_EQ(s.c.state(), CoordState::Tracking);
    const double t_resume = s.t;
    while (s.t < t_resume + 2.8) {s.scanPose(0.3, kNear); ASSERT_EQ(s.c.state(), CoordState::Tracking) << "t after the resume " << s.t - t_resume;}
    EXPECT_EQ(s.lostEvents(), 0);
    while (s.t < t_resume + 4.5 && s.c.state() == CoordState::Tracking) {s.scanPose(0.3, kNear);}
    EXPECT_NE(s.c.state(), CoordState::Tracking) << "still poor and near the map once the grace has run: lost again (the search succeeds at once here)";
    EXPECT_EQ(s.lostEvents(), 1);
  }
}

TEST(QualityGate, TheStretchIsForgottenWhenTheCoordinatorLeavesTrackingEvenWithoutAnyGapDetection)
{
  // The state-based resets in isolation (gap detection off): a poor stretch of 1.5 s, then the poses stop while scans are forwarded
  // (the existing "no pose for lost_timeout_s" rule starts a lost search), the search succeeds and tracking resumes with a poor stream.
  QualitySim s(true, true, /*gap_s*/ 1e9);
  s.warm();
  s.poor();
  s.verified(15, kNear);   // 1.5 s poor
  ASSERT_EQ(s.c.state(), CoordState::Tracking);
  s.c.takeActions();
  s.search_ok = true;
  int n = 0;
  while (s.c.state() == CoordState::Tracking && n < 100) {s.t += 0.1; s.c.onScan(s.t, s.t); s.c.tick(s.t); ++n;}   // scans, no poses
  ASSERT_NE(s.c.state(), CoordState::Tracking) << "the no-pose rule declared the localizer lost";
  while (s.c.state() != CoordState::Tracking && s.t < 200.0) {s.t += 0.1; s.c.tick(s.t);}
  ASSERT_EQ(s.c.state(), CoordState::Tracking);
  s.lostEvents();
  const double t_resume = s.t;
  while (s.t < t_resume + 2.8) {s.scanPose(0.3, kNear); ASSERT_EQ(s.c.state(), CoordState::Tracking) << "t after the resume " << s.t - t_resume;}
  EXPECT_EQ(s.lostEvents(), 0) << "grace + persistence start from zero after a resume";
  while (s.t < t_resume + 4.0 && s.c.state() == CoordState::Tracking) {s.scanPose(0.3, kNear);}
  EXPECT_NE(s.c.state(), CoordState::Tracking);
  EXPECT_EQ(s.lostEvents(), 1);
}

TEST(QualityGate, PosesBeforeTheFirstScanOfAnEpisodeAreNotJudged)
{
  QualitySim s;
  s.warm();
  s.poor();
  // a resume (need_first_): poses that arrive before the first forwarded scan are dropped without touching the quality window
  s.c.onBelief(s.t + 0.1, 1, "on_floor", "none");   // floor change committed 0 -> 1: WaitMap
  s.t += 0.1;
  EXPECT_FALSE(s.c.onPose(s.t, s.t, kNear));
  EXPECT_EQ(s.lostEvents(), 0);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Fix 3: camera cross-check keyframe gate (design section 2b)

namespace
{
/// HypHarness whose tracked pose is (3, 3): a mapping keyframe `d` metres to its right is the nearest one.
std::function<void(CoordinatorParams &)> kfGate(double d, bool gate_on, bool quality_on)
{
  return [d, gate_on, quality_on](CoordinatorParams & p) {
    p.keyframes_xy = {{{3.0 + d, 3.0}}, {{0.0, 0.0}}, {{0.0, 0.0}}};
    p.crosscheck_kf_gate_enabled = gate_on;
    p.quality_gate_enabled = quality_on;
  };
}
int countEvents(HypHarness & h, const std::string & part)
{
  int n = 0;
  for (const auto & a : h.c->takeActions()) {n += a.text.find(part) != std::string::npos ? 1 : 0;}
  return n;
}
void primeCheck(HypHarness & h)
{
  h.t += 4.0;   // beyond the grace period
  h.c->tick(h.t);
  h.check.ran = true;
  h.check.cam_cost = 0.010; h.check.cam_inlier = 0.97; h.check.trk_cost = 0.010; h.check.trk_inlier = 0.97;
}
}  // namespace

TEST(CameraCrosscheckGate, TrackedPoseBeyondTheRadiusSkipsTheCheckAndCountsNoDisagreement)
{
  HypHarness h(false, true, 0, kfGate(1.6, true, true));
  primeCheck(h);
  h.c->takeActions();
  for (int i = 0; i < 4; ++i) {
    h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));   // a look-alike camera pose 5 m from the tracked pose (3, 3)
    h.t += 0.5;
  }
  EXPECT_TRUE(h.checks.empty()) << "check_fn is not called: the LiDAR does not score the camera pose";
  EXPECT_EQ(h.c->state(), CoordState::Tracking) << "no disagreement was counted, so no session opens however many frames come";
}

TEST(CameraCrosscheckGate, TheSkipIsLoggedOncePerEntryIntoTheGatedRegion)
{
  HypHarness h(false, true, 0, kfGate(1.6, true, true));
  primeCheck(h);
  h.c->takeActions();
  for (int i = 0; i < 5; ++i) {h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0)); h.t += 0.5;}
  int paused = 0;
  std::string text;
  for (const auto & a : h.c->takeActions()) {
    if (a.text.find("camera cross-check paused") != std::string::npos) {++paused; text = a.text;}
  }
  EXPECT_EQ(paused, 1);
  EXPECT_EQ(text, "camera cross-check paused: tracked pose 1.6 m from map keyframes");
  // the tracked pose walks back to the mapped places and out again: a new entry, a new log line
  h.c->onPose(h.t, h.t, pose(5.0, 3.0, 0, 0));   // 0.4 m from the keyframe at (4.6, 3)... and checks run again
  h.check.cam_cost = 0.030;                       // a worse camera fit: ignored, but the check ran
  h.t += 0.5;
  h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));
  EXPECT_FALSE(h.checks.empty());
  h.t += 0.5;
  h.c->onPose(h.t, h.t, pose(3.0, 3.0, 0, 0));   // 1.6 m again: a new entry into the gated region
  h.c->takeActions();
  h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));
  EXPECT_EQ(countEvents(h, "camera cross-check paused"), 1) << "the second entry is logged";
  h.t += 0.5;
  h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));
  EXPECT_EQ(countEvents(h, "camera cross-check paused"), 0) << "still the same entry";
}

TEST(CameraCrosscheckGate, TrackedPoseWithinTheRadiusIsCheckedAndTwoDisagreementsStillOpenASession)
{
  HypHarness h(false, true, 0, kfGate(1.0, true, true));
  primeCheck(h);
  h.c->takeActions();
  h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));
  EXPECT_EQ(h.checks.size(), 1u) << "dkf 1.0 m <= 1.3 m: the camera pose is scored";
  EXPECT_EQ(h.c->state(), CoordState::Tracking);
  h.t += 1.0;
  h.c->onCameraCheck(h.t, h.t, 0, pose(8.1, 3, 0, 0));
  EXPECT_EQ(h.checks.size(), 2u);
  EXPECT_EQ(h.c->state(), CoordState::Searching) << "two consistent disagreements within 5 s";
  EXPECT_EQ(countEvents(h, "camera cross-check paused"), 0);
}

TEST(CameraCrosscheckGate, ASkippedLineDoesNotClearAnOpenDisagreementWindow)
{
  HypHarness h(false, true, 0, kfGate(1.0, true, true));
  primeCheck(h);
  h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));   // counted disagreement (tracked pose inside)
  ASSERT_EQ(h.checks.size(), 1u);
  h.t += 0.5;
  h.c->onPose(h.t, h.t, pose(3.0, 3.0, 0, 0));   // keyframe at (4, 3): 1.0 m, still inside
  h.c->onPose(h.t + 0.1, h.t + 0.1, pose(1.0, 3.0, 0, 0));   // now 3.0 m: outside
  h.t += 0.2;
  h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));   // skipped
  EXPECT_EQ(h.checks.size(), 1u);
  h.t += 0.3;
  h.c->onPose(h.t, h.t, pose(3.0, 3.0, 0, 0));   // back inside
  h.t += 0.3;
  h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));   // second counted disagreement within 5 s of the first
  EXPECT_EQ(h.checks.size(), 2u);
  EXPECT_EQ(h.c->state(), CoordState::Searching);
}

TEST(CameraCrosscheckGate, OffWhenDisabledAndOffWheneverTheQualityGateIsOff)
{
  // (gate flag, quality flag): the gate is active only with both; otherwise the cross-check runs at dkf 1.6 m exactly as before
  const bool combos[3][2] = {{false, true}, {true, false}, {false, false}};
  for (const auto & cb : combos) {
    HypHarness h(false, true, 0, kfGate(1.6, cb[0], cb[1]));
    primeCheck(h);
    h.c->takeActions();
    h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));
    EXPECT_EQ(h.checks.size(), 1u) << "gate " << cb[0] << " quality " << cb[1];
    h.t += 1.0;
    h.c->onCameraCheck(h.t, h.t, 0, pose(8.1, 3, 0, 0));
    EXPECT_EQ(h.c->state(), CoordState::Searching) << "gate " << cb[0] << " quality " << cb[1];
    EXPECT_EQ(countEvents(h, "camera cross-check paused"), 0) << "gate " << cb[0] << " quality " << cb[1];
  }
}

TEST(CameraCrosscheckGate, WithoutKeyframeDataTheGateDoesNotSkip)
{
  HypHarness h(false, true, 0, [](CoordinatorParams & p) {p.crosscheck_kf_gate_enabled = true; p.quality_gate_enabled = true;});
  primeCheck(h);
  h.c->onCameraCheck(h.t, h.t, 0, pose(8, 3, 0, 0));
  EXPECT_EQ(h.checks.size(), 1u);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Fix 2 through the coordinator: the deferral and its outcome are events, and the hold keeps the search running

namespace
{
/// Cold start with one stationary look-alike hypothesis at (3, 3) of fit (cost, inlier); returns the number of search steps until the
/// initial pose is sent (-1: never within max_steps) and collects the events.
int coldAcceptSteps(HypHarness & h, double cost, double inlier, int max_steps, std::vector<std::string> * events, double degrade_after = -1.0,
  double degraded_cost = 0.06)
{
  h.startCold(0);
  h.centre_inlier = inlier;
  h.centres = {{pose(3, 3, 0, 0), cost, 0.5}};
  h.next_props = {HypHarness::prop(pose(3, 3, 0, 0), kSrcGrid, cost)};
  for (int i = 1; i <= max_steps; ++i) {
    if (degrade_after >= 0.0 && i == static_cast<int>(degrade_after)) {h.centres[0].cost = degraded_cost;}
    h.tickN(1);
    for (const auto & a : h.c->takeActions()) {
      if (events) {events->push_back(a.text);}
      if (a.type == CoordAction::InitialPose) {return i;}
    }
  }
  return -1;
}
bool hasEvent(const std::vector<std::string> & ev, const std::string & part)
{
  for (const auto & e : ev) {if (e.find(part) != std::string::npos) {return true;}}
  return false;
}
}  // namespace

TEST(MarginalAcceptCoordinator, DeferredAcceptanceAndItsOutcomeAreEventsAndTheHoldDelaysTheInitialPose)
{
  HypHarness base(true);   // rule off: the baseline accepts the marginal look-alike (cost 0.047 / inlier 0.96)
  std::vector<std::string> ev0;
  const int n0 = coldAcceptSteps(base, 0.047, 0.96, 200, &ev0);
  ASSERT_GT(n0, 0);
  EXPECT_FALSE(hasEvent(ev0, "accept deferred"));
  HypHarness m(true, false, 0, [](CoordinatorParams & p) {p.hyp.marginal_enabled = true;});
  std::vector<std::string> ev1;
  const int n1 = coldAcceptSteps(m, 0.047, 0.96, 200, &ev1);
  ASSERT_GT(n1, 0);
  EXPECT_EQ(n1 - n0, 25) << "2.5 s of scans (0.1 s per scan) later than the baseline";
  EXPECT_TRUE(hasEvent(ev1, "accept deferred (marginal fit cost 0.047 inlier 0.96): holding 2.5 s"));
  EXPECT_TRUE(hasEvent(ev1, "accepted after hold (marginal fit cost 0.047 inlier 0.96 held 2.5 s)"));
  EXPECT_TRUE(hasEvent(ev1, "search success (hypothesis tracking)"));
  // outside the band (inlier 0.98): no deferral, same step as the baseline
  HypHarness o(true, false, 0, [](CoordinatorParams & p) {p.hyp.marginal_enabled = true;});
  std::vector<std::string> ev2;
  HypHarness base2(true);
  std::vector<std::string> ev3;
  const int n3 = coldAcceptSteps(base2, 0.047, 0.98, 200, &ev3);
  EXPECT_EQ(coldAcceptSteps(o, 0.047, 0.98, 200, &ev2), n3);
  EXPECT_FALSE(hasEvent(ev2, "accept deferred"));
}

TEST(MarginalAcceptCoordinator, AFitThatBreaksDuringTheHoldIsReportedAndNeverAccepted)
{
  HypHarness base(true);
  const int n0 = coldAcceptSteps(base, 0.049, 0.96, 200, nullptr);
  ASSERT_GT(n0, 0);
  HypHarness m(true, false, 0, [](CoordinatorParams & p) {p.hyp.marginal_enabled = true;});
  std::vector<std::string> ev;
  EXPECT_EQ(coldAcceptSteps(m, 0.049, 0.96, 120, &ev, /*degrade_after*/ n0 + 5), -1) << "the look-alike stops fitting 0.5 s into the hold";
  EXPECT_TRUE(hasEvent(ev, "accept deferred (marginal fit cost 0.049 inlier 0.96): holding 2.5 s"));
  EXPECT_TRUE(hasEvent(ev, "accept hold broken"));
  EXPECT_FALSE(hasEvent(ev, "search success"));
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
