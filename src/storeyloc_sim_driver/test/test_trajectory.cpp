#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>

#include "storeyloc_sim_driver/scenario_io.hpp"

using namespace storeyloc;

namespace
{
const double kPi = 3.14159265358979323846;

Building building() {return loadBuilding(std::string(TEST_DIR) + "/test_building.json");}
// Real generated building (same layout as the scenarios in scenarios/ are written for).
Building realBuilding() {return loadBuilding(std::string(TEST_DIR) + "/test_generated_building.json");}

struct Stats {double max_dv = 0, max_dyaw_step = 0, max_dpos_step = 0, max_dyawv = 0;};

// 1 kHz numerical check of position / velocity / yaw continuity over the whole trajectory.
Stats check(const Trajectory & tr)
{
  const double dt = 1e-3;
  Stats st;
  Sample p0 = tr.sample(0), p1 = tr.sample(dt);
  std::array<double, 4> v0{(p1.x - p0.x) / dt, (p1.y - p0.y) / dt, (p1.z - p0.z) / dt,
    (p1.yaw - p0.yaw) / dt};
  for (double t = 2 * dt; t < tr.duration() + 1.0; t += dt) {
    const Sample p2 = tr.sample(t);
    const std::array<double, 4> v1{(p2.x - p1.x) / dt, (p2.y - p1.y) / dt, (p2.z - p1.z) / dt,
      (p2.yaw - p1.yaw) / dt};
    for (int k = 0; k < 3; ++k) {st.max_dv = std::max(st.max_dv, std::fabs(v1[k] - v0[k]));}
    st.max_dyawv = std::max(st.max_dyawv, std::fabs(v1[3] - v0[3]));
    st.max_dyaw_step = std::max(st.max_dyaw_step, std::fabs(p2.yaw - p1.yaw));
    st.max_dpos_step = std::max(st.max_dpos_step,
        std::sqrt(std::pow(p2.x - p1.x, 2) + std::pow(p2.y - p1.y, 2) + std::pow(p2.z - p1.z, 2)));
    v0 = v1; p1 = p2;
  }
  return st;
}

Scenario fullScenario()
{
  return loadScenario(std::string(SCENARIO_DIR) + "/s04_multi_floor_tour.yaml");
}
}  // namespace

TEST(Trajectory, ContinuityOnTourScenario)
{
  Params p;
  p.fillet_radius = 0.3;  // as used by drive.launch.py (tight stairwell turns)
  const auto tr = Trajectory::build(fullScenario(), realBuilding(), p);
  const auto st = check(tr);
  std::printf("max|dv| per 1ms = %.3e m/s, max|dyawrate| = %.3e rad/s, max step = %.3e m\n",
    st.max_dv, st.max_dyawv, st.max_dpos_step);
  EXPECT_LT(st.max_dv, 5e-3);          // i.e. accel < 5 m/s^2, no jumps
  EXPECT_LT(st.max_dyawv, 5e-3);
  EXPECT_LT(st.max_dpos_step, 2.5e-3);  // <= ~2.5 m/s
  EXPECT_LT(st.max_dyaw_step, 3e-3);
}

TEST(Trajectory, ContinuityAtPieceBoundaries)
{
  Params p;
  const auto tr = Trajectory::build(fullScenario(), realBuilding(), p);
  const double e = 1e-7;
  for (double t : tr.pieceStarts()) {
    if (t < 1e-3) {continue;}
    const Sample a = tr.sample(t - e), b = tr.sample(t + e);
    EXPECT_NEAR(a.x, b.x, 1e-6); EXPECT_NEAR(a.y, b.y, 1e-6);
    EXPECT_NEAR(a.z, b.z, 1e-6); EXPECT_NEAR(a.yaw, b.yaw, 1e-6); EXPECT_NEAR(a.cab, b.cab, 1e-6);
  }
}

TEST(Trajectory, YawUnwrapping)
{
  Scenario sc;
  Segment t1; t1.type = Segment::TURN; t1.yaw_deg = 270;
  sc.segments = {t1, t1};
  Params p; p.settle_seconds = 0;
  const auto tr = Trajectory::build(sc, building(), p);
  const auto end = tr.sample(tr.duration() + 1);
  EXPECT_NEAR(end.yaw, 3 * kPi, 1e-9);  // 540 deg, never wrapped
  EXPECT_LT(check(tr).max_dyaw_step, 3e-3);

  // Walk in a full circle of headings: heading crosses +-pi, yaw must stay continuous
  Scenario sc2;
  sc2.start.yaw_deg = 170.0;
  Segment w; w.type = Segment::WALK;
  w.pts = {{-5, 1}}; Segment w2 = w; w2.pts = {{-5, -5}}; Segment w3 = w; w3.pts = {{2, -5}};
  sc2.segments = {w, w2, w3};
  const auto tr2 = Trajectory::build(sc2, building(), p);
  EXPECT_LT(check(tr2).max_dyaw_step, 3e-3);
}

TEST(Trajectory, StairsReachExactFloorZ)
{
  Scenario sc;
  Segment s; s.type = Segment::STAIRS; s.to_floor = 1;
  s.pts = {{-6, 0}, {-6, 3}, {-1, 3}};
  sc.segments = {s};
  Params p;
  const auto b = building();
  const auto tr = Trajectory::build(sc, b, p);
  const auto end = tr.sample(tr.duration() + 1);
  EXPECT_NEAR(end.z, b.floor_z[1] + p.sensor_height, 1e-12);
  EXPECT_NEAR(end.x, -1, 1e-9); EXPECT_NEAR(end.y, 3, 1e-9);
  EXPECT_EQ(end.true_floor, 1);
  // during stairs the true floor is the departure floor and in_transition is set
  const auto mid = tr.sample(p.settle_seconds + 0.5 * (tr.duration() - p.settle_seconds));
  EXPECT_EQ(mid.true_floor, 0);
  EXPECT_TRUE(mid.in_transition);
  EXPECT_EQ(mid.type, "stairs");
  EXPECT_LT(check(tr).max_dv, 5e-3);
}

TEST(Trajectory, ElevatorEndsAtCabinZ)
{
  const auto b = building();
  Scenario sc;
  Segment e; e.type = Segment::ELEVATOR; e.to_floor = 2; e.door_wait = 3.0;
  Segment e2 = e; e2.to_floor = 0;
  sc.segments = {e, e2};
  Params p;
  const auto tr = Trajectory::build(sc, b, p);
  // after first elevator segment: find a time just after the cabin move
  bool saw_up = false;
  for (double t = 0; t < tr.duration(); t += 0.05) {
    const auto s = tr.sample(t);
    if (s.seg_index == 0 && s.true_floor == 2 && s.in_transition == false && !saw_up) {
      EXPECT_NEAR(s.cab, b.cabin_z_per_floor[2] - b.cabin_z_per_floor[0], 1e-9);
      EXPECT_NEAR(s.z, b.floor_z[2] + p.sensor_height, 1e-9);
      EXPECT_NEAR(s.x, b.elev_x, 1e-9); EXPECT_NEAR(s.y, b.elev_y, 1e-9);
      saw_up = true;
    }
  }
  EXPECT_TRUE(saw_up);
  const auto end = tr.sample(tr.duration() + 1);
  EXPECT_NEAR(end.cab, 0.0, 1e-9);
  EXPECT_NEAR(end.z, b.floor_z[0] + p.sensor_height, 1e-9);
  EXPECT_EQ(end.true_floor, 0);
  // rig and cabin move together: z - cab constant while moving
  for (double t = 0; t < tr.duration(); t += 0.1) {
    const auto s = tr.sample(t);
    if (s.seg_index >= 0) {EXPECT_NEAR(s.z - s.cab, b.floor_z[0] + p.sensor_height, 1e-9);}
  }
  EXPECT_LT(check(tr).max_dv, 5e-3);
}

TEST(Trajectory, DurationsMatchExpectation)
{
  const auto b = building();
  Params p;
  Scenario sc;
  Segment h; h.type = Segment::HOLD; h.seconds = 5;
  Segment t; t.type = Segment::TURN; t.yaw_deg = 90;
  Segment w; w.type = Segment::WALK; w.pts = {{10, 0}}; w.speed = 1.0;  // heading 0 == start yaw
  sc.segments = {h, t, w};
  const auto tr = Trajectory::build(sc, b, p);
  // settle + hold + turn(1.875*pi/2 / 1 rad/s) + turn back to heading 0 + walk 1.875*10/1
  const double turn = 1.875 * (kPi / 2);
  const double expected = 3.0 + 5.0 + turn + turn + 1.875 * 10.0;
  EXPECT_NEAR(tr.duration(), expected, 1e-9);

  Scenario sc2;
  sc2.segments = {h, w};
  EXPECT_NEAR(Trajectory::build(sc2, b, p).duration(), 3.0 + 5.0 + 18.75, 1e-9);
  // tour scenario is 4-6 min
  const double d = Trajectory::build(fullScenario(), realBuilding(), p).duration();
  std::printf("tour duration %.1f s\n", d);
  EXPECT_GT(d, 200.0); EXPECT_LT(d, 360.0);
}

TEST(Trajectory, RealGeneratedBuildingJson)
{
  const auto b = loadBuilding(std::string(TEST_DIR) + "/test_generated_building.json");
  ASSERT_EQ(b.floor_z.size(), 3u);
  EXPECT_NEAR(b.floor_z[0], 0.0, 1e-9);
  EXPECT_NEAR(b.floor_z[1], 3.5, 1e-9);
  EXPECT_NEAR(b.floor_z[2], 7.0, 1e-9);
  ASSERT_EQ(b.cabin_z_per_floor.size(), 3u);
  EXPECT_NEAR(b.cabin_z_per_floor[2], 7.0, 1e-9);
  EXPECT_NEAR(b.elev_x, -13.58, 1e-9);
  EXPECT_NEAR(b.elev_y, 2.6, 1e-9);
  for (const char * n : {"s03_elevator_up_down", "s04_multi_floor_tour"}) {
    const auto sc = loadScenario(std::string(SCENARIO_DIR) + "/" + n + ".yaml");
    EXPECT_NO_THROW(Trajectory::build(sc, b, Params{}));
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

TEST(Trajectory, SoftSettleFromInitialPose)
{
  Params p;
  p.has_initial_pose = true;
  p.init_x = 0.0; p.init_y = 0.0; p.init_z = 0.0; p.init_yaw = 0.0;
  Scenario sc;
  sc.start.floor = 0; sc.start.x = -18.0; sc.start.y = 2.0; sc.start.yaw_deg = 170.0;
  Segment h; h.type = Segment::HOLD; h.seconds = 1.0;
  sc.segments.push_back(h);
  const auto tr = Trajectory::build(sc, building(), p);
  const Sample s0 = tr.sample(0.0);
  EXPECT_NEAR(s0.x, 0.0, 1e-9);
  EXPECT_NEAR(s0.y, 0.0, 1e-9);
  EXPECT_NEAR(s0.z, 0.0, 1e-9);
  EXPECT_NEAR(s0.yaw, 0.0, 1e-9);
  EXPECT_EQ(s0.type, "settle");
  const double dt = 1e-3;
  const double settle_end = tr.duration() - 1.0;  // trailing 1 s user hold
  double vmax = 0, wmax = 0, max_dv = 0, vprev = 0;
  Sample a = tr.sample(0);
  double pv[3] = {0, 0, 0};
  for (double t = dt; t < settle_end; t += dt) {
    const Sample b = tr.sample(t);
    EXPECT_EQ(b.type, "settle");
    const double v[3] = {(b.x - a.x) / dt, (b.y - a.y) / dt, (b.z - a.z) / dt};
    vmax = std::max(vmax, std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]));
    wmax = std::max(wmax, std::fabs(b.yaw - a.yaw) / dt);
    for (int k = 0; k < 3; ++k) {max_dv = std::max(max_dv, std::fabs(v[k] - pv[k]));}
    for (int k = 0; k < 3; ++k) {pv[k] = v[k];}
    a = b;
  }
  (void)vprev;
  EXPECT_LE(vmax, p.settle_max_speed * 1.01);
  EXPECT_LE(wmax, p.settle_max_yaw_rate * 1.01);
  EXPECT_LT(max_dv, 1e-3);  // < 1 m/s^2
  const Sample e = tr.sample(settle_end + 0.5);
  EXPECT_NEAR(e.x, -18.0, 1e-6);
  EXPECT_NEAR(e.y, 2.0, 1e-6);
  EXPECT_NEAR(e.z, 1.0, 1e-6);
  EXPECT_NEAR(e.yaw, 170.0 * kPi / 180.0, 1e-6);
}
