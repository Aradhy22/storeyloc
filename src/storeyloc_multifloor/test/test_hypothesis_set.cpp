#include <gtest/gtest.h>

#include <cmath>

#include "storeyloc_multifloor/hypothesis_set.hpp"

using namespace storeyloc;

namespace
{
Eigen::Isometry3d pose(double x, double y, double yaw)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, 0.0);
  return T;
}

/// Synthetic map response: a scan fits (with base cost) only near the listed centres.
struct World
{
  struct C {Eigen::Isometry3d pose; double cost; double flat;};
  std::vector<C> centres;
  HypRefineFn fn()
  {
    return [this](const Eigen::Isometry3d & p, double radius, double yaw) {
      HypScore s;
      s.ok = true;
      s.cost = 0.4; s.inlier = 0.3; s.pose = p;
      for (const auto & c : centres) {
        const double d = (c.pose.translation().head<2>() - p.translation().head<2>()).norm();
        const double dy = std::abs(std::atan2(std::sin(std::atan2(c.pose.linear()(1, 0), c.pose.linear()(0, 0)) -
          std::atan2(p.linear()(1, 0), p.linear()(0, 0))), std::cos(std::atan2(c.pose.linear()(1, 0), c.pose.linear()(0, 0)) -
          std::atan2(p.linear()(1, 0), p.linear()(0, 0)))));
        if (d <= radius && dy <= yaw) {s.pose = c.pose; s.cost = c.cost; s.inlier = 0.97; s.flat_delta = c.flat;}
      }
      return s;
    };
  }
};

HypProposal prop(const Eigen::Isometry3d & p, unsigned src, double cost = 0.01, double vote = -1.0)
{
  HypProposal h;
  h.pose = p; h.source = src; h.cost = cost; h.inlier = 0.97; h.vote_stamp = vote; h.flat_delta = 0.5;
  return h;
}

HypothesisParams params()
{
  HypothesisParams p;
  p.static_s = 1.5;
  p.static_scans = 10;
  return p;
}
}  // namespace

TEST(HypothesisSet, DuplicatesMergeWithinToleranceAndSourcesAndCameraVotesAreCombined)
{
  HypothesisSet s(params());
  s.advance(0.0, nullptr, nullptr);
  EXPECT_TRUE(s.propose(prop(pose(1.0, 2.0, 0.1), kSrcGrid)));
  EXPECT_TRUE(s.propose(prop(pose(1.2, 2.1, 0.2), kSrcCamera, 0.01, 10.0)));   // 0.22 m / 5.7 deg: same place
  EXPECT_EQ(s.aliveCount(), 1);
  EXPECT_EQ(s.all()[0].sources, kSrcGrid | kSrcCamera);
  EXPECT_EQ(s.all()[0].camera_votes, 1);
  s.propose(prop(pose(1.1, 2.0, 0.1), kSrcCamera, 0.01, 10.1));   // same frame burst (< 0.25 s): not a new confirmation
  EXPECT_EQ(s.all()[0].camera_votes, 1);
  s.propose(prop(pose(1.1, 2.0, 0.1), kSrcCamera, 0.01, 10.5));
  EXPECT_EQ(s.all()[0].camera_votes, 2);
  EXPECT_TRUE(s.propose(prop(pose(1.5, 2.0, 0.1), kSrcGrid)));   // 0.5 m away: a different hypothesis
  EXPECT_TRUE(s.propose(prop(pose(1.0, 2.0, 0.1 + 0.3), kSrcGrid)));   // 17 deg: a different hypothesis
  EXPECT_EQ(s.aliveCount(), 3);
  std::string why;
  EXPECT_FALSE(s.propose(prop(pose(9, 9, 0), kSrcGrid, 0.3), &why)) << "fails the proposal ceiling";
  EXPECT_EQ(s.aliveCount(), 3);
}

TEST(HypothesisSet, AnUnreachableHypothesisIsPrunedWhileTheReachableOneSurvives)
{
  HypothesisSet s(params());
  World w;
  w.centres = {{pose(5, 5, 0), 0.01, 0.5}};
  s.advance(0.0, nullptr, w.fn());
  s.propose(prop(pose(5.0, 5.0, 0.0), kSrcGrid));
  s.propose(prop(pose(5.5, 5.0, 0.0), kSrcLocal));
  ASSERT_EQ(s.aliveCount(), 2);
  s.advance(0.1, nullptr, w.fn());   // both refine into the same basin (radius 0.3: only one is within reach, the other fails)
  EXPECT_LE(s.aliveCount(), 2);
  for (int i = 0; i < 4; ++i) {s.advance(0.2 + 0.1 * i, nullptr, w.fn());}
  EXPECT_EQ(s.aliveCount(), 1) << "the hypothesis that cannot reach any fit is pruned, the other survives";
}

TEST(HypothesisSet, OdometryPropagatesEveryHypothesisAndAccruesTravel)
{
  HypothesisSet s(params());
  Eigen::Isometry3d o0 = pose(100, 50, 0.0);   // odom frame is arbitrary: only increments matter
  World w;
  w.centres = {{pose(1, 1, 0.0), 0.01, 0.5}};
  s.advance(0.0, &o0, w.fn());
  s.propose(prop(pose(1, 1, 0.0), kSrcGrid));
  Eigen::Isometry3d o1 = pose(100.6, 50.0, 0.0);   // robot moves 0.6 m forward
  w.centres[0].pose = pose(1.6, 1.0, 0.0);
  s.advance(0.1, &o1, w.fn());
  EXPECT_NEAR(s.travel(), 0.6, 1e-9);
  EXPECT_TRUE(s.odometryUsed());
  ASSERT_EQ(s.aliveCount(), 1);
  EXPECT_NEAR(s.all()[0].pose.translation().x(), 1.6, 1e-9);
  // a robot heading +y in the odom frame turns the increment into the hypothesis' own heading: base-frame increment
  HypothesisSet t(params());
  Eigen::Isometry3d a = pose(0, 0, M_PI / 2);   // odom heading +y
  World w2;
  w2.centres = {{pose(0, 0, 0.0), 0.01, 0.5}};   // hypothesis heading +x in the floor frame
  t.advance(0.0, &a, w2.fn());
  t.propose(prop(pose(0, 0, 0.0), kSrcGrid));
  Eigen::Isometry3d b = pose(0, 1.0, M_PI / 2);  // moved 1 m along its own heading
  w2.centres[0].pose = pose(1.0, 0.0, 0.0);
  t.advance(0.1, &b, w2.fn());
  ASSERT_EQ(t.aliveCount(), 1);
  EXPECT_NEAR(t.all()[0].pose.translation().x(), 1.0, 1e-9);
  EXPECT_NEAR(t.all()[0].pose.translation().y(), 0.0, 1e-9);
  // without odometry the poses stay (stationary assumption) and no motion evidence accrues
  HypothesisSet u(params());
  World w3;
  w3.centres = {{pose(2, 2, 0), 0.01, 0.5}};
  u.advance(0.0, nullptr, w3.fn());
  u.propose(prop(pose(2, 2, 0), kSrcGrid));
  u.advance(0.1, nullptr, w3.fn());
  EXPECT_FALSE(u.odometryUsed());
  EXPECT_EQ(u.travel(), 0.0);
}

TEST(HypothesisSet, PrunesHypothesesThatFailTheCeilingsOrAreMuchWorseThanTheBest)
{
  auto p = params();
  HypothesisSet s(p);
  World w;
  w.centres = {{pose(0, 0, 0), 0.01, 0.5}, {pose(5, 0, 0), 0.09, 0.5}};   // second: acceptable fit but 9x worse
  s.advance(0.0, nullptr, w.fn());
  s.propose(prop(pose(0, 0, 0), kSrcGrid, 0.01));
  s.propose(prop(pose(5, 0, 0), kSrcGrid, 0.09));
  s.propose(prop(pose(9, 9, 0), kSrcGrid, 0.08));   // no fit anywhere near on the next scans (cost 0.4)
  ASSERT_EQ(s.aliveCount(), 3);
  s.advance(0.1, nullptr, w.fn());
  s.advance(0.2, nullptr, w.fn());
  EXPECT_EQ(s.aliveCount(), 3) << "K=3 consecutive failures are needed";
  s.advance(0.3, nullptr, w.fn());
  EXPECT_EQ(s.aliveCount(), 1) << "the no-fit hypothesis fails the ceilings, the 9x worse one is pruned by the ratio";
  EXPECT_NEAR(s.all()[0].pose.translation().x(), 0.0, 1e-9);
}

TEST(HypothesisSet, StationaryRobotWithTwoEquallyGoodLookAlikesKeepsWaiting)
{
  HypothesisSet s(params());
  World w;
  w.centres = {{pose(-12.5, 3.1, 3.13), 0.010, 0.5}, {pose(-24.4, 3.2, -0.01), 0.011, 0.5}};
  Eigen::Isometry3d odom = pose(0, 0, 0);
  s.advance(0.0, &odom, w.fn());
  s.propose(prop(w.centres[0].pose, kSrcCamera, 0.010, 1.0));
  s.propose(prop(w.centres[1].pose, kSrcGrid, 0.011));
  for (int i = 1; i <= 80; ++i) {   // 8 s, no motion
    s.advance(0.1 * i, &odom, w.fn());
    const auto d = s.decide();
    ASSERT_NE(d.kind, HypDecision::Accept) << "scan " << i;
    ASSERT_EQ(d.kind, HypDecision::Waiting);
    if (i >= 3) {EXPECT_NE(d.why.find("ambiguous"), std::string::npos) << d.why;}
  }
  EXPECT_EQ(s.aliveCount(), 2);
}

TEST(HypothesisSet, TrueHypothesisThreeTimesBetterWinsEvenWhenALaterGridResultProposesTheAlias)
{
  // cold_s03_3: a correct, LiDAR-verified camera candidate (cost 0.008) and a grid alias 12 m away (cost 0.025)
  HypothesisSet s(params());
  World w;
  w.centres = {{pose(-12.55, 3.12, 3.13), 0.008, 0.5}, {pose(-24.4, 3.24, -0.013), 0.025, 0.5}};
  Eigen::Isometry3d odom = pose(0, 0, 0);   // the robot is standing still
  s.advance(0.0, &odom, w.fn());
  s.propose(prop(w.centres[0].pose, kSrcCamera, 0.008, 5.0));
  EXPECT_NE(s.decide().kind, HypDecision::Accept);
  bool accepted = false;
  for (int i = 1; i <= 40; ++i) {
    s.advance(0.1 * i, &odom, w.fn());
    if (i == 2 || i == 3) {s.propose(prop(w.centres[1].pose, kSrcGrid, 0.025));}   // later grid result: the alias (latest-wins would take it)
    const auto d = s.decide();
    if (d.kind == HypDecision::Accept) {
      accepted = true;
      EXPECT_NEAR(d.pose.translation().x(), -12.55, 0.05) << "the better-fitting hypothesis, not the latest proposal";
      EXPECT_GE(i, 10) << "not before the stationary evidence (1.5 s / 10 scans)";
      break;
    }
  }
  EXPECT_TRUE(accepted);
}

TEST(HypothesisSet, AcceptanceNeedsMotionTimeOrCameraEvidence)
{
  auto p = params();
  p.static_s = 1000.0;   // isolate the motion rule
  {
    HypothesisSet s(p);
    World w;
    w.centres = {{pose(3, 3, 0), 0.01, 0.5}};
    Eigen::Isometry3d o = pose(0, 0, 0);
    s.advance(0.0, &o, w.fn());
    s.propose(prop(pose(3, 3, 0), kSrcGrid));
    int accepted_at = -1;
    for (int i = 1; i <= 60; ++i) {
      o = pose(0.05 * i, 0, 0);   // 0.5 m/s
      w.centres[0].pose = pose(3 + 0.05 * i, 3, 0);
      s.advance(0.1 * i, &o, w.fn());
      if (s.decide().kind == HypDecision::Accept) {accepted_at = i; break;}
    }
    ASSERT_GT(accepted_at, 0);
    EXPECT_GE(s.travel(), 1.0 - 1e-9);
    EXPECT_NEAR(s.travel(), 0.05 * accepted_at, 1e-9);
    EXPECT_LE(accepted_at, 21) << "accepted as soon as 1 m of travel is reached";
  }
  {
    HypothesisSet s(p);   // rotation: 30 deg in place
    World w;
    w.centres = {{pose(3, 3, 0), 0.01, 0.5}};
    Eigen::Isometry3d o = pose(0, 0, 0);
    s.advance(0.0, &o, w.fn());
    s.propose(prop(pose(3, 3, 0), kSrcGrid));
    for (int i = 1; i <= 8; ++i) {
      o = pose(0, 0, i * 5.0 * M_PI / 180.0);
      w.centres[0].pose = pose(3, 3, i * 5.0 * M_PI / 180.0);
      s.advance(0.1 * i, &o, w.fn());
    }
    EXPECT_EQ(s.decide().kind, HypDecision::Accept) << s.decide().why;
  }
  {
    HypothesisSet s(p);   // two independent camera frames confirm the hypothesis: accepted without any motion
    World w;
    w.centres = {{pose(3, 3, 0), 0.01, 0.5}};
    s.advance(0.0, nullptr, w.fn());
    s.propose(prop(pose(3, 3, 0), kSrcGrid));
    for (int i = 1; i <= 5; ++i) {s.advance(0.1 * i, nullptr, w.fn());}
    EXPECT_EQ(s.decide().kind, HypDecision::Waiting);
    EXPECT_NE(s.decide().why.find("evidence too short"), std::string::npos) << s.decide().why;
    s.propose(prop(pose(3, 3, 0), kSrcCamera, 0.01, 1.0));
    EXPECT_EQ(s.decide().kind, HypDecision::Waiting);
    s.propose(prop(pose(3, 3, 0), kSrcCamera, 0.01, 1.6));
    EXPECT_EQ(s.decide().kind, HypDecision::Accept);
  }
}

TEST(HypothesisSet, StrictCeilingsAndMinimumScansApplyToTheBest)
{
  HypothesisSet s(params());
  World w;
  w.centres = {{pose(0, 0, 0), 0.07, 0.5}};   // survives (< 0.10) but fails the 0.05 acceptance ceiling
  s.advance(0.0, nullptr, w.fn());
  s.propose(prop(pose(0, 0, 0), kSrcGrid, 0.07));
  for (int i = 1; i <= 30; ++i) {s.advance(0.1 * i, nullptr, w.fn());}
  const auto d = s.decide();
  EXPECT_EQ(d.kind, HypDecision::Waiting);
  EXPECT_NE(d.why.find("strict ceilings"), std::string::npos) << d.why;
  HypothesisSet t(params());
  t.advance(0.0, nullptr, nullptr);
  t.propose(prop(pose(0, 0, 0), kSrcGrid, 0.01));
  EXPECT_NE(t.decide().why.find("too few scans"), std::string::npos);
}

TEST(HypothesisSet, DegenerateFitIsNotAcceptedUntilMotionBreaksIt)
{
  auto p = params();
  HypothesisSet s(p);
  World w;
  w.centres = {{pose(3, 3, 0), 0.01, /*flat*/ 0.002}};   // flat along the corridor axis
  Eigen::Isometry3d o = pose(0, 0, 0);
  s.advance(0.0, &o, w.fn());
  s.propose([&] {auto h = prop(pose(3, 3, 0), kSrcGrid); h.flat_delta = 0.002; return h;}());
  bool accepted = false;
  for (int i = 1; i <= 100; ++i) {   // walks 5 m along the flat axis: enough motion evidence, still degenerate
    o = pose(0.05 * i, 0, 0);
    w.centres[0].pose = pose(3 + 0.05 * i, 3, 0);
    s.advance(0.1 * i, &o, w.fn());
    const auto d = s.decide();
    accepted = accepted || d.kind == HypDecision::Accept;
    if (i > 30) {EXPECT_NE(d.why.find("degenerate"), std::string::npos) << d.why;}
  }
  EXPECT_FALSE(accepted);
  w.centres[0].flat = 0.05;   // a feature comes into view: the axis is constrained now
  w.centres[0].pose = pose(3 + 5.0, 3, 0);
  o = pose(5.05, 0, 0);
  s.advance(10.1, &o, w.fn());
  EXPECT_EQ(s.decide().kind, HypDecision::Accept) << s.decide().why;
}

TEST(HypothesisSet, ElapsedTimeNeverReleasesAFlatFitAndTwoCameraFramesDo)
{
  auto p = params();
  World w;
  w.centres = {{pose(3, 3, 0), 0.01, /*flat*/ 0.002}};
  // 60 s with no motion and no camera: the stationary rule is long satisfied, but a flat fit stays unresolved (it used to be
  // accepted with a warning after 30 s on elapsed time alone)
  HypothesisSet s(p);
  s.advance(0.0, nullptr, w.fn());
  s.propose([&] {auto h = prop(pose(3, 3, 0), kSrcGrid); h.flat_delta = 0.002; return h;}());
  HypDecision d;
  for (int i = 1; i <= 600; ++i) {
    s.advance(0.1 * i, nullptr, w.fn());
    d = s.decide();
    ASSERT_NE(d.kind, HypDecision::Accept) << "accepted a flat fit at t=" << 0.1 * i << ": " << d.why;
  }
  EXPECT_NE(d.why.find("degenerate"), std::string::npos) << d.why;
  EXPECT_NE(d.why.find("no independent evidence"), std::string::npos) << d.why;
  // one camera frame is not enough, a second distinct frame confirms it
  s.propose(prop(pose(3, 3, 0), kSrcCamera, 0.01, 61.0));
  EXPECT_EQ(s.decide().kind, HypDecision::Waiting) << s.decide().why;
  s.propose(prop(pose(3, 3, 0), kSrcCamera, 0.01, 61.1));   // same frame burst: not a new confirmation
  EXPECT_EQ(s.decide().kind, HypDecision::Waiting) << s.decide().why;
  s.propose(prop(pose(3, 3, 0), kSrcCamera, 0.01, 61.6));
  d = s.decide();
  EXPECT_EQ(d.kind, HypDecision::Accept) << d.why;
  EXPECT_NE(d.why.find("flat fit accepted on camera confirmation"), std::string::npos) << d.why;
  // motion alone does not release it either (the first test walks 5 m): a flat fit with a long walk and no camera keeps waiting,
  // and a non-flat scan later releases it through the normal check
  HypothesisSet t(p);
  Eigen::Isometry3d o = pose(0, 0, 0);
  t.advance(0.0, &o, w.fn());
  t.propose([&] {auto h = prop(pose(3, 3, 0), kSrcGrid); h.flat_delta = 0.002; return h;}());
  for (int i = 1; i <= 400; ++i) {   // 20 m along the flat axis over 40 s
    o = pose(0.05 * i, 0, 0);
    w.centres[0].pose = pose(3 + 0.05 * i, 3, 0);
    t.advance(0.1 * i, &o, w.fn());
    ASSERT_NE(t.decide().kind, HypDecision::Accept) << t.decide().why;
  }
  w.centres[0].flat = 0.05;
  w.centres[0].pose = pose(3 + 20.05, 3, 0);
  o = pose(20.05, 0, 0);
  t.advance(40.1, &o, w.fn());
  EXPECT_EQ(t.decide().kind, HypDecision::Accept) << t.decide().why;
}

TEST(HypothesisSet, OdometryIncrementsAreAppliedInEachHypothesesOwnBodyFrameAtNonZeroYaw)
{
  // refinement that leaves the pose alone, so the result is the pure propagation
  HypRefineFn keep = [](const Eigen::Isometry3d & q, double, double) {
    HypScore s;
    s.ok = true; s.pose = q; s.cost = 0.01; s.inlier = 0.97; s.flat_delta = 0.5;
    return s;
  };
  const double kYaw90 = M_PI / 2;
  // odom frame arbitrary (yaw 40 deg, far from the floor frame origin): only the body-frame increment matters
  const Eigen::Isometry3d O0 = pose(100, 50, 40.0 * M_PI / 180.0);
  HypothesisSet s(params());
  s.advance(0.0, &O0, keep);
  s.propose(prop(pose(2, 3, kYaw90), kSrcGrid));   // heading +y in the floor frame
  s.propose(prop(pose(10, 10, 0.0), kSrcGrid));    // heading +x
  ASSERT_EQ(s.aliveCount(), 2);
  // 1 m forward along the robot's own heading
  const Eigen::Isometry3d O1 = O0 * pose(1, 0, 0);
  s.advance(0.1, &O1, keep);
  ASSERT_EQ(s.aliveCount(), 2);
  EXPECT_NEAR(s.all()[0].pose.translation().x(), 2.0, 1e-9) << "yaw 90: forward is +y, not +x";
  EXPECT_NEAR(s.all()[0].pose.translation().y(), 4.0, 1e-9);
  EXPECT_NEAR(s.all()[1].pose.translation().x(), 11.0, 1e-9);
  EXPECT_NEAR(s.all()[1].pose.translation().y(), 10.0, 1e-9);
  // turn 90 deg left in place, then 1 m forward: the first hypothesis now heads -x (yaw 180), the second +y
  const Eigen::Isometry3d O2 = O1 * pose(0, 0, kYaw90);
  s.advance(0.2, &O2, keep);
  const Eigen::Isometry3d O3 = O2 * pose(1, 0, 0);
  s.advance(0.3, &O3, keep);
  ASSERT_EQ(s.aliveCount(), 2);
  EXPECT_NEAR(s.all()[0].pose.translation().x(), 1.0, 1e-9);
  EXPECT_NEAR(s.all()[0].pose.translation().y(), 4.0, 1e-9);
  EXPECT_NEAR(std::abs(std::atan2(s.all()[0].pose.linear()(1, 0), s.all()[0].pose.linear()(0, 0))), M_PI, 1e-9);
  EXPECT_NEAR(s.all()[1].pose.translation().x(), 11.0, 1e-9);
  EXPECT_NEAR(s.all()[1].pose.translation().y(), 11.0, 1e-9);
  EXPECT_NEAR(s.travel(), 2.0, 1e-9);
  EXPECT_NEAR(s.rotation(), kYaw90, 1e-9);
}

TEST(HypothesisSet, TwoCandidatesOfTheSameCameraFrameThatLaterMergeAreOneConfirmationNotTwo)
{
  auto p = params();
  World w;
  w.centres = {{pose(3.0, 3.0, 0), 0.01, /*flat*/ 0.002}, {pose(3.5, 3.0, 0), 0.01, 0.002}};
  HypothesisSet s(p);
  s.advance(0.0, nullptr, w.fn());
  // two candidates from ONE camera frame (stamp 10.0), 0.5 m apart: two hypotheses, one vote each
  s.propose([&] {auto h = prop(pose(3.0, 3.0, 0), kSrcCamera, 0.01, 10.0); h.flat_delta = 0.002; return h;}());
  s.propose([&] {auto h = prop(pose(3.5, 3.0, 0), kSrcCamera, 0.01, 10.0); h.flat_delta = 0.002; return h;}());
  ASSERT_EQ(s.aliveCount(), 2);
  EXPECT_EQ(s.all()[0].camera_votes, 1);
  EXPECT_EQ(s.all()[1].camera_votes, 1);
  // the scans pull both into the same basin: they merge. The votes are the same frame: still ONE confirmation
  w.centres = {{pose(3.25, 3.0, 0), 0.01, 0.002}};
  for (int i = 1; i <= 20; ++i) {s.advance(0.1 * i, nullptr, w.fn());}
  ASSERT_EQ(s.aliveCount(), 1);
  EXPECT_EQ(s.all()[0].camera_votes, 1) << "the same frame must not count twice after the merge";
  HypDecision d = s.decide();
  EXPECT_EQ(d.kind, HypDecision::Waiting) << "a flat fit confirmed by a single camera frame stays unresolved: " << d.why;
  EXPECT_NE(d.why.find("degenerate"), std::string::npos) << d.why;
  // a second, distinct frame confirms it
  s.propose(prop(pose(3.25, 3.0, 0), kSrcCamera, 0.01, 10.6));
  EXPECT_EQ(s.all()[0].camera_votes, 2);
  EXPECT_EQ(s.decide().kind, HypDecision::Accept) << s.decide().why;
  // candidates from different frames that merge keep both confirmations
  HypothesisSet t(p);
  World w2;
  w2.centres = {{pose(3.0, 3.0, 0), 0.01, 0.002}, {pose(3.5, 3.0, 0), 0.01, 0.002}};
  t.advance(0.0, nullptr, w2.fn());
  t.propose([&] {auto h = prop(pose(3.0, 3.0, 0), kSrcCamera, 0.01, 10.0); h.flat_delta = 0.002; return h;}());
  t.propose([&] {auto h = prop(pose(3.5, 3.0, 0), kSrcCamera, 0.01, 10.5); h.flat_delta = 0.002; return h;}());
  w2.centres = {{pose(3.25, 3.0, 0), 0.01, 0.002}};
  for (int i = 1; i <= 5; ++i) {t.advance(0.1 * i, nullptr, w2.fn());}
  ASSERT_EQ(t.aliveCount(), 1);
  EXPECT_EQ(t.all()[0].camera_votes, 2);
}

TEST(HypothesisSet, ResetClearsEverything)
{
  HypothesisSet s(params());
  s.advance(0.0, nullptr, nullptr);
  s.propose(prop(pose(1, 1, 0), kSrcGrid));
  s.reset();
  EXPECT_EQ(s.aliveCount(), 0);
  EXPECT_EQ(s.decide().kind, HypDecision::Empty);
  EXPECT_EQ(s.travel(), 0.0);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// Fix 2: marginal-acceptance hold (design: data/results/phase4/t11a_design/design.md section 2.3)

namespace
{
/// One hypothesis at (3, 3) whose per-scan fit (cost, inlier) the test scripts.
struct FitWorld
{
  double cost{0.047}, inlier{0.96};
  HypRefineFn fn()
  {
    return [this](const Eigen::Isometry3d & p, double, double) {
      HypScore s;
      s.ok = true; s.pose = p; s.cost = cost; s.inlier = inlier; s.flat_delta = 0.5;
      return s;
    };
  }
};

HypothesisParams marginalParams(bool enabled)
{
  HypothesisParams p = params();   // static evidence: 1.5 s and 10 scans
  p.marginal_enabled = enabled;
  return p;
}

HypProposal fitProp(double cost, double inlier)
{
  HypProposal h;
  h.pose = pose(3, 3, 0); h.source = kSrcGrid; h.cost = cost; h.inlier = inlier; h.flat_delta = 0.5;
  return h;
}

/// Starts a set with one stationary hypothesis of fit (cost, inlier); the robot stands still (odometry = identity).
struct MarginalRun
{
  HypothesisSet s;
  FitWorld w;
  Eigen::Isometry3d odom{pose(0, 0, 0)};
  int i{0};
  MarginalRun(bool enabled, double cost, double inlier)
  : s(marginalParams(enabled))
  {
    w.cost = cost; w.inlier = inlier;
    s.advance(0.0, &odom, w.fn());
    s.propose(fitProp(cost, inlier));
  }
  double stampNow() const {return 0.1 * i;}
  /// advance one scan (0.1 s) and decide
  HypDecision step()
  {
    ++i;
    s.advance(0.1 * i, &odom, w.fn());
    return s.decide();
  }
  /// scans until the first Accept (or max_scans); returns the scan index, -1 if none
  int untilAccept(int max_scans, HypDecision * out = nullptr)
  {
    for (int k = 0; k < max_scans; ++k) {
      const HypDecision d = step();
      if (d.kind == HypDecision::Accept) {
        if (out) {*out = d;}
        return i;
      }
    }
    return -1;
  }
};

bool anyNote(const std::vector<std::string> & notes, const std::string & part)
{
  for (const auto & n : notes) {if (n.find(part) != std::string::npos) {return true;}}
  return false;
}
}  // namespace

TEST(MarginalAccept, MarginalFitIsDeferredForExactlyTheHoldTimeWhileTheFitHolds)
{
  // the baseline (rule off) accepts this stationary look-alike (cost 0.047 / inlier 0.96) as soon as the stationary evidence is there
  MarginalRun base(false, 0.047, 0.96);
  const int i0 = base.untilAccept(100);
  ASSERT_GT(i0, 0);
  EXPECT_TRUE(base.s.takeNotes().empty()) << "the rule off: no notes, no behaviour change";

  MarginalRun m(true, 0.047, 0.96);
  HypDecision d;
  const int i1 = m.untilAccept(200, &d);
  ASSERT_GT(i1, 0);
  EXPECT_NEAR(m.stampNow() - base.stampNow(), 2.5, 1e-6) << "deferred by exactly marginal_hold_s from the moment the baseline would accept";
  EXPECT_EQ(i1 - i0, 25);
  EXPECT_TRUE(d.held_marginal);
  EXPECT_NE(d.why.find("accepted after its hold"), std::string::npos) << d.why;
  const auto notes = m.s.takeNotes();
  EXPECT_TRUE(anyNote(notes, "accept deferred (marginal fit cost 0.047 inlier 0.96): holding 2.5 s")) << (notes.empty() ? "" : notes[0]);
  EXPECT_TRUE(anyNote(notes, "accepted after hold (marginal fit cost 0.047 inlier 0.96 held 2.5 s)"));
  EXPECT_FALSE(anyNote(notes, "hold broken"));
  int deferred = 0;
  for (const auto & n : notes) {deferred += n.find("accept deferred") != std::string::npos ? 1 : 0;}
  EXPECT_EQ(deferred, 1) << "the deferral is logged once, not on every scan";
}

TEST(MarginalAccept, WhileDeferredTheDecisionIsWaitingWithTheHoldReason)
{
  MarginalRun m(true, 0.047, 0.96);
  MarginalRun base(false, 0.047, 0.96);
  const int i0 = base.untilAccept(100);
  ASSERT_GT(i0, 0);
  for (int k = 0; k < i0 - 1; ++k) {m.step();}
  const HypDecision a = m.step();   // the scan where the baseline accepts
  EXPECT_EQ(a.kind, HypDecision::Waiting);
  EXPECT_NE(a.why.find("marginal fit (cost 0.047 inlier 0.96) must hold for 2.5 s, held 0.0 s"), std::string::npos) << a.why;
  for (int k = 0; k < 10; ++k) {m.step();}
  const HypDecision b = m.step();
  EXPECT_EQ(b.kind, HypDecision::Waiting);
  EXPECT_NE(b.why.find("held 1.1 s"), std::string::npos) << b.why;
  EXPECT_EQ(b.best, a.best);
}

TEST(MarginalAccept, FitDegradingWithinTheHoldIsNeverAccepted)
{
  MarginalRun base(false, 0.049, 0.96);
  const int i0 = base.untilAccept(100);
  ASSERT_GT(i0, 0);
  MarginalRun m(true, 0.049, 0.96);
  for (int k = 0; k < i0 + 5; ++k) {EXPECT_NE(m.step().kind, HypDecision::Accept) << "scan " << m.i;}   // deferred, hold running for 0.5 s
  m.w.cost = 0.06;   // the look-alike stops matching as the robot moves on (0.049 -> 0.06): the window mean leaves the hold ceiling
  bool broken = false;
  for (int k = 0; k < 120; ++k) {
    const HypDecision d = m.step();
    ASSERT_NE(d.kind, HypDecision::Accept) << "scan " << m.i << ": " << d.why;
    for (const auto & n : m.s.takeNotes()) {broken = broken || n.find("accept hold broken") != std::string::npos;}
  }
  EXPECT_TRUE(broken) << "the broken hold is reported";
}

TEST(MarginalAccept, SingleBadScanOrInlierDipRestartsTheHold)
{
  for (int variant = 0; variant < 2; ++variant) {
    MarginalRun base(false, 0.045, 0.96);
    const int i0 = base.untilAccept(100);
    ASSERT_GT(i0, 0);
    MarginalRun m(true, 0.045, 0.96);
    for (int k = 0; k < i0 + 10; ++k) {EXPECT_NE(m.step().kind, HypDecision::Accept);}   // 1.0 s of the hold elapsed
    if (variant == 0) {m.w.cost = 0.09;} else {m.w.inlier = 0.85;}   // one scan: cost > 0.08 (still alive: keep ceiling 0.10) / inlier < 0.90
    EXPECT_NE(m.step().kind, HypDecision::Accept);
    EXPECT_TRUE(anyNote(m.s.takeNotes(), "accept hold broken")) << "variant " << variant;
    m.w.cost = 0.045; m.w.inlier = 0.96;
    int rearmed = -1, accepted = -1;
    for (int k = 0; k < 100 && accepted < 0; ++k) {
      const HypDecision d = m.step();
      if (rearmed < 0 && d.why.find("held 0.0 s") != std::string::npos) {rearmed = m.i;}
      if (d.kind == HypDecision::Accept) {accepted = m.i;}
    }
    ASSERT_GT(rearmed, 0) << "variant " << variant;
    ASSERT_GT(accepted, 0) << "variant " << variant;
    EXPECT_EQ(accepted - rearmed, 25) << "variant " << variant << ": the hold restarts from scratch (2.5 s from the re-arming)";
    EXPECT_GT(accepted - i0, 25 + 10);
  }
}

TEST(MarginalAccept, FitsOutsideTheBandAreAcceptedAtOnceExactlyAsBefore)
{
  struct Case {double cost, inlier; const char * what;};
  const Case cases[] = {
    {0.030, 0.96, "cost 0.030 is below the band"},
    {0.0399, 0.96, "cost 0.0399 is not above 0.040"},
    {0.047, 0.97, "inlier 0.97 is above the band"},
    {0.047, 0.966, "inlier 0.966 is above the band"},
    {0.012, 1.00, "a clean fit"},
  };
  for (const auto & c : cases) {
    MarginalRun base(false, c.cost, c.inlier);
    const int i0 = base.untilAccept(100);
    ASSERT_GT(i0, 0) << c.what;
    MarginalRun m(true, c.cost, c.inlier);
    HypDecision d;
    const int i1 = m.untilAccept(100, &d);
    EXPECT_EQ(i1, i0) << c.what;
    EXPECT_FALSE(d.held_marginal) << c.what;
    EXPECT_TRUE(m.s.takeNotes().empty()) << c.what;
  }
}

TEST(MarginalAccept, TheInlierLimitItselfIsInsideTheBand)
{
  MarginalRun m(true, 0.0401, 0.965);   // cost just above 0.040, inlier exactly at the limit: marginal
  MarginalRun base(false, 0.0401, 0.965);
  const int i0 = base.untilAccept(100);
  ASSERT_GT(i0, 0);
  EXPECT_EQ(m.untilAccept(200), i0 + 25);
}

TEST(MarginalAccept, AMarginalHoldAlsoAppliesWhenTheEvidenceIsMotion)
{
  auto p = marginalParams(true);
  p.static_s = 1000.0;   // motion evidence only
  HypothesisSet s(p);
  FitWorld w;
  w.cost = 0.047; w.inlier = 0.96;
  Eigen::Isometry3d o = pose(0, 0, 0);
  s.advance(0.0, &o, w.fn());
  s.propose(fitProp(0.047, 0.96));
  int accepted_at = -1;
  for (int i = 1; i <= 120 && accepted_at < 0; ++i) {
    o = pose(0.1 * i, 0, 0);   // 1 m/s: 1 m of travel after 1.0 s, and the fit keeps holding
    s.advance(0.1 * i, &o, w.fn());
    if (s.decide().kind == HypDecision::Accept) {accepted_at = i;}
  }
  ASSERT_GT(accepted_at, 0);
  EXPECT_GE(accepted_at, 10 + 25) << "motion evidence is there after 1 m (10 scans); the hold then needs 2.5 s more";
  EXPECT_LE(accepted_at, 11 + 25);
}

TEST(MarginalAccept, ResetClearsPendingNotes)
{
  MarginalRun m(true, 0.047, 0.96);
  for (int k = 0; k < 30; ++k) {m.step();}
  m.s.reset();
  EXPECT_TRUE(m.s.takeNotes().empty());
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
