#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <functional>
#include <random>

#include "storeyloc_floor_belief/floor_belief.hpp"
#include "storeyloc_floor_belief/threshold_floor.hpp"
#include "storeyloc_floor_belief/zones.hpp"

using namespace storeyloc;

namespace
{
constexpr double kP0 = 101325.0;
constexpr double kPaPerM = 12.0;
constexpr double kG = 9.8;  // simulator gravity

Zone stairsZone()
{
  Zone z;
  z.name = "stairs";
  z.kind = "stairs";
  z.floors = {0, 1, 2};
  z.polygon = {{-19.9, 1.6}, {-14.8, 1.6}, {-14.8, 3.6}, {-19.9, 3.6}};
  return z;
}
Zone elevatorZone()
{
  Zone z;
  z.name = "elev";
  z.kind = "elevator";
  z.floors = {0, 1, 2};
  z.polygon = {{-14.6, 1.6}, {-12.6, 1.6}, {-12.6, 3.6}, {-14.6, 3.6}};
  return z;
}

FloorBeliefParams baseParams(bool gated = true)
{
  FloorBeliefParams p;
  p.floor_heights = {0.0, 3.5, 7.0};
  p.use_zones = gated;
  p.zones = {stairsZone(), elevatorZone()};
  return p;
}

/// Smooth (cosine) ramp from h0 to h1 over [ts, ts+dur].
double ramp(double t, double ts, double dur, double h0, double h1)
{
  if (t <= ts) {return h0;}
  if (t >= ts + dur) {return h1;}
  const double s = (1.0 - std::cos(M_PI * (t - ts) / dur)) / 2.0;
  return h0 + (h1 - h0) * s;
}

struct Harness
{
  std::function<double(double)> height;                // true height of the sensor [m]
  std::function<std::array<double, 2>(double)> pos;    // true xy
  std::function<double(double)> drift = [](double) {return 0.0;};  // baro drift as height error [m]
  double noise_pa{1.0};
  double imu_noise{0.01};
  bool imu{true};
  bool tilted{false};
  unsigned seed{1};
  std::vector<double> floor_trace;   // floor sampled at 1 Hz
  std::vector<std::string> state_trace;
  std::function<double(double)> zloc;   // localizer z in the floor frame (NaN = no pose); unset = z unknown
  std::vector<double> t_fine;            // 10 Hz traces
  std::vector<std::string> state_fine, kind_fine;
  std::vector<int> floor_fine;
  std::vector<bool> moving_fine;

  void run(FloorBelief & fb, double T)
  {
    std::mt19937 rng(seed);
    std::normal_distribution<double> n01(0.0, 1.0);
    const double dt = 0.005;
    const double eps = 1e-3;
    long i = 0;
    for (double t = dt; t <= T; t += dt, ++i) {
      if (imu) {
        const double acc = (height(t + eps) - 2 * height(t) + height(t - eps)) / (eps * eps);
        double ax = imu_noise * n01(rng), ay = imu_noise * n01(rng), az = kG + acc + imu_noise * n01(rng);
        double qx = 0, qy = 0, qz = 0, qw = 1;
        if (tilted) {  // 30 deg roll: body z axis tilted, orientation valid
          const double r = 30.0 * M_PI / 180.0;
          qx = std::sin(r / 2); qw = std::cos(r / 2);
          const double ay_w = imu_noise * n01(rng), az_w = kG + acc;
          // body-frame specific force = R^T * world
          ax = 0; ay = std::sin(r) * az_w + std::cos(r) * ay_w; az = std::cos(r) * az_w - std::sin(r) * ay_w;
        }
        fb.onImu(t, ax, ay, az, qx, qy, qz, qw, true);
      }
      if (i % 10 == 0) {
        const double P = kP0 - kPaPerM * (height(t) + drift(t)) + noise_pa * n01(rng);
        fb.onPressure(t, P);
      }
      if (i % 20 == 0) {
        const auto p = pos(t);
        if (zloc) {fb.onPosition(t, p[0], p[1], -1, zloc(t));} else {fb.onPosition(t, p[0], p[1]);}
        t_fine.push_back(t);
        state_fine.push_back(fb.output().state);
        kind_fine.push_back(fb.output().kind);
        floor_fine.push_back(fb.output().floor);
        moving_fine.push_back(fb.output().moving);
      }
      if (i % 200 == 0) {
        floor_trace.push_back(fb.output().floor);
        state_trace.push_back(fb.output().state);
      }
    }
  }
};

std::array<double, 2> corridor(double) {return {0.0, 0.0};}
std::array<double, 2> onStairs(double) {return {-17.0, 2.6};}
std::array<double, 2> inElevator(double) {return {-13.6, 2.6};}

}  // namespace

TEST(Zones, ContainsAndMargin)
{
  const Zone z = stairsZone();
  EXPECT_TRUE(z.contains(-17.0, 2.6));
  EXPECT_FALSE(z.contains(-12.0, 2.6));
  EXPECT_TRUE(z.contains(-14.5, 2.6, 0.5));
  EXPECT_FALSE(z.contains(-14.0, 2.6, 0.5));
  EXPECT_EQ(Zone{}.contains(0, 0), false);
}

TEST(Zones, Destinations)
{
  Zone s = stairsZone();
  EXPECT_EQ(s.destinations(0), (std::vector<int>{1}));
  EXPECT_EQ(s.destinations(1), (std::vector<int>{0, 2}));
  Zone e = elevatorZone();
  EXPECT_EQ(e.destinations(0), (std::vector<int>{1, 2}));
  EXPECT_TRUE(e.destinations(5).empty());
}

TEST(Zones, LoadYaml)
{
  const std::string path = ::testing::TempDir() + "zones_test.yaml";
  {
    std::ofstream f(path);
    f << "zones:\n  - {name: a, kind: stairs, floors: [0, 1], polygon: [[0,0],[1,0],[1,1],[0,1]]}\n";
  }
  const auto z = loadZonesYaml(path);
  ASSERT_EQ(z.size(), 1u);
  EXPECT_EQ(z[0].kind, "stairs");
  EXPECT_TRUE(z[0].contains(0.5, 0.5));
  EXPECT_THROW(loadZonesYaml(path + ".missing"), std::runtime_error);
}

TEST(BaroReference, LinearHeight)
{
  BaroReference r(12.0, 1.0);
  for (int i = 0; i <= 20; ++i) {r.update(i * 0.05, 101325.0);}
  EXPECT_TRUE(r.ready());
  EXPECT_NEAR(r.height(101325.0 - 12.0 * 3.5), 3.5, 1e-9);
}

TEST(FloorBelief, StationaryStaysAndIsConfident)
{
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [](double) {return 0.0;};
  h.pos = corridor;
  h.run(fb, 120.0);
  EXPECT_EQ(fb.output().floor, 0);
  EXPECT_GT(fb.output().confidence, 0.999);
  EXPECT_NEAR(fb.output().height, 0.0, 0.05);
  EXPECT_EQ(fb.output().state, "on_floor");
  EXPECT_TRUE(fb.takeEvents().empty());
}

TEST(FloorBelief, InitialFloorOffsetsHeight)
{
  auto p = baseParams();
  p.initial_floor = 2;
  FloorBelief fb(p);
  Harness h;
  h.height = [](double) {return 0.0;};
  h.pos = corridor;
  h.run(fb, 30.0);
  EXPECT_EQ(fb.output().floor, 2);
  EXPECT_NEAR(fb.output().height, 7.0, 0.05);
}

TEST(FloorBelief, StairsClimbInZone)
{
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [](double t) {return ramp(t, 20.0, 25.0, 0.0, 3.5);};
  h.pos = [](double t) {return t < 18.0 ? std::array<double, 2>{-5.0, 0.0} : onStairs(t);};
  h.run(fb, 80.0);
  const auto ev = fb.takeEvents();
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].from, 0);
  EXPECT_EQ(ev[0].to, 1);
  EXPECT_EQ(ev[0].kind, "stairs");
  EXPECT_GT(ev[0].t, 40.0);   // not before the climb is (nearly) finished
  EXPECT_LT(ev[0].t, 52.0);   // and within a few seconds of it
  EXPECT_EQ(fb.output().floor, 1);
  EXPECT_GT(fb.output().confidence, 0.99);
  // while climbing the state is "transitioning" and the committed floor is still the origin
  EXPECT_EQ(h.state_trace[30], "transitioning");
  EXPECT_EQ(h.floor_trace[30], 0);
}

TEST(FloorBelief, ElevatorRideSkipsMiddleFloor)
{
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [](double t) {return ramp(t, 20.0, 14.0, 0.0, 7.0);};  // peak ~0.79 m/s, passes floor 1
  h.pos = inElevator;
  h.run(fb, 70.0);
  const auto ev = fb.takeEvents();
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].from, 0);
  EXPECT_EQ(ev[0].to, 2);
  EXPECT_EQ(ev[0].kind, "elevator");
  EXPECT_EQ(fb.output().floor, 2);
}

TEST(FloorBelief, ElevatorRoundTrip)
{
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [](double t) {return ramp(t, 60.0, 14.0, ramp(t, 20.0, 14.0, 0.0, 7.0), 0.0);};
  h.pos = inElevator;
  h.run(fb, 110.0);
  const auto ev = fb.takeEvents();
  ASSERT_EQ(ev.size(), 2u);
  EXPECT_EQ(ev[1].to, 0);
  EXPECT_EQ(fb.output().floor, 0);
}

TEST(FloorBelief, GatedIgnoresClimbOutsideZones)
{
  // Same climb as StairsClimbInZone but the robot position is never in a zone.
  FloorBelief gated(baseParams(true));
  FloorBelief free(baseParams(false));
  Harness h1, h2;
  for (Harness * h : {&h1, &h2}) {
    h->height = [](double t) {return ramp(t, 20.0, 25.0, 0.0, 3.5);};
    h->pos = corridor;
  }
  h1.run(gated, 100.0);
  h2.run(free, 100.0);
  EXPECT_EQ(gated.output().floor, 0);
  EXPECT_TRUE(gated.takeEvents().empty());
  EXPECT_EQ(free.output().floor, 1);  // ungated baseline follows the barometer
}

TEST(Zones, LoadYamlFrame)
{
  const std::string path = ::testing::TempDir() + "zones_frame_test.yaml";
  {
    std::ofstream f(path);
    f << "zones:\n  - {name: a, kind: stairs, floors: [0, 1], frame: 1, polygon: [[0,0],[1,0],[1,1],[0,1]]}\n"
      << "  - {name: b, kind: elevator, floors: [0, 2], polygon: [[0,0],[1,0],[1,1],[0,1]]}\n";
  }
  const auto z = loadZonesYaml(path);
  ASSERT_EQ(z.size(), 2u);
  EXPECT_EQ(z[0].frame, 1);
  EXPECT_EQ(z[1].frame, -1);
}

TEST(FloorBelief, PerFloorFrameZoneOnlyAppliesToItsFrame)
{
  // The stairs zone is only valid in floor 1's frame: a position reported in floor 0's frame at the same
  // xy must not open the gate, the same position reported in floor 1's frame must.
  auto run = [](int frame) {
    FloorBeliefParams p = baseParams();
    p.zones.resize(1);
    p.zones[0].frame = 1;
    FloorBelief fb(p);
    Harness h;
    h.height = [](double t) {return ramp(t, 20.0, 25.0, 0.0, 3.5);};
    // Drive the harness manually so positions can carry a frame.
    std::mt19937 rng(1);
    std::normal_distribution<double> n01(0.0, 1.0);
    long i = 0;
    for (double t = 0.005; t <= 80.0; t += 0.005, ++i) {
      const double eps = 1e-3;
      const double acc = (h.height(t + eps) - 2 * h.height(t) + h.height(t - eps)) / (eps * eps);
      fb.onImu(t, 0.01 * n01(rng), 0.01 * n01(rng), kG + acc + 0.01 * n01(rng), 0, 0, 0, 1, true);
      if (i % 10 == 0) {fb.onPressure(t, kP0 - kPaPerM * h.height(t) + n01(rng));}
      if (i % 20 == 0) {fb.onPosition(t, -17.0, 2.6, frame);}
    }
    return fb.output().floor;
  };
  EXPECT_EQ(run(0), 0);
  EXPECT_EQ(run(1), 1);
}

TEST(FloorBelief, SlowDriftAbsorbedByAnchoring)
{
  // 0.1 m of drift per 100 s while standing still: bias anchoring tracks it, nobody flips.
  for (bool gated : {true, false}) {
    FloorBelief fb(baseParams(gated));
    Harness h;
    h.height = [](double) {return 0.0;};
    h.drift = [](double t) {return 0.001 * t;};
    h.pos = corridor;
    h.run(fb, 1800.0);
    EXPECT_EQ(fb.output().floor, 0) << "gated=" << gated;
    EXPECT_TRUE(fb.takeEvents().empty());
    EXPECT_NEAR(fb.output().height, 0.0, 0.3);
    EXPECT_NEAR(fb.output().baro_bias, 1.8, 0.4);  // the bias estimate follows the drift
  }
}

TEST(FloorBelief, FastDriftFlipsUngatedButNotGated)
{
  // 0.02 m/s (~0.24 Pa/s) of drift, 6 m over 300 s: faster than the anchoring can follow.
  FloorBelief gated(baseParams(true));
  FloorBelief free(baseParams(false));
  Harness h1, h2;
  for (Harness * h : {&h1, &h2}) {
    h->height = [](double) {return 0.0;};
    h->drift = [](double t) {return 0.02 * t;};
    h->pos = corridor;
  }
  h1.run(gated, 300.0);
  h2.run(free, 300.0);
  EXPECT_EQ(gated.output().floor, 0);
  EXPECT_TRUE(gated.takeEvents().empty());
  EXPECT_GE(free.takeEvents().size(), 1u);
  EXPECT_NE(free.output().floor, 0);
}

TEST(FloorBelief, DriftBeforeRideIsCancelledByDepartureOffset)
{
  // ~1.8 m of accumulated drift at departure (> transition band and > anchoring limit): the ride is
  // judged relative to the departure height, so the destination is still found.
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [](double t) {return ramp(t, 120.0, 14.0, 0.0, 7.0);};
  h.drift = [](double t) {return 0.015 * t;};
  h.pos = [](double t) {return t < 110.0 ? std::array<double, 2>{0.0, 0.0} : inElevator(t);};
  h.run(fb, 170.0);
  const auto ev = fb.takeEvents();
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].to, 2);
  EXPECT_EQ(fb.output().floor, 2);
}

namespace
{
bool anyTransitioning(const Harness & h, size_t from_s, size_t to_s)
{
  for (size_t i = from_s; i <= to_s && i < h.state_trace.size(); ++i) {
    if (h.state_trace[i] == "transitioning") {return true;}
  }
  return false;
}
}  // namespace

TEST(FloorBelief, SlowDriftRampInZoneIsNotARide)
{
  // 0.4 m of barometer drift over 6 s (0.067 m/s: above the velocity threshold) while standing in the elevator zone:
  // not enough height change (< enter_min_rise_m) => never "transitioning", so nothing would gate the scans.
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [](double) {return 0.0;};
  h.drift = [](double t) {return -ramp(t, 20.0, 6.0, 0.0, 0.4);};
  h.pos = inElevator;
  h.run(fb, 60.0);
  EXPECT_FALSE(anyTransitioning(h, 0, 59));
  EXPECT_TRUE(fb.takeEvents().empty());
  EXPECT_EQ(fb.output().floor, 0);
}

TEST(FloorBelief, SimulatedBaroStepAndOuDriftInZoneIsNotARide)
{
  // The injected drift of the s07_drift recording: a 6 Pa (0.5 m) step ramped in over 10 s, on top of a slow wander
  // (here a 0.12 m / 40 s sinusoid), robot standing in the elevator zone for 120 s.
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [](double) {return 0.0;};
  h.drift = [](double t) {return -ramp(t, 20.0, 10.0, 0.0, 0.5) + 0.12 * std::sin(2.0 * M_PI * t / 40.0);};
  h.pos = inElevator;
  h.run(fb, 120.0);
  EXPECT_FALSE(anyTransitioning(h, 0, 119));
  EXPECT_TRUE(fb.takeEvents().empty());
}

TEST(FloorBelief, RealRideStillDetectedQuickly)
{
  // Elevator ride 0 -> 3.5 m over 8 s starting at t = 20: "transitioning" must be reported within ~3 s of the start
  // (cosine ramp: the first 0.5 m takes ~2 s).
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [](double t) {return ramp(t, 20.0, 8.0, 0.0, 3.5);};
  h.pos = inElevator;
  h.run(fb, 50.0);
  EXPECT_FALSE(anyTransitioning(h, 0, 19));
  EXPECT_TRUE(anyTransitioning(h, 20, 23));
  EXPECT_EQ(h.state_trace[24], "transitioning");
  const auto ev = fb.takeEvents();
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].kind, "elevator");
  EXPECT_EQ(h.state_trace[45], "on_floor");
}

TEST(FloorBelief, RefractoryAfterArrivalRaisesTheBar)
{
  // After a committed arrival (~29 s), an apparent 0.8 m rise at 33 s (above the normal 0.5 m bar, below the 1.0 m
  // refractory bar) does not start a new episode. With the refractory switched off the same signal does; and the same
  // rise at 80 s (refractory over) does.
  auto make = [](double rise_t0) {
    Harness h;
    h.height = [](double t) {return ramp(t, 20.0, 8.0, 0.0, 3.5);};
    h.drift = [rise_t0](double t) {return ramp(t, rise_t0, 4.0, 0.0, 0.8);};
    h.pos = inElevator;
    return h;
  };
  {
    FloorBelief fb(baseParams());
    Harness h = make(33.0);
    h.run(fb, 60.0);
    ASSERT_EQ(fb.takeEvents().size(), 1u);
    EXPECT_FALSE(anyTransitioning(h, 31, 38));   // refractory: commit ~29 s + 10 s
  }
  {
    auto p = baseParams();
    p.refractory_s = 0.0;
    FloorBelief fb(p);
    Harness h = make(33.0);
    h.run(fb, 60.0);
    EXPECT_TRUE(anyTransitioning(h, 33, 45));
  }
  {
    FloorBelief fb(baseParams());
    Harness h = make(80.0);
    h.run(fb, 110.0);
    EXPECT_TRUE(anyTransitioning(h, 80, 90));
  }
}

TEST(FloorBelief, StaircaseGaitWithVelocityDipsIsOneEpisodeAndCommitsAtTheTop)
{
  // Stair climbing at 0.12 m/s mean with a 1.2 s gait whose speed dips to zero every cycle: the evidence rule must
  // survive the dips (one episode, kind stairs) and the floor must be committed only once the top is reached.
  FloorBelief fb(baseParams());
  Harness h;
  const double w = 2.0 * M_PI / 1.2;
  const double t_top = 20.0 + 3.5 / 0.12;
  h.height = [w, t_top](double t) {
      const double u = std::min(std::max(t - 20.0, 0.0), t_top - 20.0);
      return 0.12 * u + 0.12 * std::sin(w * u) / w;
    };
  h.pos = onStairs;
  h.run(fb, t_top + 20.0);
  EXPECT_TRUE(anyTransitioning(h, 20, 32));
  const auto ev = fb.takeEvents();
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].kind, "stairs");
  EXPECT_EQ(ev[0].to, 1);
  EXPECT_GT(ev[0].t, t_top - 3.0) << "no commit while still climbing";
  EXPECT_FALSE(anyTransitioning(h, static_cast<size_t>(t_top) + 8, static_cast<size_t>(t_top) + 19));
}

TEST(FloorBelief, ElevatorCreepingArrivalCommitsWithoutWaitingForTheTail)
{
  // The cabin overshoots the floor by 0.2 m and then settles slowly (creeping at < 0.15 m/s for ~8 s). The floor
  // is committed as soon as the cabin is within 0.25 m of it and creeping; without the arrival rule the commit waits
  // until the creep has stopped.
  auto make = []() {
    Harness h;
    h.height = [](double t) {
        return ramp(t, 20.0, 8.0, 0.0, 3.7) - (t > 28.0 ? 0.2 * (1.0 - std::exp(-(t - 28.0) / 3.0)) : 0.0);
      };
    h.pos = inElevator;
    return h;
  };
  double t_arrive = 0.0, t_wait = 0.0;
  for (int k = 0; k < 2; ++k) {
    auto p = baseParams();
    if (k == 1) {p.arrive_speed = 0.0;}
    FloorBelief fb(p);
    Harness h = make();
    h.run(fb, 60.0);
    const auto ev = fb.takeEvents();
    ASSERT_EQ(ev.size(), 1u) << "k=" << k;
    EXPECT_EQ(ev[0].to, 1);
    (k == 0 ? t_arrive : t_wait) = ev[0].t;
    // the tail of the ride must not leave a "transitioning" state behind after the commit
    EXPECT_EQ(h.state_trace[55], "on_floor");
  }
  EXPECT_LT(t_arrive, t_wait);
  EXPECT_LT(t_arrive, 30.0);
}

TEST(FloorBelief, NoiseRobustness)
{
  // 4x the nominal pressure noise and 10x IMU noise; the filter is told the true level only via
  // baro_sigma_pa, but even at the nominal setting it must not flip when stationary.
  auto p = baseParams(false);  // worst case: ungated
  FloorBelief fb(p);
  Harness h;
  h.height = [](double) {return 0.0;};
  h.pos = corridor;
  h.noise_pa = 4.0;
  h.imu_noise = 0.1;
  h.run(fb, 600.0);
  EXPECT_EQ(fb.output().floor, 0);
  EXPECT_TRUE(fb.takeEvents().empty());

  // and a climb still gets detected
  FloorBelief fb2(baseParams());
  Harness h2;
  h2.height = [](double t) {return ramp(t, 20.0, 25.0, 0.0, 3.5);};
  h2.pos = onStairs;
  h2.noise_pa = 4.0;
  h2.imu_noise = 0.1;
  h2.run(fb2, 90.0);
  EXPECT_EQ(fb2.output().floor, 1);
}

TEST(FloorBelief, BaroOnlyWithoutImu)
{
  FloorBelief fb(baseParams());
  Harness h;
  h.imu = false;
  h.height = [](double t) {return ramp(t, 20.0, 25.0, 0.0, 3.5);};
  h.pos = onStairs;
  h.run(fb, 90.0);
  EXPECT_EQ(fb.output().floor, 1);
}

TEST(FloorBelief, TiltedImuGravityRemoval)
{
  FloorBelief fb(baseParams());
  Harness h;
  h.tilted = true;
  h.height = [](double t) {return ramp(t, 20.0, 14.0, 0.0, 7.0);};
  h.pos = inElevator;
  h.run(fb, 70.0);
  EXPECT_EQ(fb.output().floor, 2);
  EXPECT_NEAR(fb.output().height, 7.0, 0.1);
}

TEST(FloorBelief, VerticalVelocityEstimate)
{
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [](double t) {return ramp(t, 20.0, 14.0, 0.0, 7.0);};
  h.pos = inElevator;
  h.run(fb, 27.0);  // peak velocity at t=27: 0.5*pi*7/14 = 0.785
  EXPECT_NEAR(fb.output().vertical_velocity, 0.785, 0.1);
}

TEST(FloorBelief, KindUnknownWhenUngated)
{
  FloorBelief fb(baseParams(false));
  Harness h;
  h.height = [](double t) {return ramp(t, 20.0, 25.0, 0.0, 3.5);};
  h.pos = onStairs;
  h.run(fb, 80.0);
  const auto ev = fb.takeEvents();
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].kind, "unknown");
}

TEST(Threshold, ClimbsAndHysteresis)
{
  ThresholdParams tp;
  ThresholdFloor tf(tp);
  std::mt19937 rng(3);
  std::normal_distribution<double> n01(0.0, 1.0);
  int flips = 0;
  int last = 0;
  // hover around 1.9 m (inside the dead zone between floors): must stay on floor 0
  for (int i = 0; i < 4000; ++i) {
    const double t = i * 0.05;
    const double h = i < 40 ? 0.0 : 1.9;
    tf.onPressure(t, kP0 - kPaPerM * h + n01(rng));
    if (tf.output().floor != last) {++flips; last = tf.output().floor;}
  }
  EXPECT_EQ(tf.output().floor, 0);
  EXPECT_EQ(flips, 0);
  // now go to floor 1
  for (int i = 4000; i < 4400; ++i) {
    tf.onPressure(i * 0.05, kP0 - kPaPerM * 3.5 + n01(rng));
  }
  EXPECT_EQ(tf.output().floor, 1);
  EXPECT_EQ(tf.takeEvents().size(), 1u);
}

// ---------------------------------------------------------------------------------------------------------------------
// Round-2 robustness tests (drift, stairs evidence from the localizer z, IMU stop detection, kind resolution)
namespace
{
/// Constant-speed stairs profile (1 s ramp-up, 1 s ramp-down), from h0 to h1 starting at t0.
double stairsH(double t, double t0, double h0, double h1, double v = 0.09)
{
  const double D = std::abs(h1 - h0), sg = h1 > h0 ? 1.0 : -1.0;
  const double T = D / v + 1.0;       // total time
  if (t <= t0) {return h0;}
  const double s = t - t0;
  double d;
  if (s >= T) {d = D;}
  else if (s < 1.0) {d = 0.5 * v * s * s;}
  else if (s > T - 1.0) {const double r = T - s; d = D - 0.5 * v * r * r;}
  else {d = 0.5 * v + v * (s - 1.0);}
  return h0 + sg * d;
}
double firstTransitioning(const Harness & h, double after = 0.0)
{
  for (size_t i = 0; i < h.t_fine.size(); ++i) {if (h.t_fine[i] > after && h.state_fine[i] == "transitioning") {return h.t_fine[i];}}
  return -1.0;
}
std::array<double, 2> walkInStairs(double t)
{
  // walking about inside the stairs zone (fresh position every sample)
  return {-17.0 + 1.5 * std::sin(0.4 * t), 2.6 + 0.3 * std::sin(0.9 * t)};
}
}  // namespace

TEST(FloorBeliefRound2, StairsDescentIsDetectedEarlyFromLocalizerZ)
{
  const double t0 = 40.0;
  auto make = [&](bool with_z) {
    auto p = baseParams();
    p.initial_floor = 1;
    auto fb = std::make_unique<FloorBelief>(p);
    Harness h;
    h.seed = 3;
    h.height = [&](double t) {return stairsH(t, t0, 3.5, 0.0);};
    h.drift = [](double t) {return 0.5 * std::sin(2.0 * M_PI * t / 60.0);};   // |rate| up to 0.05 m/s: as large as the climb
    h.pos = walkInStairs;
    if (with_z) {
      std::mt19937 g(9);
      std::normal_distribution<double> n(0.0, 0.015);
      h.zloc = [&, g](double t) mutable {
        if (t > t0 + 15.0) {return std::nan("");}   // scans gated by then: no poses
        return stairsH(t, t0, 3.5, 0.0) - 3.5 + n(g);
      };
    }
    h.run(*fb, 100.0);
    return std::make_pair(std::move(fb), h);
  };
  auto [fb_z, hz] = make(true);
  auto [fb_b, hb] = make(false);
  const double tz = firstTransitioning(hz, 20.0), tb = firstTransitioning(hb, 20.0);
  ASSERT_GT(tz, 0.0);
  EXPECT_LT(tz - t0, 3.5) << "localizer z departing by 0.10 m (+0.5 s confirmation) at 0.09 m/s";
  ASSERT_GT(tb, 0.0);
  EXPECT_GT(tb - t0, 5.5) << "the barometer alone needs a 0.5 m rise (drift makes it unusable sooner)";
  EXPECT_LT(tz, tb - 3.0);
  // the evidence-started episode is a stairs episode and ends with the right commit at the bottom
  EXPECT_EQ(hz.kind_fine[static_cast<size_t>((tz + 1.0) * 10.0)], "stairs");
  const auto ev = fb_z->takeEvents();
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].to, 0);
  EXPECT_EQ(ev[0].kind, "stairs");
  EXPECT_EQ(fb_z->output().floor, 0);
}

TEST(FloorBeliefRound2, FlatWalkingInAStairsZoneWithZWanderAndDriftNeverTriggers)
{
  auto p = baseParams();
  FloorBelief fb(p);
  Harness h;
  std::mt19937 g(4);
  std::normal_distribution<double> n(0.0, 0.015);
  h.height = [](double) {return 0.0;};
  h.drift = [](double t) {return 0.4 * std::sin(2.0 * M_PI * t / 90.0);};
  h.pos = walkInStairs;
  h.zloc = [&](double t) {return 0.035 * std::sin(2.0 * M_PI * t / 7.0) + n(g);};   // the localizer's z wanders by ~7 cm p-p
  h.run(fb, 300.0);
  EXPECT_EQ(firstTransitioning(h), -1.0);
  EXPECT_TRUE(fb.takeEvents().empty());
}

TEST(FloorBeliefRound2, ZEvidenceNeedsTheBarometerToAgree)
{
  // The localizer z wanders by 0.2 m (next to the staircase mouth on flat floor) while the barometer is flat: no episode.
  {
    FloorBelief fb(baseParams());
    Harness h;
    h.height = [](double) {return 0.0;};
    h.pos = walkInStairs;
    h.zloc = [](double t) {return ramp(t, 30.0, 6.0, 0.0, -0.2);};
    h.run(fb, 90.0);
    EXPECT_EQ(firstTransitioning(h), -1.0) << "flat barometer";
  }
  // ... and an opposing barometer (+0.44 m, below the 0.5 m ride bar) while z goes down
  {
    FloorBelief fb(baseParams());
    Harness h;
    h.height = [](double) {return 0.0;};
    h.drift = [](double t) {return ramp(t, 26.0, 10.0, 0.0, 0.44);};
    h.pos = walkInStairs;
    h.zloc = [](double t) {return ramp(t, 30.0, 6.0, 0.0, -0.3);};
    h.run(fb, 90.0);
    EXPECT_EQ(firstTransitioning(h), -1.0) << "opposing barometer";
  }
}

TEST(FloorBeliefRound2, ZEvidenceWithTooLittleBarometricRiseIsAbortedAfterTheHold)
{
  // z and the barometer both go down by 0.15 m only (a half-hearted step onto the staircase, then back flat): the episode
  // starts (both agree) but the barometric rise stays below zev_min_rise_m, so it is aborted at the end of the hold.
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [](double t) {return ramp(t, 30.0, 4.0, 0.0, -0.15);};
  h.pos = walkInStairs;
  h.zloc = [](double t) {return ramp(t, 30.0, 4.0, 0.0, -0.15 - 0.1);};   // the localizer z sees a little more than the baro
  h.run(fb, 90.0);
  const double ts = firstTransitioning(h, 20.0);
  ASSERT_GT(ts, 0.0);
  EXPECT_LT(ts, 37.0);
  double te = -1.0;
  for (size_t i = 0; i < h.t_fine.size(); ++i) {if (h.t_fine[i] > ts && h.state_fine[i] == "on_floor") {te = h.t_fine[i]; break;}}
  ASSERT_GT(te, 0.0) << "aborted";
  EXPECT_LT(te - ts, 20.0);
  EXPECT_GT(te - ts, 11.0) << "held for zev_hold_s";
  EXPECT_TRUE(fb.takeEvents().empty());
  EXPECT_EQ(fb.output().floor, 0);
  EXPECT_EQ(fb.output().state, "on_floor");
}

TEST(FloorBeliefRound2, LargeDriftOutsideZonesIsAnchoredAndNeverTransitions)
{
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [](double) {return 0.0;};
  // a fast 0.9 m step (0.09 m/s: passes the 0.5 m / 6 s ride test) and then a slow rise to 1.7 m: far beyond the old caps
  h.drift = [](double t) {return ramp(t, 50.0, 10.0, 0.0, 0.9) + ramp(t, 100.0, 150.0, 0.0, 0.8);};
  h.pos = corridor;
  h.run(fb, 500.0);
  for (size_t i = 0; i < h.t_fine.size(); ++i) {
    ASSERT_EQ(h.state_fine[i], "on_floor") << "t=" << h.t_fine[i];
    ASSERT_FALSE(h.moving_fine[i]) << "t=" << h.t_fine[i];
  }
  EXPECT_TRUE(fb.takeEvents().empty());
  EXPECT_EQ(fb.output().floor, 0);
  EXPECT_NEAR(fb.output().height, 0.0, 0.3) << "the bias estimate follows the drift";
  EXPECT_NEAR(fb.output().baro_bias, 1.7, 0.3);
}

TEST(FloorBeliefRound2, DriftInsideAnElevatorZoneWithoutVerticalMotionDoesNotLatchTransitioning)
{
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [](double) {return 0.0;};
  h.drift = [](double t) {return ramp(t, 20.0, 100.0, 0.0, 1.4);};   // beyond transition_far_band for the last 40 s
  h.pos = [](double t) {return std::array<double, 2>{-13.6 + 0.4 * std::sin(0.3 * t), 2.6};};
  h.run(fb, 220.0);
  EXPECT_EQ(firstTransitioning(h), -1.0);
  EXPECT_TRUE(fb.takeEvents().empty());
  EXPECT_EQ(fb.output().floor, 0);
}

TEST(FloorBeliefRound2, ElevatorArrivalUnderDriftCommitsWithinTwoSecondsOfTheStop)
{
  const double t0 = 30.0, dur = 10.0;
  FloorBelief fb(baseParams());
  Harness h;
  h.height = [&](double t) {return ramp(t, t0, dur, 0.0, 7.0);};
  h.drift = [&](double t) {return t < t0 ? 0.0 : 0.06 * (t - t0);};    // 0.06 m/s: keeps a baro |vz| above the release threshold
  h.pos = inElevator;
  h.run(fb, 70.0);
  const auto ev = fb.takeEvents();
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].to, 2);
  EXPECT_EQ(ev[0].kind, "elevator");
  EXPECT_LT(ev[0].t, t0 + dur + 2.0);
  EXPECT_GT(ev[0].t, t0 + dur - 2.5);
  EXPECT_EQ(fb.output().floor, 2);
}

TEST(FloorBeliefRound2, ElevatorPassingAnIntermediateFloorWithoutStoppingNeverCommitsThere)
{
  for (double drift_rate : {0.0, 0.04, -0.04}) {
    FloorBelief fb(baseParams());
    Harness h;
    h.height = [](double t) {return ramp(t, 30.0, 10.0, 0.0, 7.0);};   // ~1.1 m/s through floor 1 (3.5 m) at t = 35
    h.drift = [&](double t) {return t < 30.0 ? 0.0 : drift_rate * (t - 30.0);};
    h.pos = inElevator;
    h.run(fb, 60.0);
    const auto ev = fb.takeEvents();
    ASSERT_EQ(ev.size(), 1u) << "drift rate " << drift_rate;
    EXPECT_EQ(ev[0].from, 0);
    EXPECT_EQ(ev[0].to, 2);
    for (size_t i = 0; i < h.floor_fine.size(); ++i) {
      ASSERT_NE(h.floor_fine[i], 1) << "intermediate floor committed at t=" << h.t_fine[i] << " (drift " << drift_rate << ")";
    }
  }
}

TEST(FloorBeliefRound2, OverlappingZonesKindFollowsTheWalkingSpeed)
{
  auto run = [](bool walking) {
    auto p = baseParams();
    Zone st = stairsZone();
    st.polygon = {{-20.0, 1.6}, {-10.0, 1.6}, {-10.0, 3.6}, {-20.0, 3.6}};
    Zone el = elevatorZone();
    el.polygon = {{-16.0, 1.6}, {-12.0, 1.6}, {-12.0, 3.6}, {-16.0, 3.6}};
    p.zones = {st, el};
    FloorBelief fb(p);
    Harness h;
    h.height = [](double t) {return stairsH(t, 20.0, 0.0, 3.5, 0.12);};   // slow rise: only the barometric slow path can see it
    h.pos = [walking](double t) {
      const double x = walking ? -15.5 + 0.45 * std::max(0.0, t - 18.0) : -14.0;
      return std::array<double, 2>{std::min(x, -12.2), 2.6};
    };
    h.run(fb, 45.0);
    for (size_t i = 0; i < h.t_fine.size(); ++i) {
      if (h.kind_fine[i] != "none" && h.kind_fine[i] != "unknown") {return h.kind_fine[i];}
    }
    return std::string("none");
  };
  EXPECT_EQ(run(true), "stairs") << "walking in the overlap of the stairs and elevator zones";
  EXPECT_EQ(run(false), "elevator") << "standing in the overlap";
}

// --- cold start: the initial floor from absolute pressure vs per-floor mapping references -------------------------------------
TEST(ColdStart, FloorFromPressureNearestReference)
{
  const std::vector<double> ref = {kP0, kP0 - 42.0, kP0 - 84.0};
  double m = 0;
  EXPECT_EQ(floorFromPressure(ref, kP0 + 3.0, &m), 0);
  EXPECT_NEAR(m, 45.0 - 3.0, 1e-9);   // nearest 3 Pa (floor 0), second nearest 45 Pa (floor 1)
  EXPECT_EQ(floorFromPressure(ref, kP0 - 41.0), 1);
  EXPECT_EQ(floorFromPressure(ref, kP0 - 100.0), 2);
  EXPECT_EQ(floorFromPressure({}, 1.0), -1);
  // the decision flips at the midpoint between two references
  EXPECT_EQ(floorFromPressure(ref, kP0 - 20.9), 0);
  EXPECT_EQ(floorFromPressure(ref, kP0 - 21.1), 1);
}

TEST(ColdStart, InitialFloorFromPressureForEveryFloor)
{
  for (int f = 0; f < 3; ++f) {
    auto p = baseParams();
    p.initial_floor = -1;
    p.floor_ref_pressure_pa = {kP0, kP0 - 42.0, kP0 - 84.0};
    FloorBelief fb(p);
    EXPECT_FALSE(fb.floorKnown());
    EXPECT_EQ(fb.output().floor, -1);
    Harness h;
    h.height = [f](double) {return 3.5 * f;};
    h.pos = [](double) {return std::array<double, 2>{0.0, 0.0};};
    h.run(fb, 0.5);   // reference window (1 s) not complete yet
    EXPECT_FALSE(fb.floorKnown());
    EXPECT_EQ(fb.output().floor, -1);
    Harness h2 = h;
    h2.run(fb, 5.0);
    EXPECT_TRUE(fb.floorKnown());
    EXPECT_EQ(fb.output().floor, f);
    EXPECT_NEAR(fb.output().probabilities[f], 1.0, 1e-9);
    EXPECT_GT(fb.coldStartMarginPa(), 38.0);
  }
}

TEST(ColdStart, ToleratesBarometerOffsetBelowHalfFloorSpacing)
{
  // the mapping-time reference is off by +15 Pa (weather): floor 1 still resolves; an offset above 21 Pa would not
  auto p = baseParams();
  p.initial_floor = -1;
  p.floor_ref_pressure_pa = {kP0 + 15.0, kP0 - 42.0 + 15.0, kP0 - 84.0 + 15.0};
  FloorBelief fb(p);
  Harness h;
  h.height = [](double) {return 3.5;};
  h.pos = [](double) {return std::array<double, 2>{0.0, 0.0};};
  h.run(fb, 5.0);
  EXPECT_EQ(fb.output().floor, 1);
}

TEST(ColdStart, ThenTracksFloorChangesLikeAGivenInitialFloor)
{
  auto p = baseParams();
  p.initial_floor = -1;
  p.floor_ref_pressure_pa = {kP0, kP0 - 42.0, kP0 - 84.0};
  FloorBelief fb(p);
  Harness h;
  h.height = [](double t) {return ramp(t, 20.0, 4.0, 3.5, 7.0);};   // elevator 1 -> 2
  h.pos = [](double) {return std::array<double, 2>{-13.5, 2.6};};
  h.run(fb, 40.0);
  EXPECT_EQ(fb.output().floor, 2);
}

TEST(ColdStart, RequiresReferencePressures)
{
  auto p = baseParams();
  p.initial_floor = -1;
  EXPECT_THROW(FloorBelief fb(p), std::runtime_error);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
