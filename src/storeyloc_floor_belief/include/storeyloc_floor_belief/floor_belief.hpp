#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <array>
#include <deque>
#include <string>
#include <utility>
#include <vector>

#include "storeyloc_floor_belief/baro.hpp"
#include "storeyloc_floor_belief/zones.hpp"

namespace storeyloc
{

struct FloorBeliefParams
{
  // --- building / start ---
  std::vector<double> floor_heights{0.0, 3.5, 7.0};  ///< metres relative to floor 0
  int initial_floor{0};                              ///< given at start, like the initial pose; -1 = cold start: take it from
                                                     ///< the absolute pressure (needs floor_ref_pressure_pa)
  /// Absolute reference air pressure per floor [Pa] measured at mapping time (same order as floor_heights). Only used when
  /// initial_floor < 0: the floor whose reference is nearest to the mean pressure of the first ref_init_s seconds is the
  /// initial floor. Assumes the ambient pressure now equals the one at mapping time (no weather drift).
  std::vector<double> floor_ref_pressure_pa;

  // --- barometer ---
  double pa_per_m{12.0};         ///< rho*g
  double baro_sigma_pa{1.0};     ///< white noise of the pressure sensor (sim: 1.0 Pa)
  double ref_init_s{1.0};        ///< seconds of pressure averaged for P_ref (robot assumed still)
  double ref_start_s{0.0};       ///< stamp (s) from which P_ref averaging starts (robot at rest from here)

  // --- height/velocity filter (state: height, vz, accel bias) ---
  double gravity{9.80665};
  double accel_sigma{0.2};         ///< process noise on vertical acceleration [m/s^2] (IMU in use)
  double accel_bias_walk{0.002};   ///< random walk of vertical accel bias [m/s^2/sqrt(s)]
  double no_imu_accel_sigma{0.15};  ///< process noise when no IMU for > imu_timeout_s (baro only)
  double imu_timeout_s{0.5};

  // --- HMM over floors ---
  bool use_zones{true};              ///< false: transitions allowed anywhere (baseline)
  std::vector<Zone> zones;
  double zone_margin{0.5};           ///< m, polygon inflation
  double zone_hold_s{8.0};           ///< stay "in zone" this long after leaving it (arrival at the top)
  double position_timeout_s{5.0};    ///< pose older than this => position unknown => not in a zone
  double leave_rate_zone{0.2};       ///< 1/s, floor-change hazard inside a zone (or anywhere if ungated)
  double leave_rate_outside{0.0};    ///< 1/s, hazard outside zones when gated (0 = hard gate)
  double emission_sigma{0.3};        ///< m, model std dev of height about a floor height (added to filter std)
  double outlier_weight{0.01};       ///< heavy-tail mixture weight
  double outlier_span{20.0};         ///< m, support of the uniform outlier component
  double evidence_scale{1.0};        ///< exponent on the likelihood (<1 de-correlates successive samples)
  double switch_conf{0.5};           ///< committed floor changes only to a floor with p > this

  // --- motion / state ---
  double moving_speed_hi{0.07};      ///< m/s, |vz| above this => moving (emission suspended)
  double moving_speed_lo{0.05};      ///< m/s, hysteresis
  double moving_release_s{1.0};      ///< |vz| must stay below lo this long before "moving" ends (stair steps)
  double transition_band{0.5};       ///< m, a floor is only committed when the height is within this of it
  double transition_far_band{1.0};   ///< m, farther than this from the committed floor height => transitioning (stopped mid-flight)
  // Evidence needed to start a vertical-motion episode (see hmmStep)
  double enter_min_rise_m{0.5};      ///< m, height change from the last at-rest height (~15 % of a floor spacing)
  double enter_window_s{6.0};        ///< s, window over which the height change is measured
  double fast_speed{0.25};           ///< m/s, fast path (elevator): |vz| above this ...
  double fast_rise_m{0.2};           ///< ... with this height change in the window ...
  double fast_confirm_s{0.5};        ///< ... held this long (drift and noise cannot produce 0.25 m/s)
  double arrive_speed{0.15};         ///< m/s, moving slower than this near a floor counts as arriving (emission + commit allowed)
  double arrive_band{0.25};          ///< m, commit band while still creeping (tighter than transition_band)
  double enter_dip_s{0.6};           ///< s, the velocity may drop below the threshold this long inside a candidate (gait of a staircase)
  double enter_confirm_s{1.0};       ///< s, the candidate (|vz| > moving_speed_hi, not dropping below _lo) must hold this long
  double refractory_s{10.0};         ///< s after a committed floor change with a higher bar
  double refractory_rise_m{1.0};     ///< m, rise needed to start an episode within the refractory period

  // --- barometer bias anchoring ---
  bool anchor_enabled{true};
  double anchor_tau_s{60.0};         ///< time constant of re-anchoring
  double anchor_conf{0.95};
  double anchor_speed{0.03};         ///< m/s
  double anchor_max_err{0.75};       ///< m: never anchor if farther than this from the floor height
  double departure_max_offset{3.0};  ///< m: largest drift offset accepted at the start of a transition
  double anchor_dwell_s{5.0};        ///< must be settled this long before anchoring
  // Outside every zone (position known) a floor change is physically impossible: ANY barometer deviation there is
  // bias. It is anchored with no magnitude cap and without the (drift-corrupted) |vz| < anchor_speed condition.
  // Inside zones the cap anchor_max_err still applies.
  bool anchor_free_outside_zones{true};

  // --- stairs evidence that the barometer cannot give alone (drift: OU sigma 0.5 m, tau 120 s => the barometric
  //     height changes by 0.5*sqrt(2*dt/120) m over dt, i.e. 0.11 m in 3 s and 0.2 m in 10 s, comparable to a stair
  //     climb at 0.08 m/s). The lidar localizer's own z in the floor frame is drift free. In a stairs zone, its z
  //     departing from where it was a few seconds earlier by zev_enter_m (several sigma of its flat-floor noise 0.02 m)
  //     is evidence of a climb/descent: a vertical-motion episode is started (kind "stairs") if the barometer does not
  //     contradict the direction.
  bool zev_enabled{true};
  double zev_enter_m{0.10};          ///< |z(now) - z(4..8 s ago)| (medians) that starts the evidence (flat-floor wander of the localizer z while walking: up to ~0.07 m; 0.06 fired on s02/s04/s08)
  double zev_confirm_s{0.5};         ///< ... held this long
  double zev_ref_old_s{8.0};         ///< reference window: [t - zev_ref_old_s, t - zev_ref_new_s]
  double zev_ref_new_s{4.0};
  double zev_baro_agree_m{0.06};     ///< the barometer must have moved this far in the z direction over the last enter_window_s
  double zev_hold_s{12.0};           ///< an evidence-started episode is not released by a slow barometric |vz| before this
  double zev_min_rise_m{0.25};       ///< ... and is aborted at the end of the hold if the barometer rose less than this in the z direction
  double z_settle_s{3.0};            ///< localizer z not trusted this long after (re)initialisation or a gap in the pose stream
  double walk_speed{0.15};           ///< m/s localizer horizontal speed above which the robot is walking (kind: stairs, not elevator)

  // --- elevator arrival: stop detected from the IMU (a barometric vz is corrupted by drift)
  double stop_quiet_acc{0.08};       ///< m/s^2 |bias-corrected vertical accel| below this ...
  double stop_quiet_s{0.7};          ///< ... for this long ...
  double stop_max_v{0.35};           ///< ... and |IMU-integrated vertical velocity| below this (it is zeroed at rest) => cabin stopped
  double elevator_commit_frac{0.25}; ///< a stopped elevator commits to the nearest floor within this fraction of the smallest floor spacing
  double far_latch_s{30.0};          ///< "far from the floor" only latches "transitioning" this long after the last vertical motion
};

struct FloorEvent
{
  double t{0.0};
  int from{0};
  int to{0};
  std::string kind{"unknown"};
};

struct FloorBeliefOutput
{
  double t{0.0};
  int floor{0};
  std::vector<double> probabilities;
  double confidence{1.0};
  double entropy{0.0};
  double height{0.0};
  double vertical_velocity{0.0};
  bool in_zone{false};
  bool moving{false};
  bool ready{false};          ///< barometer reference established
  std::string state{"on_floor"};
  std::string kind{"none"};
  double baro_bias{0.0};      ///< current estimate of barometer bias [m]
};

/// Floor whose reference pressure is nearest to `pressure_pa`; `margin_pa` (optional) = distance to the second nearest
/// minus distance to the nearest (how decisive the choice is). Returns -1 for an empty list.
int floorFromPressure(const std::vector<double> & ref_pa, double pressure_pa, double * margin_pa = nullptr);

/// Discrete Bayes (HMM) floor estimator fed by pressure, IMU and an (x,y) position.
/// ROS-free: all times are seconds on any monotonic clock supplied by the caller.
class FloorBelief
{
public:
  explicit FloorBelief(const FloorBeliefParams & p);

  void onImu(double t, double ax, double ay, double az,
    double qx, double qy, double qz, double qw, bool orientation_valid);
  /// Pressure sample (Pa). Runs the filter + HMM step and returns the new output.
  const FloorBeliefOutput & onPressure(double t, double pressure_pa);
  /// Position (x, y) in the frame of floor `frame_floor` (-1: the currently committed floor's frame). Zones with
  /// a `frame` are only tested when it equals that floor.
  /// `z` (optional, NaN = unknown): the localizer's z in the floor frame (drift-free vertical evidence).
  void onPosition(double t, double x, double y, int frame_floor = -1, double z = std::nan(""));

  const FloorBeliefOutput & output() const {return out_;}
  /// False until the initial floor is known (cold start: until the pressure reference window has been averaged).
  bool floorKnown() const {return floor_known_;}
  /// Cold start only: pressure margin [Pa] of the floor decision (see floorFromPressure).
  double coldStartMarginPa() const {return cold_margin_pa_;}
  /// Floor-change events since the last call.
  std::vector<FloorEvent> takeEvents();
  int floors() const {return static_cast<int>(p_.floor_heights.size());}

private:
  void predict(double t, double a_world_z, double sigma_a);
  void updateHeight(double z, double r);
  void hmmStep(double t, double dt);
  void buildTransition(double t, Eigen::MatrixXd & T);
  void updateZones(double t);
  void fillOutput(double t);
  void zEvidence(double t, double z);
  double locSpeed(double t) const;
  void latchKind(double t, int reason);
  double minSpacing() const;

  FloorBeliefParams p_;
  BaroReference ref_;
  bool floor_known_{true};
  double cold_margin_pa_{0.0};
  // KF
  Eigen::Vector3d x_;
  Eigen::Matrix3d P_;
  double t_kf_{0.0};
  bool kf_init_{false};
  double last_a_{0.0};
  double last_imu_t_{-1e9};
  // HMM
  Eigen::VectorXd belief_;
  double t_hmm_{0.0};
  bool hmm_init_{false};
  int committed_;
  bool moving_{false};
  double slow_since_{0.0};
  // Transition episode: while the robot moves vertically (and until the new floor is committed)
  // the height is judged relative to the departure offset (h_rest - floor height), so that
  // barometer drift accumulated before the departure does not corrupt the destination decision.
  bool episode_{false};
  double dep_offset_{0.0};
  double h_rest_{0.0};
  bool isTransitioning() const;
  double cand_since_{-1.0}, calm_since_{-1.0}, last_strong_t_{-1e9}, fast_since_{-1.0}, last_fast_t_{-1e9};
  std::deque<std::pair<double, double>> hh_;   ///< (t, filtered height) over the last enter_window_s
  double last_commit_t_{-1e9};
  double heightEff() const {return episode_ ? x_(0) - dep_offset_ : x_(0);}
  double settled_since_{0.0};
  // IMU vertical channel: bias-corrected accel, ZUPT-ed velocity, stop detection
  double a_bias_{0.0}, v_imu_{0.0}, quiet_since_{-1.0}, last_imu_int_t_{-1e9};
  bool imu_stopped_{false};
  double block_entry_until_{-1e9};
  // vertical-motion evidence from the localizer z
  std::deque<std::pair<double, double>> zs_;      ///< (t, z) of fresh localizer poses
  std::array<double, 3> zlast_{{1e9, 1e9, 1e9}};
  int z_frame_{-2};
  double last_fresh_t_{-1e9}, z_settle_until_{-1e9};
  double zev_since_{-1.0};
  int zev_dir_{0};                 ///< +1/-1 once triggered (consumed in hmmStep)
  bool zev_mode_{false};           ///< current moving episode was started by z evidence
  double zev_hold_until_{0.0}, zev_h0_{0.0};
  int zev_sign_{0};
  int entry_reason_{0};            ///< 0 slow barometric path, 1 fast path (elevator), 2 localizer z evidence
  double last_vmotion_t_{-1e9};
  std::deque<std::array<double, 3>> xyh_;         ///< fresh localizer positions (t, x, y), for the horizontal speed
  // bias
  double baro_bias_{0.0};
  // position / zones
  double pos_x_{0.0}, pos_y_{0.0}, pos_t_{-1e9};
  std::vector<double> zone_last_in_;   // per zone: last time position was inside
  bool in_zone_{false};
  std::string kind_;                   // latched kind for current/last transition
  double peak_speed_{0.0};
  double kind_t_{0.0};
  std::vector<FloorEvent> events_;
  FloorBeliefOutput out_;
};

}  // namespace storeyloc
