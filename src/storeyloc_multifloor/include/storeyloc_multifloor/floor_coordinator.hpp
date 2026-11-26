// ROS-free multi-floor coordination logic (state machine).
//
// The localizer works in the CURRENT floor's own frame. This class decides, from the floor estimator's
// belief and the localizer's poses, (a) whether LiDAR scans are forwarded to the localizer, and (b) when and how
// the map is switched and the localizer re-initialised after a committed floor change.
//
//   Tracking --(elevator ride detected)--> Gated --(floor committed k->j)--> WaitMap
//   Tracking --(floor committed k->j, e.g. stairs)----------------------------^
//   WaitMap --(map j published, + post_map_delay)--> Settling (initialpose sent) --(+resume_delay)--> Tracking
//
// Cold start (initial_floor < 0, no initial pose): Uninit --(first floor from the estimator, i.e. the barometer)--> WaitMap
//   (select_floor) --(map published)--> Searching ("cold": whole-floor search from the first scan on, optionally with camera
//   relocalization candidates verified by the LiDAR, see SearchRequest/SearchOutcome) --(accepted)--> Settling --> Tracking.
// Kidnap: the suspicion / map-verification / poor-fit rules of Tracking end in Searching ("lost"), as for any lost localizer.
//
// Floor-to-floor relations come only from the map's fused transforms (T_map_floor).
#pragma once

#include <Eigen/Geometry>
#include <deque>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "storeyloc_multifloor/hypothesis_set.hpp"
#include "storeyloc_multifloor/pose_search.hpp"

namespace storeyloc
{

struct ArrivalPose
{
  int floor{0};
  std::string kind;                                       ///< "stairs" | "elevator"
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};  ///< base pose in floor `floor`'s frame
  std::string label;
};

struct SearchOutcome
{
  bool ran{false};   ///< false: nothing was searched (e.g. no new scan yet); try again later
  bool ok{false};
  double stamp{-1.0};  ///< stamp of the scan the result belongs to (< 0: unknown); used by the confirmation of unanchored searches
  std::string path;  ///< which path produced an accepted pose: "camera" | "grid" | "local" (log only)
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  std::string info;
};

/// One relocalization attempt. stage 0: local (seeds, radius, yaw +-45 deg); stage 1: widened (larger radius, yaw
/// +-90 deg); stage 2: whole floor (`global`: coarse grid over the entire floor map, full 360 deg yaw, seeds unused
/// except for the base height of seeds[0]).
struct SearchRequest
{
  int floor{0};
  std::vector<Seed> seeds;
  double radius{3.0};
  double yaw_range{M_PI / 4};
  int stage{0};
  bool global{false};
};

/// One step of hypothesis tracking (see HypothesisSet): the node scores the LATEST new scan and returns everything the set needs.
struct HypRequest
{
  int floor{0};
  double base_z{0.0};
  bool run_grid{false};                       ///< whole-floor grid proposals on this scan (top-N distinct, source grid)
  std::vector<Seed> local_seeds;              ///< local grid proposals around these poses (source local)
  double local_radius{3.0}, local_yaw{M_PI / 4};
  std::vector<std::pair<unsigned, Eigen::Isometry3d>> direct_seeds;   ///< (source, pose) refined directly (tracked / camera pose of a cross-check)
  double camera_vote_stamp{-1.0};             ///< stamp of the camera frame behind a kSrcCamera direct seed (counts as one confirmation)
};

struct ScanContext
{
  bool ran{false};                            ///< false: no new scan yet
  double stamp{0.0};                          ///< stamp of the scan
  bool have_odom{false};
  Eigen::Isometry3d odom{Eigen::Isometry3d::Identity()};   ///< odom->base pose at `stamp` from a non-ground-truth odometry (e.g. /vio/odom)
  HypRefineFn refine;                         ///< bounded refinement of a floor-frame pose on THIS scan
  std::vector<HypProposal> proposals;         ///< scored on this scan (camera candidates, grid, local, direct seeds)
  std::string info;
};

/// Camera cross-check while tracking: the LiDAR fit of a camera pose and of the tracked pose on the scan nearest to the image.
struct CheckRequest
{
  int floor{0};
  double stamp{0.0};
  Eigen::Isometry3d camera_pose{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d tracked_pose{Eigen::Isometry3d::Identity()};
};

struct CheckOutcome
{
  bool ran{false};
  double cam_cost{1e9}, cam_inlier{0}, trk_cost{1e9}, trk_inlier{0};
  std::string info;
};

/// Verification of a published localizer pose against the floor map (independent of the localizer's own score): the
/// pose's scan-to-map fit vs the best pose found by a small local search around it.
struct VerifyRequest
{
  int floor{0};
  double stamp{0.0};                                       ///< stamp of the scan the pose belongs to
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};   ///< localizer pose (floor frame)
  double radius{2.5};
  double base_z{0.0};     ///< z the local search should use (the floor's base height at rest; the localizer's own z may be off)
};

struct VerifyOutcome
{
  bool ran{false};                ///< false: could not verify (no scan with this stamp, no map)
  double loc_cost{0}, loc_inlier{0};
  double best_cost{0}, best_inlier{0};
  double far_cost{-1};            ///< best candidate fit more than 0.5 m / 15 deg from best_pose (-1: none)
  Eigen::Isometry3d best_pose{Eigen::Isometry3d::Identity()};
  std::string info;
};

struct CoordinatorParams
{
  int initial_floor{0};            ///< < 0: cold start (no initial pose / floor): the floor comes from the first belief
  std::vector<Eigen::Isometry3d> T_map_floor;  ///< fused placement of each floor frame
  std::vector<double> floor_z;                 ///< base height of the robot at rest on each floor, in that floor's frame
  double rewind_s{0.5};             ///< "last good pose" = pose this long before the ride was detected
  double map_wait_timeout_s{10.0};  ///< proceed without the map-published confirmation after this long
  double post_map_delay_s{0.3};     ///< after /map/floor_info confirms floor j, wait before sending the initial pose
  double resume_delay_s{0.3};       ///< after the initial pose, wait before forwarding scans again
  bool gate_elevator{true};
  /// An elevator ride starts with the robot standing still in the cabin. If the localizer's xy pose moved more than
  /// elevator_max_speed [m/s] over the last elevator_speed_window_s, the robot is walking (e.g. on stairs next to the
  /// shaft): the elevator kind is not trusted and scans are not gated.
  double elevator_max_speed{0.15};
  double elevator_speed_window_s{2.0};
  double history_s{15.0};
  bool gate_stairs{true};   ///< vertical motion in a stairs zone = blind segment (stairwell is in neither floor map)
  // relocalization by search (needs search_fn)
  bool search_enabled{false};
  std::vector<ArrivalPose> arrivals;   ///< map arrival poses (kf_after of transitions) per floor
  double search_radius{3.0};
  double search_retry_s{0.2};          ///< min time between search attempts
  // escalation ladder while a search keeps failing (time since the search began): local -> widened -> whole floor
  double search_stage1_after_s{1.0};   ///< from here: radius x search_stage1_radius_mult (capped), yaw +-90 deg
  double search_stage2_after_s{2.5};   ///< from here: whole-floor coarse search with full 360 deg yaw, repeated while lost
  double search_stage1_radius_mult{3.0};
  double search_max_radius{15.0};
  // wrong-but-tracking detection from the localizer's fitness score (lidar_localization /alignment_status)
  double fit_bad_score{0.08};          ///< healthy tracking in s01-s04/s07/s07_drift: max 0.051 (one scan), usually <= 0.04;
                                       ///< a lost/mismatched localizer (old s07 run): median 0.13. 0.03 fired on healthy s01 (up to 0.039).
  double fit_bad_s{1.0};               ///< score must stay above this long => "lost" although poses are still produced
  double fit_grace_s{1.5};             ///< ignore the score this long after scans resume (matcher converging)
  // Adaptive suspicion: a fitness score that jumps above max(fit_suspect_floor, fit_suspect_ratio x the running median of
  // the recent unsuspicious scores) makes the coordinator verify the pose of that scan against the map (verify_fn) before
  // publishing it. (The fitness alone cannot tell a degenerate-but-right pose (s08: up to 0.089 with 0.2 m error) from a
  // wrong one (s08: 0.05 with 1.9 m error); the local search can: the wrong pose has a clearly better one nearby.)
  double fit_suspect_floor{0.04};      ///< healthy runs: max 0.039 (s01), 0.021 (s07), spikes 0.051 (s07_drift)
  double fit_suspect_ratio{2.5};
  double fit_baseline_s{20.0};
  double fit_baseline_default{0.015};
  double verify_min_dist{0.6};         ///< a better pose this far away (m) ...
  double verify_cost_ratio{0.85};      ///< ... with best_cost < ratio x loc_cost ...
  double verify_max_cost{0.05};        ///< ... and an acceptable fit (same ceilings as an accepted search) is a correction
  double verify_min_inlier{0.9};
  double verify_ambiguity_ratio{1.3}; ///< a correction must fit this much better than the best candidate far from it (same ratio as the search)
  double verify_bad_inlier{0.5};       ///< a pose whose own inlier fraction is below this is rejected even if nothing better is found
  double verify_patience_s{1.2};       ///< a rejected pose without an acceptable correction is only withheld this long, then the localizer is declared lost
  // After an accepted search the pose is checked against the localizer's score over the next verify_window_s with a short
  // grace/persistence: a wrong accepted pose is dropped quickly instead of after fit_grace_s + fit_bad_s.
  double verify_window_s{4.0};
  double verify_grace_s{0.5};
  double verify_bad_s{0.3};
  // Fix 1 (sustained poor tracking quality). The map verification confirms a pose when nothing fits clearly better nearby, however badly
  // the pose itself fits (a wrong pose in a look-alike place was confirmed on every scan for 17 s). Judged only on the scans the
  // verification ran on and CONFIRMED (verified_ok): the median over the last quality_window_scans of their own scan-to-map cost / inlier
  // is poor (inlier < quality_inlier_min or cost > quality_cost_max) AND the pose is within quality_kf_radius of the nearest mapping
  // keyframe of its floor (a well mapped place must fit well; in an unmapped room a correct pose fits poorly, so it is not judged
  // there), continuously for quality_persist_s => "localizer lost" and the normal lost search. The window, the poor-since timer and the
  // grace timer are cleared whenever the coordinator is not Tracking (or need_first_ / !have_pose_), whenever the floor estimator reports
  // a transition (stairs / elevator, even if gating is off) and on every scan that was not verified (not suspect / could not be
  // verified); a gap in the published pose stream (> quality_gap_s between published poses, e.g. a run of rejected scans) restarts the
  // grace. No judgement for quality_grace_s after any of these (and after a resume). Needs keyframes_xy and verify_fn.
  bool quality_gate_enabled{false};
  int quality_window_scans{10};
  double quality_inlier_min{0.70}, quality_cost_max{0.17};
  double quality_kf_radius{1.5};
  double quality_persist_s{2.0};
  double quality_grace_s{1.0};
  double quality_gap_s{0.35};           ///< pose stamps farther apart than this are a pose-stream gap
  /// Mapping keyframe positions (x, y in the floor frame, from floor_NNN/keyframes.csv) per floor: the map-support proxy of Fix 1 / Fix 3.
  /// Empty for a floor = no support information: Fix 1 judges nothing there and the Fix 3 gate does not skip.
  std::vector<std::vector<std::pair<double, double>>> keyframes_xy;
  double max_gate_s{90.0};             ///< a gated segment longer than this is treated as a false alarm (stairs ~40 s)
  double lost_timeout_s{1.5};          ///< scans forwarded but no pose for this long => lost
  double post_switch_lost_timeout_s{1.0};
  double lost_radius_rate{1.2};        ///< m/s added to the search radius per second since the last good pose
  /// true (Phase 3): a lost localizer is searched locally around the last good pose first (ladder local -> wider -> whole floor).
  /// false: the last good pose is not trusted (the robot may have been carried away): a lost localizer goes straight to the
  /// whole-floor search (+ camera candidates), like a cold start (kidnap-by-teleport evaluation).
  bool lost_trust_last_pose{true};
  /// Hypothesis tracking (T7b) replaces single-shot acceptance for cold start, lost localizer and camera cross-check: all
  /// proposals (camera, top-N grid, local, tracked) live as hypotheses, are propagated by odometry between scans, re-scored on
  /// every scan, and a pose is only accepted when the best one beats every live competitor (see HypothesisSet::decide). Anchored
  /// searches (arrival after a floor change) stay single-shot (Phase 3). Needs scan_fn.
  bool hypothesis_tracking{false};
  HypothesisParams hyp;
  double regrid_period_s{1.0};         ///< whole-floor / local proposals are repeated this often while hypotheses are unresolved
  double hyp_log_period_s{1.0};
  /// scan_fn(request) -> scored proposals + odometry for the latest new scan (hypothesis tracking)
  std::function<ScanContext(const HypRequest &)> scan_fn;
  // Camera cross-check while tracking (a confident camera pose far from the tracked pose that the LiDAR scores as well as the
  // tracked pose opens hypothesis tracking with {tracked, camera}).
  bool camera_crosscheck{false};
  double crosscheck_dist{1.5}, crosscheck_yaw_deg{20.0};
  double crosscheck_cost_ratio{1.2};   ///< camera pose cost <= ratio x tracked pose cost + crosscheck_abs_slack
  double crosscheck_abs_slack{0.003};  ///< absolute slack [m] on that comparison (both costs are a few mm at a good fit)
  double crosscheck_max_cost{0.05}, crosscheck_min_inlier{0.9};   ///< the camera pose must be within the strict ceilings
  int crosscheck_count{2};             ///< disagreements needed within crosscheck_window_s
  double crosscheck_window_s{5.0};
  double crosscheck_timeout_s{8.0};    ///< unresolved after this long: resume with the tracked pose
  double crosscheck_grace_s{3.0};      ///< no cross-check this soon after tracking (re)started
  /// Fix 3 (camera cross-check keyframe gate): while the TRACKED pose is farther than crosscheck_kf_radius from the nearest mapping
  /// keyframe of its floor, the camera cross-check is skipped (no check, no disagreement counted): the visual database is built from the
  /// mapping run only, so in space the mapping run never saw (an unmapped room) every camera candidate is a look-alike. Valid only
  /// together with quality_gate_enabled (the sustained-quality rule is what still catches a wrong tracked pose out there): it is
  /// inactive whenever quality_gate_enabled is false. Needs keyframes_xy.
  bool crosscheck_kf_gate_enabled{false};
  double crosscheck_kf_radius{1.3};
  std::function<CheckOutcome(const CheckRequest &)> check_fn;
  /// search_fn(request) -> outcome (uses the latest scan and that floor's map; seeds are in that floor's frame)
  std::function<SearchOutcome(const SearchRequest &)> search_fn;
  /// verify_fn(request) -> outcome (synchronous; optional)
  std::function<VerifyOutcome(const VerifyRequest &)> verify_fn;
};

enum class CoordState { Uninit, Tracking, Gated, WaitMap, Searching, Settling };
const char * toString(CoordState s);

struct CoordAction
{
  enum Type { SelectFloor, InitialPose, Event } type{Event};
  int floor{0};                                ///< SelectFloor / InitialPose: the floor
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};  ///< InitialPose: base pose in floor `floor` frame
  std::string text;                            ///< human readable log line (all types)
  double t{0.0};
};

/// Pose of base in floor j's frame given its pose in floor k's frame; yaw-only (x, y, yaw) with z =
/// floor_z[j]: the robot is on a floor at the time of a switch, roll/pitch/z of the old estimate are discarded.
Eigen::Isometry3d transformPoseBetweenFloors(const CoordinatorParams & p, int k, int j, const Eigen::Isometry3d & T_k);

class FloorCoordinator
{
public:
  explicit FloorCoordinator(const CoordinatorParams & p);

  /// /floor/belief: committed floor, state ("on_floor"|"transitioning"), kind ("none"|"stairs"|"elevator"|...).
  void onBelief(double t, int floor, const std::string & state, const std::string & kind);
  /// Localizer output (/pcl_pose) in the current floor frame. Returns true if the pose belongs to the current
  /// floor/tracking episode (to be published as the localization output).
  bool onPose(double t_now, double stamp, const Eigen::Isometry3d & T);
  /// /map/floor_info for `floor` seen.
  void onFloorInfo(double t, int floor);
  /// A LiDAR scan arrived; returns true if it must be forwarded to the localizer.
  bool onScan(double t_now, double stamp);
  /// Localizer alignment quality (fitness score: mean squared match distance; lower is better) for the latest scan.
  /// `stamp` (optional, < 0 unknown): stamp of the scan the score belongs to.
  void onAlignment(double t_now, double fitness, double stamp = -1.0);
  /// Camera pose (floor frame) from the visual relocalizer while TRACKING. May open hypothesis tracking (camera_crosscheck).
  void onCameraCheck(double t_now, double stamp, int floor, const Eigen::Isometry3d & camera_pose);
  /// True when the node should run camera cross-check queries (tracking, a pose is known, cross-check enabled).
  bool wantsCameraCheck(double t_now) const;
  /// Test/operator hook: the coordinator's belief (last good pose) is set to `pose` on `floor`, as if the robot had been carried
  /// away or an operator gave a wrong initialisation (kidnap emulation: the injected wrong pose must be the coordinator's belief
  /// too, otherwise the last good pose stays near the truth and a local search recovers trivially). Does not touch the localizer.
  void forcePose(double t_now, int floor, const Eigen::Isometry3d & pose);
  /// Number of poses withheld/corrected because the map verification rejected them (for logs/tests).
  int verifyRejected() const {return n_verify_rejected_;}
  int verifyAmbiguous() const {return n_verify_ambiguous_;}
  void tick(double t);

  std::vector<CoordAction> takeActions();
  CoordState state() const {return state_;}
  /// "tracking" | "transition" (blind: gated ride/climb) | "switching" | "searching" | "lost" | "uninitialized"
  std::string status() const;
  /// True while a relocalization search for a cold start or a lost localizer is running: the node then runs the camera
  /// relocalizer (floor `searchFloor()`) and offers its candidates to search_fn.
  bool wantsCamera() const
  {
    return state_ == CoordState::Searching && (search_reason_ == "cold" || search_reason_ == "lost" || search_reason_ == "crosscheck");
  }
  int searchFloor() const {return search_floor_;}
  const std::string & gateKind() const {return gate_kind_;}
  int floor() const {return floor_;}
  /// Best current pose estimate and the floor frame it is in (held while scans are gated).
  bool hint(int * floor, Eigen::Isometry3d * T) const;

private:
  void act(CoordAction::Type ty, double t, int floor, const std::string & text,
    const Eigen::Isometry3d & pose = Eigen::Isometry3d::Identity());
  void startSwitch(double t, int to, const Eigen::Isometry3d & T_from);
  Eigen::Isometry3d poseBefore(double t) const;
  enum class Motion { Unknown, Still, Moving };
  Motion robotMotion() const;
  void finishInit(double t, int floor, const Eigen::Isometry3d & pose, const std::string & why);
  void beginSearch(double t, int floor, const std::string & reason, const std::vector<Seed> & seeds);
  void trySearch(double t);
  void endGateWithoutChange(double t, const std::string & why);

  CoordinatorParams p_;
  CoordState state_{CoordState::Tracking};
  int floor_{0};
  int target_{0};
  std::deque<std::pair<double, Eigen::Isometry3d>> hist_;  ///< accepted poses (stamp, T) in floor_'s frame
  bool have_pose_{false};
  Eigen::Isometry3d frozen_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d switch_pose_k_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d init_pose_j_{Eigen::Isometry3d::Identity()};
  bool have_frozen_{false};
  std::string last_kind_, gate_kind_;
  // search / lost detection
  std::string search_reason_;
  int search_floor_{0};
  std::vector<Seed> search_seeds_;
  double t_search_start_{0.0}, last_search_t_{-1e9}, t_last_good_{0.0}, last_progress_{0.0};
  int attempts_{0}, scans_since_progress_{0};
  bool post_switch_{false};
  int stage_{0};
  double t_resume_{-1e9}, bad_since_{-1.0};
  double t_gate_{0.0}, t_select_{0.0}, t_map_{-1.0}, t_init_{0.0};
  bool need_first_{true};
  // hypothesis tracking
  void beginHypotheses(double t);
  void trackHypotheses(double t);
  HypothesisSet hyps_;
  bool hyp_mode_{false};
  double last_grid_t_{-1e9}, last_hyp_log_t_{-1e9};
  std::vector<std::pair<unsigned, Eigen::Isometry3d>> hyp_direct_seeds_;
  Eigen::Isometry3d crosscheck_tracked_{Eigen::Isometry3d::Identity()};
  std::deque<double> disagree_t_;
  double hyp_cam_vote_stamp_{-1.0};
  double t_track_start_{-1e9};   ///< first scan of the current tracking episode (cross-check grace)
  bool canSearch() const {return p_.search_enabled && (p_.search_fn || (p_.hypothesis_tracking && p_.scan_fn));}
  bool cold_{false};               ///< the current WaitMap/Searching episode is the cold start
  double t_first_{-1.0}, t_cold_{-1.0};
  double accept_from_{-1e18};
  std::vector<CoordAction> actions_;
  Eigen::Isometry3d hint_T_{Eigen::Isometry3d::Identity()};
  int hint_floor_{0};
  bool have_hint_{false};
  // fitness bookkeeping
  std::deque<std::pair<double, double>> fit_hist_;    ///< (t_now, fitness) unsuspicious samples
  std::deque<std::pair<double, double>> fit_by_stamp_;///< (scan stamp, fitness)
  double last_fit_{0.0};
  double verify_until_{-1e9};
  int n_verify_rejected_{0}, n_verify_ambiguous_{0};
  bool search_inited_{false};
  double reject_since_{-1.0}, last_verify_ok_t_{-1e9};
  double suspectThreshold() const;
  // Fix 1 (sustained poor tracking quality) / Fix 3 (camera cross-check keyframe gate)
  /// Distance [m] of the xy of `T` to the nearest mapping keyframe of `floor`; < 0: no keyframe data for that floor.
  double keyframeDistance(int floor, const Eigen::Isometry3d & T) const;
  void qualityClear();       ///< window and poor-since timer
  void qualityBlock();       ///< qualityClear() + the grace timer restarts (the pose stream is not usable)
  /// Called with a map-verified (confirmed) pose; returns true if the sustained-poor-quality rule declared the localizer lost.
  bool qualityUpdate(double t_now, double stamp, const Eigen::Isometry3d & T, const VerifyOutcome & o);
  bool crosscheckKfGateActive() const {return p_.crosscheck_kf_gate_enabled && p_.quality_gate_enabled;}
  std::deque<std::pair<double, double>> q_win_;   ///< (loc_cost, loc_inlier) of the last verified scans
  double q_poor_since_{-1.0};
  double q_grace_start_{-1.0};   ///< when the current usable stretch of the pose stream started (< 0: not started)
  double q_last_stamp_{-1.0};    ///< stamp of the last PUBLISHED pose of the current stretch (< 0: none)
  bool xcheck_paused_{false};    ///< Fix 3: the pause was logged for the current entry into the gated region
};

/// Fused transforms from <map_dir>/fused/floor_transforms.yaml (fallback: floor_NNN/metadata.yaml placement) and the
/// median keyframe z per floor (floor frame) from floor_NNN/keyframes.csv. Throws std::runtime_error.
CoordinatorParams loadCoordinatorParamsFromMap(const std::string & map_dir);

}  // namespace storeyloc
