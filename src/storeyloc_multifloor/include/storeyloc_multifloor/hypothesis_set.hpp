// Pose hypothesis tracking for unanchored relocalization (cold start, lost localizer, camera cross-check). ROS-free.
//
// Look-alike places (corridors, identical rooms) and degenerate geometry mean that ONE acceptable-looking pose is not evidence.
// Instead every acceptable proposal (camera candidates, whole-floor grid candidates, local candidates, the tracked pose) is kept
// as a hypothesis, propagated between LiDAR scans with an odometry source that is NOT ground truth (e.g. /vio/odom), re-scored
// against the map on every scan and pruned when it stops fitting. A pose is accepted only when the best hypothesis beats every
// live competitor by a cumulative-cost margin, its strict ceilings hold, the evidence spans motion / time / independent camera
// confirmations, and its registration is not flat along an axis (or, if flat, a camera confirms it).
#pragma once

#include <Eigen/Geometry>
#include <deque>
#include <functional>
#include <string>
#include <vector>

namespace storeyloc
{

enum HypSource : unsigned { kSrcCamera = 1, kSrcGrid = 2, kSrcLocal = 4, kSrcTracked = 8 };
std::string hypSourceString(unsigned sources);   ///< e.g. "camera+grid"

/// Fit of a base pose on the current scan (after a bounded local refinement).
struct HypScore
{
  bool ok{false};
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  double cost{0}, inlier{0};
  double flat_delta{1e9};   ///< see Refined::flat_delta
};
/// refine(start pose in the floor frame, radius [m], yaw range [rad]) on the CURRENT scan.
using HypRefineFn = std::function<HypScore(const Eigen::Isometry3d &, double, double)>;

struct HypProposal
{
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};   ///< already refined on the current scan
  unsigned source{kSrcGrid};
  double cost{0}, inlier{0}, flat_delta{1e9};
  double vote_stamp{-1.0};   ///< camera frame stamp (kSrcCamera): distinct frames count as independent confirmations
  bool ambiguous{false};     ///< camera result flagged ambiguous by the visual place recognition (still proposed)
};

struct HypothesisParams
{
  // merging
  double merge_dist{0.3}, merge_yaw{10.0 * M_PI / 180.0};
  // proposal ceiling (looser than the acceptance ceilings)
  double propose_max_cost{0.12}, propose_min_inlier{0.7};
  // survival (per scan) and pruning
  double keep_max_cost{0.10}, keep_min_inlier{0.75};
  int prune_k{3};
  double prune_ratio{3.0}, prune_abs{0.01};   ///< a hypothesis is pruned when its cost > ratio x best cost (and > best + abs) for K scans
  int max_hypotheses{40};
  int window_scans{10};                        ///< cost history window of the cumulative comparison
  double refine_radius{0.3}, refine_yaw{5.0 * M_PI / 180.0};
  // acceptance
  double accept_max_cost{0.05}, accept_min_inlier{0.9};   ///< the strict ceilings of every search stage
  double accept_cum_ratio{1.5};                          ///< every other live hypothesis must have >= this x the best mean cost
  double cost_floor{0.003};                              ///< best mean cost is floored at this for the ratio (noise level)
  int min_scans{3};                                      ///< scans the best must have been scored on
  double min_travel_m{1.0}, min_rotation{30.0 * M_PI / 180.0};   ///< odometry evidence since the best was born
  int camera_confirms{2};                                ///< distinct camera frames agreeing with the best (independent sensor)
  double camera_vote_gap_s{0.25};
  double static_s{1.5};                                  ///< no motion evidence: the best must have survived this long ...
  int static_scans{10};                                  ///< ... and this many scans while every competitor stayed clearly worse
  double flat_abs{0.008};                                ///< degenerate if the fit is flat along an axis (flat_delta below this): such a
                                                         ///< best is accepted only with camera_confirms camera frames agreeing, or once a scan
                                                         ///< is not flat; elapsed time alone never releases it
  // Marginal-acceptance hold (T11 Fix 2). A hypothesis that passes every check above but whose fit is MARGINAL (window-mean cost
  // above marginal_cost_above AND last inlier at most marginal_inlier_at_most: a look-alike place that fits at the edge of the strict
  // ceilings) is not accepted at once: its fit must HOLD for marginal_hold_s. A fit holds while the window-mean cost stays within
  // marginal_hold_mean_cost, the inlier fraction of every scan reaches marginal_hold_min_inlier and the cost of every scan stays within
  // marginal_hold_scan_cost; a scan that breaks it restarts the hold (the deferral is re-armed when the baseline checks pass again).
  // A hypothesis outside the band is accepted exactly as without this rule. Off by default (the Phase 3 / legacy behaviour).
  bool marginal_enabled{false};
  double marginal_cost_above{0.040};
  double marginal_inlier_at_most{0.965};
  double marginal_hold_s{2.5};
  double marginal_hold_mean_cost{0.05};
  double marginal_hold_min_inlier{0.90};
  double marginal_hold_scan_cost{0.08};
};

struct Hypothesis
{
  int id{0};
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  unsigned sources{0};
  bool alive{true};
  int n_scans{0};
  int fail_streak{0}, ratio_streak{0};
  std::deque<double> costs;
  double last_cost{0}, last_inlier{0}, flat_delta{1e9};
  int camera_votes{0};                   ///< = vote_stamps.size()
  std::vector<double> vote_stamps;       ///< stamps of the DISTINCT camera frames (>= camera_vote_gap_s apart) that agree with this hypothesis
  double born_stamp{0}, travel_born{0}, rot_born{0};
  double hold_since{-1.0};               ///< marginal-acceptance hold: scan stamp at which the deferral was armed (< 0: not armed)
  std::string death;
  double meanCost() const;
};

struct HypDecision
{
  enum Kind { Empty, Waiting, Accept } kind{Empty};
  int best{-1};
  std::string why;                 ///< why not accepted / what the acceptance rested on
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  unsigned sources{0};
  bool held_marginal{false};       ///< Accept: the best had a marginal fit and was accepted after its fit held marginal_hold_s
};

class HypothesisSet
{
public:
  explicit HypothesisSet(const HypothesisParams & p = HypothesisParams());
  void reset();
  /// Move to scan `stamp`: propagate every live hypothesis by the odometry increment since the previous call (`odom` = odom->base
  /// pose at `stamp`, nullptr = no odometry: the robot is assumed stationary and no motion evidence accrues), re-score and
  /// locally refine each one on the current scan, prune, merge duplicates.
  void advance(double stamp, const Eigen::Isometry3d * odom, const HypRefineFn & refine);
  /// Add a proposal that was scored on the CURRENT scan (call after advance). Returns false (and `why`) if it fails the proposal
  /// ceiling. Proposals within merge_dist / merge_yaw of a live hypothesis merge into it (sources, camera votes).
  bool propose(const HypProposal & pr, std::string * why = nullptr);
  /// Not const: arms / reads the marginal-acceptance hold of the best hypothesis (and appends notes, see takeNotes()).
  HypDecision decide();
  /// Log lines about the marginal-acceptance hold since the last call ("accept deferred ...", "hold broken ...", "accepted after hold ...").
  std::vector<std::string> takeNotes();
  /// The live hypothesis (lowest mean cost) whose sources include `source` (e.g. kSrcTracked), nullptr if none is alive.
  const Hypothesis * bestWithSource(unsigned source) const;

  const std::vector<Hypothesis> & all() const {return h_;}
  int aliveCount() const;
  double travel() const {return travel_;}
  double rotation() const {return rot_;}
  double stamp() const {return stamp_;}
  bool odometryUsed() const {return odom_used_;}
  std::string summary() const;   ///< one line: live hypotheses with source, mean cost, inlier, votes
  const HypothesisParams & params() const {return p_;}

private:
  void mergeDuplicates();
  void addVote(Hypothesis & h, double stamp) const;   ///< counts a camera frame once, however many candidates came from it
  void capSize();
  bool holdOk(const Hypothesis & h) const;
  HypothesisParams p_;
  std::vector<Hypothesis> h_;
  int next_id_{1};
  double stamp_{0.0};
  bool started_{false};
  bool have_prev_odom_{false}, odom_used_{false};
  Eigen::Isometry3d prev_odom_{Eigen::Isometry3d::Identity()};
  double travel_{0.0}, rot_{0.0};
  std::vector<std::string> notes_;
};

}  // namespace storeyloc
