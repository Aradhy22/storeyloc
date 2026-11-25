#include "storeyloc_multifloor/floor_coordinator.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace storeyloc
{

const char * toString(CoordState s)
{
  switch (s) {
    case CoordState::Tracking: return "Tracking";
    case CoordState::Gated: return "Gated";
    case CoordState::WaitMap: return "WaitMap";
    case CoordState::Settling: return "Settling";
    case CoordState::Searching: return "Searching";
  }
  return "?";
}

static double yawOf(const Eigen::Isometry3d & T)
{
  return std::atan2(T.linear()(1, 0), T.linear()(0, 0));
}

Eigen::Isometry3d transformPoseBetweenFloors(
  const CoordinatorParams & p, int k, int j, const Eigen::Isometry3d & T_k)
{
  const Eigen::Isometry3d T_j = p.T_map_floor.at(j).inverse() * p.T_map_floor.at(k) * T_k;
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = Eigen::AngleAxisd(yawOf(T_j), Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const double z = (static_cast<size_t>(j) < p.floor_z.size()) ? p.floor_z[j] : T_j.translation().z();
  out.translation() = Eigen::Vector3d(T_j.translation().x(), T_j.translation().y(), z);
  return out;
}

FloorCoordinator::FloorCoordinator(const CoordinatorParams & p)
: p_(p), floor_(p.initial_floor), target_(p.initial_floor), hint_floor_(p.initial_floor)
{
  if (p_.T_map_floor.empty()) {throw std::runtime_error("CoordinatorParams.T_map_floor is empty");}
  if (p_.initial_floor < 0 || p_.initial_floor >= static_cast<int>(p_.T_map_floor.size())) {
    throw std::runtime_error("initial_floor out of range");
  }
}

void FloorCoordinator::act(
  CoordAction::Type ty, double t, int floor, const std::string & text, const Eigen::Isometry3d & pose)
{
  CoordAction a;
  a.type = ty; a.t = t; a.floor = floor; a.text = text; a.pose = pose;
  actions_.push_back(a);
}

std::vector<CoordAction> FloorCoordinator::takeActions()
{
  std::vector<CoordAction> out;
  out.swap(actions_);
  return out;
}

bool FloorCoordinator::hint(int * floor, Eigen::Isometry3d * T) const
{
  if (!have_hint_) {return false;}
  *floor = hint_floor_;
  *T = hint_T_;
  return true;
}

Eigen::Isometry3d FloorCoordinator::poseBefore(double t) const
{
  const Eigen::Isometry3d * best = nullptr;
  for (const auto & h : hist_) {
    if (h.first <= t) {best = &h.second;} else {break;}
  }
  if (best) {return *best;}
  if (!hist_.empty()) {return hist_.front().second;}
  return hint_T_;
}

FloorCoordinator::Motion FloorCoordinator::robotMotion() const
{
  if (hist_.size() < 2) {return Motion::Unknown;}
  const double t1 = hist_.back().first;
  const Eigen::Isometry3d & b = hist_.back().second;
  const Eigen::Isometry3d * a = &hist_.front().second;
  double ta = hist_.front().first;
  for (const auto & h : hist_) {
    if (h.first <= t1 - p_.elevator_speed_window_s) {a = &h.second; ta = h.first;} else {break;}
  }
  if (t1 - ta < 0.5 * p_.elevator_speed_window_s) {return Motion::Unknown;}
  const double v = (b.translation().head<2>() - a->translation().head<2>()).norm() / (t1 - ta);
  return v <= p_.elevator_max_speed ? Motion::Still : Motion::Moving;
}

std::string FloorCoordinator::status() const
{
  switch (state_) {
    case CoordState::Tracking: return (!need_first_ && scans_since_progress_ >= 3) ? "tracking_unconfirmed" : "tracking";
    case CoordState::Gated: return "transition";
    case CoordState::Searching: return search_reason_ == "lost" ? "lost" : "searching";
    default: return "switching";
  }
}

static std::string fmtPose(const Eigen::Isometry3d & T)
{
  char b[128];
  std::snprintf(b, sizeof b, "(%.3f, %.3f, %.3f, yaw %.3f)", T.translation().x(), T.translation().y(),
    T.translation().z(), yawOf(T));
  return b;
}

void FloorCoordinator::startSwitch(double t, int to, const Eigen::Isometry3d & T_from)
{
  target_ = to;
  switch_pose_k_ = T_from;
  init_pose_j_ = transformPoseBetweenFloors(p_, floor_, to, T_from);
  state_ = CoordState::WaitMap;
  search_seeds_.clear();
  {
    const std::string kind = !gate_kind_.empty() ? gate_kind_ : last_kind_;
    Seed a; a.pose = init_pose_j_; a.label = "last_good";
    search_seeds_.push_back(a);
    for (const auto & ar : p_.arrivals) {
      if (ar.floor == to && (kind.empty() || kind == "unknown" || ar.kind == kind)) {
        Seed sd; sd.pose = ar.pose; sd.label = ar.label;
        search_seeds_.push_back(sd);
      }
    }
  }
  t_select_ = t;
  t_map_ = -1.0;
  std::ostringstream s;
  s << "floor change committed " << floor_ << " -> " << to << ": select_floor " << to << "; pose in floor "
    << floor_ << " " << fmtPose(T_from) << " -> floor " << to << " " << fmtPose(init_pose_j_);
  act(CoordAction::SelectFloor, t, to, s.str());
}

void FloorCoordinator::onBelief(double t, int floor, const std::string & state, const std::string & kind)
{
  if (state == "transitioning" && (kind == "stairs" || kind == "elevator")) {last_kind_ = kind;}
  switch (state_) {
    case CoordState::Tracking:
      if (floor != floor_) {
        if (!have_pose_) {
          act(CoordAction::Event, t, floor, "floor change committed but no pose is known yet: cannot switch");
          return;
        }
        startSwitch(t, floor, hist_.back().second);
        last_kind_.clear();
      } else if (state == "transitioning" && (kind == "elevator" || kind == "stairs")) {
        const Motion m = robotMotion();
        std::string gk;
        // A robot that walks (localizer xy velocity) inside the elevator zone is not riding: no gate (it was remapped to a
        // stairs gate before, which blinded the localizer for the whole walk). Stairs are recognised by the estimator
        // from the localizer's own z / the walking speed, not here.
        if (kind == "elevator" && m == Motion::Still && p_.gate_elevator) {gk = "elevator";}
        else if (p_.gate_stairs && kind == "stairs") {gk = "stairs";}
        if (!gk.empty()) {
          frozen_ = poseBefore(t - p_.rewind_s);
          have_frozen_ = true;
          gate_kind_ = gk;
          t_gate_ = t;
          state_ = CoordState::Gated;
          hint_T_ = frozen_;
          hint_floor_ = floor_;
          have_hint_ = true;
          act(CoordAction::Event, t, floor_,
            gk + " transition detected on floor " + std::to_string(floor_) + ": scans gated (blind segment), last good pose " +
            fmtPose(frozen_));
        }
      }
      break;
    case CoordState::Gated:
      if (floor != floor_) {
        startSwitch(t, floor, frozen_);
        last_kind_.clear();
      } else if (state == "on_floor" && kind == "none") {
        // The ride/climb ended without a floor change (false alarm): re-seed on the same floor and resume.
        endGateWithoutChange(t, gate_kind_ + " transition ended without a floor change");
      }
      break;
    default:
      break;
  }
}

void FloorCoordinator::endGateWithoutChange(double t, const std::string & why)
{
  act(CoordAction::Event, t, floor_, why + ": re-initialising on floor " + std::to_string(floor_));
  gate_kind_.clear();
  if (p_.search_enabled && p_.search_fn) {
    Seed sd; sd.pose = frozen_; sd.label = "frozen";
    t_last_good_ = t_gate_;   // the search radius grows with the time the robot may have walked while scans were gated
    beginSearch(t, floor_, "lost", {sd});
  } else {
    finishInit(t, floor_, frozen_, "false alarm");
  }
}

void FloorCoordinator::onFloorInfo(double t, int floor)
{
  if (state_ == CoordState::WaitMap && floor == target_ && t_map_ < 0.0) {
    t_map_ = t;
    act(CoordAction::Event, t, floor, "map of floor " + std::to_string(floor) + " published (floor_info seen)");
  }
}

void FloorCoordinator::finishInit(double t, int floor, const Eigen::Isometry3d & pose, const std::string & why)
{
  floor_ = floor;
  target_ = floor;
  t_init_ = t;
  state_ = CoordState::Settling;
  hist_.clear();
  hist_.emplace_back(t, pose);
  have_pose_ = true;
  hint_T_ = pose;
  hint_floor_ = floor_;
  have_hint_ = true;
  have_frozen_ = false;
  gate_kind_.clear();
  post_switch_ = true;
  act(CoordAction::InitialPose, t, floor_,
    "initialpose floor " + std::to_string(floor_) + " " + fmtPose(pose) + " (" + why + ")", pose);
}

void FloorCoordinator::beginSearch(double t, int floor, const std::string & reason, const std::vector<Seed> & seeds)
{
  state_ = CoordState::Searching;
  search_reason_ = reason;
  search_floor_ = floor;
  search_seeds_ = seeds;
  t_search_start_ = t;
  stage_ = 0;
  last_search_t_ = -1e9;
  attempts_ = 0;
  act(CoordAction::Event, t, floor, "relocalization search (" + reason + ") on floor " + std::to_string(floor) + " with " +
    std::to_string(seeds.size()) + " seed(s)");
}

void FloorCoordinator::trySearch(double t)
{
  if (t - last_search_t_ < p_.search_retry_s) {return;}
  const double waited = t - t_search_start_;
  const int stage = waited >= p_.search_stage2_after_s ? 2 : (waited >= p_.search_stage1_after_s ? 1 : 0);
  double r0 = p_.search_radius;
  if (search_reason_ == "lost") {r0 += p_.lost_radius_rate * std::max(0.0, t - t_last_good_);}
  r0 = std::min(r0, p_.search_max_radius);
  SearchRequest rq;
  rq.floor = search_floor_;
  rq.seeds = search_seeds_;
  rq.stage = stage;
  rq.global = stage >= 2;
  rq.radius = stage == 0 ? r0 : std::min(p_.search_max_radius, r0 * p_.search_stage1_radius_mult);
  rq.yaw_range = stage == 0 ? M_PI / 4 : M_PI / 2;
  if (stage != stage_) {
    stage_ = stage;
    act(CoordAction::Event, t, search_floor_, std::string("search escalated to stage ") + std::to_string(stage) +
      (stage == 1 ? " (wider radius, yaw +-90 deg)" : " (whole floor, full yaw)"));
  }
  const SearchOutcome o = p_.search_fn(rq);
  if (!o.ran) {return;}
  last_search_t_ = t;
  ++attempts_;
  if (o.ok) {
    act(CoordAction::Event, t, search_floor_, "search success after " + std::to_string(attempts_) + " attempt(s), stage " +
      std::to_string(stage) + ", radius " + std::to_string(rq.radius) + " m: " + o.info);
    search_inited_ = (search_reason_ != "switch");   // a re-initialisation after a loss is verified quickly; an arrival keeps the matcher grace
    Eigen::Isometry3d P = o.pose;
    if (static_cast<size_t>(search_floor_) < p_.floor_z.size()) {P.translation().z() = p_.floor_z[search_floor_];}
    finishInit(t, search_floor_, P, "search " + search_reason_);
  } else if (attempts_ == 1 || attempts_ % 10 == 0) {
    act(CoordAction::Event, t, search_floor_, "search attempt " + std::to_string(attempts_) + " rejected (stage " +
      std::to_string(stage) + ", radius " + std::to_string(rq.radius) + " m): " + o.info);
  }
}

void FloorCoordinator::tick(double t)
{
  if (state_ == CoordState::Gated && p_.max_gate_s > 0.0 && (t - t_gate_) > p_.max_gate_s) {
    endGateWithoutChange(t, gate_kind_ + " gate exceeded " + std::to_string(p_.max_gate_s) + " s");
    return;
  }
  if (state_ == CoordState::WaitMap) {
    const bool map_ok = t_map_ >= 0.0 && (t - t_map_) >= p_.post_map_delay_s;
    const bool timeout = t_map_ < 0.0 && (t - t_select_) >= p_.map_wait_timeout_s;
    if (map_ok || timeout) {
      if (timeout) {act(CoordAction::Event, t, target_, "WARNING: no floor_info for floor " + std::to_string(target_) + " within timeout, sending initialpose anyway");}
      if (p_.search_enabled && p_.search_fn) {
        t_last_good_ = t;
        beginSearch(t, target_, "switch", search_seeds_);
      } else {
        finishInit(t, target_, init_pose_j_, "transformed last good pose");
      }
    }
  } else if (state_ == CoordState::Searching) {
    trySearch(t);
  } else if (state_ == CoordState::Settling && (t - t_init_) >= p_.resume_delay_s) {
    state_ = CoordState::Tracking;
    t_resume_ = t;
    verify_until_ = search_inited_ ? t + p_.verify_window_s : -1e9;
    search_inited_ = false;
    fit_hist_.clear();
    bad_since_ = -1.0;
    need_first_ = true;
    scans_since_progress_ = 0;
    act(CoordAction::Event, t, floor_, "scans resumed on floor " + std::to_string(floor_));
  } else if (state_ == CoordState::Tracking && p_.search_enabled && p_.search_fn && !need_first_ && have_pose_ &&
    scans_since_progress_ >= 3 &&
    (t - last_progress_) > (post_switch_ ? p_.post_switch_lost_timeout_s : p_.lost_timeout_s))
  {
    act(CoordAction::Event, t, floor_, "localizer lost: no pose for " + std::to_string(t - last_progress_) + " s while scans are forwarded");
    Seed sd; sd.pose = hist_.back().second; sd.label = "last_good";
    beginSearch(t, floor_, "lost", {sd});
  }
}

bool FloorCoordinator::onScan(double t_now, double stamp)
{
  if (state_ != CoordState::Tracking) {return false;}
  if (need_first_) {
    accept_from_ = stamp;
    need_first_ = false;
    last_progress_ = t_now;
    scans_since_progress_ = 0;
  }
  ++scans_since_progress_;
  return true;
}

double FloorCoordinator::suspectThreshold() const
{
  double base = p_.fit_baseline_default;
  if (fit_hist_.size() >= 20) {
    std::vector<double> v;
    for (const auto & q : fit_hist_) {v.push_back(q.second);}
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    base = v[v.size() / 2];
  }
  return std::max(p_.fit_suspect_floor, p_.fit_suspect_ratio * base);
}

void FloorCoordinator::onAlignment(double t_now, double fitness, double stamp)
{
  if (stamp >= 0.0) {
    fit_by_stamp_.emplace_back(stamp, fitness);
    while (fit_by_stamp_.size() > 40) {fit_by_stamp_.pop_front();}
  }
  const bool verifying = t_now < verify_until_;
  const double grace = verifying ? p_.verify_grace_s : p_.fit_grace_s;
  if (state_ != CoordState::Tracking || need_first_ || !have_pose_ || (t_now - t_resume_) < grace) {
    bad_since_ = -1.0;
    return;
  }
  // running healthy baseline (only scores below the current suspicion threshold feed it)
  last_fit_ = fitness;
  if (fitness <= suspectThreshold()) {
    fit_hist_.emplace_back(t_now, fitness);
    while (!fit_hist_.empty() && t_now - fit_hist_.front().first > p_.fit_baseline_s) {fit_hist_.pop_front();}
  }
  if (!(fitness > p_.fit_bad_score)) {bad_since_ = -1.0; return;}
  if (bad_since_ < 0.0) {bad_since_ = t_now;}
  const double need = verifying ? p_.verify_bad_s : p_.fit_bad_s;
  // a pose the map verification confirmed within the last second is not a lost localizer, whatever its score
  const bool confirmed = p_.verify_fn && (t_now - last_verify_ok_t_) < 1.0;
  if (t_now - bad_since_ >= need && p_.search_enabled && p_.search_fn && !confirmed) {
    char b[200];
    std::snprintf(b, sizeof b, "localizer lost: poor match (fitness %.3f > %.3f for %.1f s) while still producing poses%s", fitness,
      p_.fit_bad_score, t_now - bad_since_, verifying ? " (right after a search re-initialisation)" : "");
    act(CoordAction::Event, t_now, floor_, b);
    Seed sd; sd.pose = poseBefore(bad_since_); sd.label = "before_bad_fit";
    t_last_good_ = bad_since_;
    bad_since_ = -1.0;
    beginSearch(t_now, floor_, "lost", {sd});
  }
}

bool FloorCoordinator::onPose(double t_now, double stamp, const Eigen::Isometry3d & T)
{
  if (state_ != CoordState::Tracking || need_first_ || stamp < accept_from_ - 1e-9) {return false;}
  // Map verification of a suspicious pose (fitness of this scan far above the recent healthy level). It comes before the
  // poor-fit rule: a pose that the map confirms (degenerate corridor, fitness 0.09 with 0.2 m error) is published and is
  // not declared lost; a rejected one is withheld.
  bool verified_ok = false;
  if (p_.verify_fn && have_pose_ && (t_now - t_resume_) >= p_.verify_grace_s) {
    double fit = last_fit_;
    for (auto it = fit_by_stamp_.rbegin(); it != fit_by_stamp_.rend(); ++it) {
      if (std::abs(it->first - stamp) < 0.03) {fit = it->second; break;}
    }
    if (fit > suspectThreshold()) {
      VerifyRequest rq;
      rq.floor = floor_;
      rq.stamp = stamp;
      rq.pose = T;
      rq.base_z = static_cast<size_t>(floor_) < p_.floor_z.size() ? p_.floor_z[floor_] : T.translation().z();
      const VerifyOutcome o = p_.verify_fn(rq);
      if (o.ran) {
        const double dist = (o.best_pose.translation().head<2>() - T.translation().head<2>()).norm();
        const double dyaw = std::abs(std::atan2(std::sin(yawOf(o.best_pose) - yawOf(T)), std::cos(yawOf(o.best_pose) - yawOf(T))));
        bool better = (dist > p_.verify_min_dist || dyaw > 20.0 * M_PI / 180.0) &&
          o.best_cost < p_.verify_cost_ratio * o.loc_cost;
        const bool hopeless = o.loc_inlier < p_.verify_bad_inlier;
        // Ambiguity: in degenerate geometry (featureless corridor) a slide along the axis fits about equally well, so the
        // "best" pose is arbitrary. A correction must fit clearly better than the best candidate far from it; otherwise the
        // verification cannot tell, and is treated like an unverifiable scan: a pose that is not hopeless is published
        // (the localizer is as good as any candidate), a hopeless one is withheld (patience -> lost -> search escalation).
        if (better && o.far_cost >= 0.0 && o.far_cost < p_.verify_ambiguity_ratio * o.best_cost) {
          better = false;
          ++n_verify_ambiguous_;
        }
        if (better || hopeless) {
          ++n_verify_rejected_;
          char b[300];
          std::snprintf(b, sizeof b,
            "pose rejected by map verification (fitness %.3f > %.3f): localizer cost %.3f inlier %.2f, best nearby pose %.2f m / %.0f deg away "
            "cost %.3f inlier %.2f", fit, suspectThreshold(), o.loc_cost, o.loc_inlier, dist, dyaw * 180.0 / M_PI, o.best_cost, o.best_inlier);
          act(CoordAction::Event, t_now, floor_, b);
          if (better && o.best_cost <= p_.verify_max_cost && o.best_inlier >= p_.verify_min_inlier) {
            // correct the localizer directly (no lost search): the verified pose is a well-fitting one found in the vicinity
            search_inited_ = true;
            reject_since_ = -1.0;
            Eigen::Isometry3d P = o.best_pose;
            if (static_cast<size_t>(floor_) < p_.floor_z.size()) {P.translation().z() = p_.floor_z[floor_];}
            finishInit(t_now, floor_, P, "map verification correction");
          } else {
            // nothing acceptable nearby (yet): withhold the pose and keep verifying the next scans; the localizer may recover,
            // or a later scan gives a correction. Only a persistent rejection is a lost localizer.
            if (reject_since_ < 0.0) {reject_since_ = t_now;}
            last_progress_ = t_now;   // the localizer is alive (the verification owns the decision, not the no-pose timeout)
            scans_since_progress_ = 0;
            if (t_now - reject_since_ >= p_.verify_patience_s && p_.search_enabled && p_.search_fn) {
              Seed sd; sd.pose = poseBefore(reject_since_ - 0.5); sd.label = "before_rejected";
              t_last_good_ = reject_since_;
              reject_since_ = -1.0;
              act(CoordAction::Event, t_now, floor_, "localizer lost: poses rejected by map verification for " +
                std::to_string(p_.verify_patience_s) + " s and no acceptable correction nearby");
              beginSearch(t_now, floor_, "lost", {sd});
            }
          }
          return false;
        }
        verified_ok = true;
        last_verify_ok_t_ = t_now;
        bad_since_ = -1.0;
      }
    }
    reject_since_ = -1.0;
  }
  if (bad_since_ >= 0.0 && !verified_ok) {return false;}   // the localizer itself reports a poor match: do not publish / remember this pose
  hist_.emplace_back(stamp, T);
  while (!hist_.empty() && stamp - hist_.front().first > p_.history_s) {hist_.pop_front();}
  have_pose_ = true;
  hint_T_ = T;
  hint_floor_ = floor_;
  have_hint_ = true;
  last_progress_ = t_now;
  t_last_good_ = t_now;
  scans_since_progress_ = 0;
  post_switch_ = false;
  return true;
}

// ---------------------------------------------------------------------------------------------------------------

static Eigen::Isometry3d pose4(double theta, double x, double y, double z)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, z);
  return T;
}

CoordinatorParams loadCoordinatorParamsFromMap(const std::string & map_dir)
{
  namespace fs = std::filesystem;
  CoordinatorParams p;
  YAML::Node man = YAML::LoadFile((fs::path(map_dir) / "manifest.yaml").string());
  const size_t n = man["floors"].size();
  p.T_map_floor.assign(n, Eigen::Isometry3d::Identity());
  p.floor_z.assign(n, 0.0);
  const fs::path ft = fs::path(map_dir) / "fused" / "floor_transforms.yaml";
  std::vector<bool> have(n, false);
  if (fs::exists(ft)) {
    YAML::Node y = YAML::LoadFile(ft.string());
    for (const auto & f : y["floors"]) {
      const size_t i = f["floor"].as<size_t>();
      if (i >= n) {continue;}
      const auto t = f["t"].as<std::vector<double>>();
      p.T_map_floor[i] = pose4(f["theta"].as<double>(), t[0], t[1], t[2]);
      have[i] = true;
    }
  }
  for (size_t i = 0; i < n; ++i) {
    char d[32];
    std::snprintf(d, sizeof d, "floor_%03zu", i);
    if (!have[i]) {
      YAML::Node md = YAML::LoadFile((fs::path(map_dir) / d / "metadata.yaml").string());
      const auto t = md["placement"]["t"].as<std::vector<double>>();
      p.T_map_floor[i] = pose4(md["placement"]["theta"].as<double>(), t[0], t[1], t[2]);
    }
    std::ifstream kf(fs::path(map_dir) / d / "keyframes.csv");
    if (!kf) {throw std::runtime_error(std::string("cannot read keyframes of ") + d);}
    std::string line;
    std::getline(kf, line);
    std::vector<double> zs;
    while (std::getline(kf, line)) {
      std::stringstream ss(line);
      std::string c;
      std::vector<std::string> v;
      while (std::getline(ss, c, ',')) {v.push_back(c);}
      if (v.size() >= 6) {zs.push_back(std::stod(v[5]));}
    }
    if (zs.empty()) {throw std::runtime_error(std::string("no keyframes in ") + d);}
    std::nth_element(zs.begin(), zs.begin() + zs.size() / 2, zs.end());
    p.floor_z[i] = zs[zs.size() / 2];
  }
  return p;
}

}  // namespace storeyloc
