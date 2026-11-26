#include "storeyloc_multifloor/hypothesis_set.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace storeyloc
{

namespace
{
double yawOf(const Eigen::Isometry3d & T) {return std::atan2(T.linear()(1, 0), T.linear()(0, 0));}
double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}
bool close(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b, double d, double yaw)
{
  return (a.translation().head<2>() - b.translation().head<2>()).norm() <= d && std::abs(wrap(yawOf(a) - yawOf(b))) <= yaw;
}
}  // namespace

std::string hypSourceString(unsigned s)
{
  std::string o;
  auto add = [&](const char * n) {if (!o.empty()) {o += "+";} o += n;};
  if (s & kSrcCamera) {add("camera");}
  if (s & kSrcGrid) {add("grid");}
  if (s & kSrcLocal) {add("local");}
  if (s & kSrcTracked) {add("tracked");}
  return o.empty() ? "none" : o;
}

double Hypothesis::meanCost() const
{
  if (costs.empty()) {return 1e9;}
  double s = 0;
  for (double c : costs) {s += c;}
  return s / static_cast<double>(costs.size());
}

HypothesisSet::HypothesisSet(const HypothesisParams & p)
: p_(p) {}

void HypothesisSet::reset()
{
  h_.clear();
  started_ = false;
  have_prev_odom_ = false;
  odom_used_ = false;
  travel_ = rot_ = 0.0;
  stamp_ = 0.0;
  notes_.clear();
}

bool HypothesisSet::holdOk(const Hypothesis & h) const
{
  return h.meanCost() <= p_.marginal_hold_mean_cost && h.last_inlier >= p_.marginal_hold_min_inlier && h.last_cost <= p_.marginal_hold_scan_cost;
}

std::vector<std::string> HypothesisSet::takeNotes()
{
  std::vector<std::string> out;
  out.swap(notes_);
  return out;
}

int HypothesisSet::aliveCount() const
{
  int n = 0;
  for (const auto & h : h_) {n += h.alive ? 1 : 0;}
  return n;
}

void HypothesisSet::advance(double stamp, const Eigen::Isometry3d * odom, const HypRefineFn & refine)
{
  Eigen::Isometry3d rel = Eigen::Isometry3d::Identity();
  if (odom) {
    if (have_prev_odom_) {
      rel = prev_odom_.inverse() * (*odom);
      travel_ += rel.translation().norm();
      rot_ += std::abs(wrap(yawOf(rel)));
      odom_used_ = true;
    }
    prev_odom_ = *odom;
    have_prev_odom_ = true;
  }
  stamp_ = stamp;
  started_ = true;
  // propagate + re-score
  for (auto & h : h_) {
    if (!h.alive) {continue;}
    h.pose = h.pose * rel;
    const HypScore s = refine ? refine(h.pose, p_.refine_radius, p_.refine_yaw) : HypScore{};
    if (!s.ok) {
      if (h.hold_since >= 0.0) {
        char nb[200];
        std::snprintf(nb, sizeof nb, "accept hold broken (hypothesis #%d has no valid score on this scan, held %.1f s): the deferral restarts",
          h.id, stamp - h.hold_since);
        notes_.push_back(nb);
        h.hold_since = -1.0;
      }
      if (++h.fail_streak >= p_.prune_k) {h.alive = false; h.death = "no valid score";}
      continue;
    }
    h.pose = s.pose;
    h.last_cost = s.cost;
    h.last_inlier = s.inlier;
    h.flat_delta = s.flat_delta;
    ++h.n_scans;
    h.costs.push_back(s.cost);
    while (static_cast<int>(h.costs.size()) > p_.window_scans) {h.costs.pop_front();}
    if (h.hold_since >= 0.0 && !holdOk(h)) {   // the marginal fit stopped holding: start over (re-armed by decide() once the checks pass again)
      char nb[260];
      std::snprintf(nb, sizeof nb, "accept hold broken (hypothesis #%d: cost %.3f, window mean %.3f, inlier %.2f after %.1f s of %.1f s): the deferral restarts",
        h.id, s.cost, h.meanCost(), s.inlier, stamp - h.hold_since, p_.marginal_hold_s);
      notes_.push_back(nb);
      h.hold_since = -1.0;
    }
    const bool ok = s.cost <= p_.keep_max_cost && s.inlier >= p_.keep_min_inlier;
    h.fail_streak = ok ? 0 : h.fail_streak + 1;
    if (h.fail_streak >= p_.prune_k) {h.alive = false; h.death = "fails the fit ceilings";}
  }
  // ratio pruning against the best live hypothesis
  double best = 1e9;
  for (const auto & h : h_) {if (h.alive && h.n_scans > 0) {best = std::min(best, h.last_cost);}}
  for (auto & h : h_) {
    if (!h.alive || h.n_scans == 0) {continue;}
    const bool worse = h.last_cost > p_.prune_ratio * best && h.last_cost > best + p_.prune_abs;
    h.ratio_streak = worse ? h.ratio_streak + 1 : 0;
    if (h.ratio_streak >= p_.prune_k) {h.alive = false; h.death = "much worse than the best";}
  }
  mergeDuplicates();
  h_.erase(std::remove_if(h_.begin(), h_.end(), [](const Hypothesis & h) {return !h.alive;}), h_.end());
}

void HypothesisSet::addVote(Hypothesis & h, double stamp) const
{
  if (stamp < 0.0) {return;}
  for (double v : h.vote_stamps) {
    if (std::abs(v - stamp) < p_.camera_vote_gap_s - 1e-6) {return;}   // the same frame (or a burst of it): not a new confirmation
  }
  h.vote_stamps.push_back(stamp);
  h.camera_votes = static_cast<int>(h.vote_stamps.size());
}

void HypothesisSet::mergeDuplicates()
{
  for (size_t i = 0; i < h_.size(); ++i) {
    if (!h_[i].alive) {continue;}
    for (size_t j = i + 1; j < h_.size(); ++j) {
      if (!h_[j].alive || !close(h_[i].pose, h_[j].pose, p_.merge_dist, p_.merge_yaw)) {continue;}
      Hypothesis & keep = h_[i];   // the older one (lower index) survives
      keep.sources |= h_[j].sources;
      for (double vs : h_[j].vote_stamps) {addVote(keep, vs);}   // distinct frames only: the SAME frame behind both is one vote
      keep.born_stamp = std::min(keep.born_stamp, h_[j].born_stamp);
      keep.travel_born = std::min(keep.travel_born, h_[j].travel_born);
      keep.rot_born = std::min(keep.rot_born, h_[j].rot_born);
      h_[j].alive = false;
      h_[j].death = "merged";
    }
  }
}

void HypothesisSet::capSize()
{
  while (static_cast<int>(h_.size()) > p_.max_hypotheses) {
    auto worst = std::max_element(h_.begin(), h_.end(), [](const Hypothesis & a, const Hypothesis & b) {
      return a.meanCost() < b.meanCost();
    });
    h_.erase(worst);
  }
}

bool HypothesisSet::propose(const HypProposal & pr, std::string * why)
{
  if (pr.cost > p_.propose_max_cost || pr.inlier < p_.propose_min_inlier) {
    if (why) {*why = "proposal fails the proposal ceiling";}
    return false;
  }
  for (auto & h : h_) {
    if (!h.alive || !close(h.pose, pr.pose, p_.merge_dist, p_.merge_yaw)) {continue;}
    h.sources |= pr.source;
    if ((pr.source & kSrcCamera) && pr.vote_stamp >= 0.0) {addVote(h, pr.vote_stamp);}
    if (why) {*why = "merged into hypothesis " + std::to_string(h.id);}
    return true;
  }
  Hypothesis h;
  h.id = next_id_++;
  h.pose = pr.pose;
  h.sources = pr.source;
  h.n_scans = 1;
  h.costs.push_back(pr.cost);
  h.last_cost = pr.cost;
  h.last_inlier = pr.inlier;
  h.flat_delta = pr.flat_delta;
  h.born_stamp = stamp_;
  h.travel_born = travel_;
  h.rot_born = rot_;
  if ((pr.source & kSrcCamera) && pr.vote_stamp >= 0.0) {addVote(h, pr.vote_stamp);}
  h_.push_back(h);
  capSize();
  if (why) {*why = "new hypothesis " + std::to_string(h.id);}
  return true;
}

HypDecision HypothesisSet::decide()
{
  HypDecision d;
  Hypothesis * best = nullptr;
  int alive = 0;
  for (auto & h : h_) {
    if (!h.alive) {continue;}
    ++alive;
    if (!best || h.meanCost() < best->meanCost()) {best = &h;}
  }
  if (!best) {d.kind = HypDecision::Empty; d.why = "no live hypothesis"; return d;}
  d.kind = HypDecision::Waiting;
  d.best = best->id;
  d.pose = best->pose;
  d.sources = best->sources;
  char b[360];
  if (best->n_scans < p_.min_scans) {d.why = "best hypothesis scored on too few scans"; return d;}
  if (best->last_cost > p_.accept_max_cost || best->meanCost() > p_.accept_max_cost || best->last_inlier < p_.accept_min_inlier) {
    std::snprintf(b, sizeof b, "best fails the strict ceilings (cost %.3f mean %.3f inlier %.2f)", best->last_cost, best->meanCost(),
      best->last_inlier);
    d.why = b;
    return d;
  }
  const double ref = std::max(best->meanCost(), p_.cost_floor);
  int rivals = 0;
  double rival_best = 1e9;
  for (const auto & h : h_) {
    if (!h.alive || h.id == best->id) {continue;}
    if (h.meanCost() < p_.accept_cum_ratio * ref) {++rivals;}
    rival_best = std::min(rival_best, h.meanCost());
  }
  if (rivals > 0) {
    std::snprintf(b, sizeof b, "ambiguous: %d other live hypothesis(es) fit comparably (best mean %.3f, closest rival %.3f)", rivals,
      best->meanCost(), rival_best);
    d.why = b;
    return d;
  }
  const bool motion = (travel_ - best->travel_born) >= p_.min_travel_m || (rot_ - best->rot_born) >= p_.min_rotation;
  const bool camera = best->camera_votes >= p_.camera_confirms;
  const bool stat = (stamp_ - best->born_stamp) >= p_.static_s && best->n_scans >= p_.static_scans;
  if (!motion && !camera && !stat) {
    std::snprintf(b, sizeof b, "evidence too short (travel %.2f m, %d camera confirmation(s), alive %.1f s, %d scans)",
      travel_ - best->travel_born, best->camera_votes, stamp_ - best->born_stamp, best->n_scans);
    d.why = b;
    return d;
  }
  // A fit that is flat along an axis cannot localize along it: time alone is never evidence there. A flat best waits for
  // independent evidence: >= camera_confirms distinct camera frames agreeing with it, or a scan that is not flat (the latest
  // scan of the best decides, so a feature coming into view releases it through this very check).
  const bool flat = best->flat_delta < p_.flat_abs;
  if (flat && !camera) {
    std::snprintf(b, sizeof b, "degenerate: the fit is flat along an axis (cost rise %.4f m shifted), no independent evidence yet (%d of %d camera "
      "confirmations, no non-flat scan); waiting %.0f s so far, travel %.1f m",
      best->flat_delta, best->camera_votes, p_.camera_confirms, stamp_ - best->born_stamp, travel_ - best->travel_born);
    d.why = b;
    return d;
  }
  // Marginal-acceptance hold: every check above passed, but a fit at the edge of the strict ceilings (a look-alike place) must keep
  // fitting for marginal_hold_s before it is accepted. A fit outside the band is accepted at once (exactly the baseline behaviour).
  bool held_marginal = false;
  if (p_.marginal_enabled && best->meanCost() > p_.marginal_cost_above && best->last_inlier <= p_.marginal_inlier_at_most) {
    if (best->hold_since < 0.0) {
      best->hold_since = stamp_;
      std::snprintf(b, sizeof b, "accept deferred (marginal fit cost %.3f inlier %.2f): holding %.1f s", best->meanCost(), best->last_inlier,
        p_.marginal_hold_s);
      notes_.push_back(b);
    }
    const double held = stamp_ - best->hold_since;
    if (held < p_.marginal_hold_s - 1e-9) {
      std::snprintf(b, sizeof b, "marginal fit (cost %.3f inlier %.2f) must hold for %.1f s, held %.1f s", best->meanCost(), best->last_inlier,
        p_.marginal_hold_s, held);
      d.why = b;
      return d;
    }
    held_marginal = true;
    std::snprintf(b, sizeof b, "accepted after hold (marginal fit cost %.3f inlier %.2f held %.1f s)", best->meanCost(), best->last_inlier, held);
    notes_.push_back(b);
  }
  d.kind = HypDecision::Accept;
  d.held_marginal = held_marginal;
  std::snprintf(b, sizeof b, "%s; %d live; cost %.3f inlier %.2f; evidence: %s%s%s travel %.2f m, %d camera confirmation(s), %d scans over %.1f s%s%s",
    hypSourceString(best->sources).c_str(), alive, best->meanCost(), best->last_inlier, motion ? "motion " : "", camera ? "camera " : "",
    stat ? "stationary " : "", travel_ - best->travel_born, best->camera_votes, best->n_scans, stamp_ - best->born_stamp,
    flat ? " (flat fit accepted on camera confirmation)" : "", held_marginal ? " (marginal fit accepted after its hold)" : "");
  d.why = b;
  return d;
}

const Hypothesis * HypothesisSet::bestWithSource(unsigned source) const
{
  const Hypothesis * best = nullptr;
  for (const auto & h : h_) {
    if (!h.alive || !(h.sources & source)) {continue;}
    if (!best || h.meanCost() < best->meanCost()) {best = &h;}
  }
  return best;
}

std::string HypothesisSet::summary() const
{
  std::string o;
  char b[120];
  int n = 0;
  for (const auto & h : h_) {
    if (!h.alive) {continue;}
    if (n++ >= 6) {o += " ..."; break;}
    std::snprintf(b, sizeof b, " [#%d %s (%.1f,%.1f) c%.3f i%.2f v%d]", h.id, hypSourceString(h.sources).c_str(), h.pose.translation().x(),
      h.pose.translation().y(), h.meanCost(), h.last_inlier, h.camera_votes);
    o += b;
  }
  return std::to_string(aliveCount()) + " live:" + o;
}

}  // namespace storeyloc
