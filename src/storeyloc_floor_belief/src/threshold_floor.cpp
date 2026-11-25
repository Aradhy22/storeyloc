#include "storeyloc_floor_belief/threshold_floor.hpp"

#include <cmath>

namespace storeyloc
{

ThresholdFloor::ThresholdFloor(const ThresholdParams & p)
: p_(p), ref_(p.pa_per_m, p.ref_init_s, p.ref_start_s), floor_(p.initial_floor)
{
  const size_t n = p_.floor_heights.size();
  out_.floor = floor_;
  out_.probabilities.assign(n, 0.0);
  out_.probabilities[floor_] = 1.0;
  out_.height = p_.floor_heights[floor_];
}

const FloorBeliefOutput & ThresholdFloor::onPressure(double t, double pa)
{
  out_.t = t;
  if (!ref_.update(t, pa)) {return out_;}
  out_.ready = true;
  const double h = p_.floor_heights[p_.initial_floor] + ref_.height(pa);
  win_.emplace_back(t, h);
  sum_ += h;
  while (win_.size() > 1 && t - win_.front().first > p_.window_s) {
    sum_ -= win_.front().second;
    win_.pop_front();
  }
  const double hs = sum_ / static_cast<double>(win_.size());
  const double span = win_.back().first - win_.front().first;
  out_.vertical_velocity = span > 0.2 ? (win_.back().second - win_.front().second) / span : 0.0;
  out_.height = hs;
  for (size_t f = 0; f < p_.floor_heights.size(); ++f) {
    if (static_cast<int>(f) != floor_ && std::abs(hs - p_.floor_heights[f]) < p_.enter_band) {
      FloorEvent e;
      e.t = t;
      e.from = floor_;
      e.to = static_cast<int>(f);
      e.kind = "unknown";
      events_.push_back(e);
      floor_ = e.to;
      break;
    }
  }
  out_.floor = floor_;
  std::fill(out_.probabilities.begin(), out_.probabilities.end(), 0.0);
  out_.probabilities[floor_] = 1.0;
  out_.confidence = 1.0;
  out_.entropy = 0.0;
  const bool near = std::abs(hs - p_.floor_heights[floor_]) < p_.enter_band;
  out_.state = near ? "on_floor" : "transitioning";
  out_.kind = near ? "none" : "unknown";
  return out_;
}

std::vector<FloorEvent> ThresholdFloor::takeEvents()
{
  auto e = std::move(events_);
  events_.clear();
  return e;
}

}  // namespace storeyloc
