#pragma once
#include <deque>
#include <string>
#include <utility>
#include <vector>

#include "storeyloc_floor_belief/baro.hpp"
#include "storeyloc_floor_belief/floor_belief.hpp"

namespace storeyloc
{

struct ThresholdParams
{
  std::vector<double> floor_heights{0.0, 3.5, 7.0};
  int initial_floor{0};
  double pa_per_m{12.0};
  double ref_init_s{1.0};
  double ref_start_s{0.0};
  double enter_band{0.5};   ///< switch to a floor only when the smoothed height is within this of it
  double window_s{1.0};     ///< moving-average window on the barometric height
};

/// Baseline B0: floor = nearest nominal floor height of the smoothed barometric height, with
/// hysteresis (a new floor is adopted only once the height is within `enter_band` of it).
/// No IMU, no zones, no bias handling.
class ThresholdFloor
{
public:
  explicit ThresholdFloor(const ThresholdParams & p);
  const FloorBeliefOutput & onPressure(double t, double pressure_pa);
  const FloorBeliefOutput & output() const {return out_;}
  std::vector<FloorEvent> takeEvents();

private:
  ThresholdParams p_;
  BaroReference ref_;
  int floor_;
  std::deque<std::pair<double, double>> win_;
  double sum_{0.0};
  std::vector<FloorEvent> events_;
  FloorBeliefOutput out_;
};

}  // namespace storeyloc
