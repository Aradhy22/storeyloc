// Dev tool: replay a CSV event stream through the FloorBelief library (fast parameter tuning).
// CSV lines:  P,t,pressure_pa | I,t,ax,ay,az,qx,qy,qz,qw | X,t,x,y     (time-ordered)
// usage: replay_csv events.csv [--zones file.yaml] [--ungated] [--ref-start s] [key=value ...]
// Prints: t,floor,height,vz,confidence,state,in_zone   (one line per pressure sample)
#include <fstream>
#include <iostream>
#include <sstream>

#include "storeyloc_floor_belief/floor_belief.hpp"

int main(int argc, char ** argv)
{
  if (argc < 2) {return 1;}
  storeyloc::FloorBeliefParams p;
  for (int i = 2; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--zones") {p.zones = storeyloc::loadZonesYaml(argv[++i]);}
    else if (a == "--ungated") {p.use_zones = false;}
    else if (a == "--ref-start") {p.ref_start_s = std::stod(argv[++i]);}
    else {
      const auto eq = a.find('=');
      const std::string k = a.substr(0, eq);
      const double v = std::stod(a.substr(eq + 1));
      if (k == "accel_sigma") {p.accel_sigma = v;}
      else if (k == "accel_bias_walk") {p.accel_bias_walk = v;}
      else if (k == "emission_sigma") {p.emission_sigma = v;}
      else if (k == "leave_rate_zone") {p.leave_rate_zone = v;}
      else if (k == "moving_speed_hi") {p.moving_speed_hi = v;}
      else if (k == "moving_speed_lo") {p.moving_speed_lo = v;}
      else if (k == "moving_release_s") {p.moving_release_s = v;}
      else if (k == "gravity") {p.gravity = v;}
      else if (k == "anchor_tau_s") {p.anchor_tau_s = v;}
      else if (k == "evidence_scale") {p.evidence_scale = v;}
      else if (k == "enter_min_rise_m") {p.enter_min_rise_m = v;}
      else if (k == "enter_dip_s") {p.enter_dip_s = v;}
      else if (k == "fast_speed") {p.fast_speed = v;}
      else if (k == "fast_rise_m") {p.fast_rise_m = v;}
      else if (k == "fast_confirm_s") {p.fast_confirm_s = v;}
      else if (k == "arrive_speed") {p.arrive_speed = v;}
      else if (k == "arrive_band") {p.arrive_band = v;}
      else if (k == "enter_window_s") {p.enter_window_s = v;}
      else if (k == "enter_confirm_s") {p.enter_confirm_s = v;}
      else if (k == "refractory_s") {p.refractory_s = v;}
      else if (k == "refractory_rise_m") {p.refractory_rise_m = v;}
      else if (k == "transition_far_band") {p.transition_far_band = v;}
      else if (k == "zev_enabled") {p.zev_enabled = v != 0.0;}
      else if (k == "zev_enter_m") {p.zev_enter_m = v;}
      else if (k == "zev_confirm_s") {p.zev_confirm_s = v;}
      else if (k == "zev_hold_s") {p.zev_hold_s = v;}
      else if (k == "zev_min_rise_m") {p.zev_min_rise_m = v;}
      else if (k == "stop_max_v") {p.stop_max_v = v;}
      else if (k == "stop_quiet_s") {p.stop_quiet_s = v;}
      else if (k == "elevator_commit_frac") {p.elevator_commit_frac = v;}
      else if (k == "far_latch_s") {p.far_latch_s = v;}
      else if (k == "anchor_free_outside_zones") {p.anchor_free_outside_zones = v != 0.0;}
      else if (k == "h1") {p.floor_heights[1] = v;}
      else if (k == "h2") {p.floor_heights[2] = v;}
      else if (k == "initial_floor") {p.initial_floor = static_cast<int>(v);}
      else if (k == "ref_start") {p.ref_start_s = v;}
      else {std::cerr << "unknown key " << k << "\n"; return 2;}
    }
  }
  storeyloc::FloorBelief fb(p);
  std::ifstream f(argv[1]);
  std::string line;
  std::cout << "t,floor,height,vz,conf,state,in_zone,kind,moving,bias\n";
  while (std::getline(f, line)) {
    std::istringstream ss(line);
    std::string tag, tok;
    std::vector<double> v;
    std::getline(ss, tag, ',');
    while (std::getline(ss, tok, ',')) {v.push_back(std::stod(tok));}
    if (tag == "P") {
      const auto & o = fb.onPressure(v[0], v[1]);
      std::cout << v[0] << ',' << o.floor << ',' << o.height << ',' << o.vertical_velocity << ','
                << o.confidence << ',' << o.state << ',' << o.in_zone << ',' << o.kind << ',' << o.moving << ',' << o.baro_bias << '\n';
      for (const auto & e : fb.takeEvents()) {std::cerr << "EVENT t=" << e.t << " " << e.from << "->" << e.to << " " << e.kind << "\n";}
    } else if (tag == "I") {
      fb.onImu(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], true);
    } else if (tag == "X") {
      fb.onPosition(v[0], v[1], v[2], v.size() > 4 ? static_cast<int>(v[4]) : -1, v.size() > 3 ? v[3] : std::nan(""));
    }
  }
  return 0;
}
