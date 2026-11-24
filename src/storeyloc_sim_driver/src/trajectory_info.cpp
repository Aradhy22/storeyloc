// Prints duration and piece breakdown: trajectory_info <scenario.yaml> <building.json>
#include <cstdio>
#include "storeyloc_sim_driver/scenario_io.hpp"

int main(int argc, char ** argv)
{
  if (argc < 3) {std::fprintf(stderr, "usage: %s scenario.yaml building.json\n", argv[0]); return 1;}
  try {
    const auto sc = storeyloc::loadScenario(argv[1]);
    const auto b = storeyloc::loadBuilding(argv[2]);
    const auto tr = storeyloc::Trajectory::build(sc, b, [] {storeyloc::Params p; p.has_initial_pose = true; return p;}());
    std::printf("duration_s %.2f\n", tr.duration());
  } catch (const std::exception & e) {std::fprintf(stderr, "error: %s\n", e.what()); return 2;}
  return 0;
}
