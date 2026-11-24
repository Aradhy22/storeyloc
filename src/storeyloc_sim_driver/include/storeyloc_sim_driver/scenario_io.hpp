#pragma once
#include <string>
#include "storeyloc_sim_driver/trajectory.hpp"

namespace storeyloc
{
// Scenario YAML: either a plain list of segments, or a map with optional
// `start: {floor, xy, yaw_deg}` and `segments: [...]`. Throws std::runtime_error.
Scenario loadScenario(const std::string & yaml_path);
Building loadBuilding(const std::string & json_path);
}  // namespace storeyloc
