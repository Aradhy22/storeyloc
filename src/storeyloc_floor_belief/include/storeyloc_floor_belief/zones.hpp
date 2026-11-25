#pragma once
#include <array>
#include <string>
#include <vector>

namespace storeyloc
{

/// A region (polygon in map x,y) where the floor can change.
struct Zone
{
  std::string name;
  std::string kind;                 ///< "stairs" | "elevator" (anything else is treated like stairs)
  std::vector<int> floors;          ///< floors connected by the zone
  std::vector<std::array<double, 2>> polygon;
  /// Floor whose own frame the polygon is expressed in (per-floor-frame zones from the map). -1: valid in any
  /// frame (single common frame, e.g. the development zones).
  int frame{-1};

  /// True if (x,y) is inside the polygon or within `margin` metres of its boundary.
  bool contains(double x, double y, double margin = 0.0) const;
  /// Floors reachable from `from` through this zone in one transition (empty if `from` not in zone).
  std::vector<int> destinations(int from) const;
};

/// YAML format:
///   zones:
///     - {name: stairs_0_1, kind: stairs, floors: [0, 1], polygon: [[x, y], ...], frame: 0}
/// `frame` (optional) = floor whose frame the polygon is in; a position is only tested against zones whose
/// frame is -1/absent or equals the floor frame the position is expressed in.
/// Throws std::runtime_error on malformed input.
std::vector<Zone> loadZonesYaml(const std::string & path);

}  // namespace storeyloc
