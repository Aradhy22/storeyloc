#include "storeyloc_floor_belief/zones.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace storeyloc
{

static double distToSegment(double px, double py, double ax, double ay, double bx, double by)
{
  const double dx = bx - ax, dy = by - ay;
  const double l2 = dx * dx + dy * dy;
  double u = l2 > 0.0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0.0;
  u = std::clamp(u, 0.0, 1.0);
  return std::hypot(px - (ax + u * dx), py - (ay + u * dy));
}

bool Zone::contains(double x, double y, double margin) const
{
  const size_t n = polygon.size();
  if (n < 3) {return false;}
  bool inside = false;
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const auto & a = polygon[i];
    const auto & b = polygon[j];
    if (((a[1] > y) != (b[1] > y)) &&
      (x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0]))
    {
      inside = !inside;
    }
  }
  if (inside) {return true;}
  if (margin <= 0.0) {return false;}
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    if (distToSegment(x, y, polygon[j][0], polygon[j][1], polygon[i][0], polygon[i][1]) <= margin) {
      return true;
    }
  }
  return false;
}

std::vector<int> Zone::destinations(int from) const
{
  std::vector<int> out;
  if (std::find(floors.begin(), floors.end(), from) == floors.end()) {return out;}
  for (int f : floors) {
    if (f == from) {continue;}
    if (kind == "elevator" || std::abs(f - from) == 1) {out.push_back(f);}
  }
  return out;
}

std::vector<Zone> loadZonesYaml(const std::string & path)
{
  std::vector<Zone> zones;
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception & e) {
    throw std::runtime_error("cannot read zones file " + path + ": " + e.what());
  }
  if (!root["zones"] || !root["zones"].IsSequence()) {
    throw std::runtime_error("zones file " + path + " has no 'zones' list");
  }
  for (const auto & n : root["zones"]) {
    Zone z;
    z.name = n["name"] ? n["name"].as<std::string>() : "zone";
    z.kind = n["kind"].as<std::string>();
    z.floors = n["floors"].as<std::vector<int>>();
    z.frame = n["frame"] ? n["frame"].as<int>() : -1;
    for (const auto & p : n["polygon"]) {
      auto v = p.as<std::vector<double>>();
      if (v.size() != 2) {throw std::runtime_error("polygon vertex must be [x, y]");}
      z.polygon.push_back({v[0], v[1]});
    }
    if (z.polygon.size() < 3) {throw std::runtime_error("zone " + z.name + ": polygon needs >= 3 vertices");}
    zones.push_back(std::move(z));
  }
  return zones;
}

}  // namespace storeyloc
