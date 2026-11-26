#include "storeyloc_sim_driver/scenario_io.hpp"

#include <fstream>
#include <stdexcept>

#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

namespace storeyloc
{

static std::array<double, 2> xy(const YAML::Node & n)
{
  if (!n.IsSequence() || n.size() != 2) {throw std::runtime_error("expected [x, y]");}
  return {n[0].as<double>(), n[1].as<double>()};
}

Scenario loadScenario(const std::string & path)
{
  YAML::Node root = YAML::LoadFile(path);
  Scenario sc;
  YAML::Node segs;
  if (root.IsMap()) {
    if (root["start"]) {
      const auto st = root["start"];
      if (st["floor"]) {sc.start.floor = st["floor"].as<int>();}
      if (st["xy"]) {const auto p = xy(st["xy"]); sc.start.x = p[0]; sc.start.y = p[1];}
      if (st["yaw_deg"]) {sc.start.yaw_deg = st["yaw_deg"].as<double>();}
    }
    segs = root["segments"];
  } else {
    segs = root;
  }
  if (!segs || !segs.IsSequence()) {throw std::runtime_error("scenario has no segment list");}
  for (const auto & item : segs) {
    if (!item.IsMap() || item.size() != 1) {throw std::runtime_error("each segment must be a single-key map");}
    const std::string key = item.begin()->first.as<std::string>();
    const YAML::Node v = item.begin()->second;
    Segment s;
    if (key == "hold") {
      s.type = Segment::HOLD; s.seconds = v["seconds"].as<double>();
    } else if (key == "walk") {
      s.type = Segment::WALK; s.pts.push_back(xy(v["to"]));
      if (v["speed"]) {s.speed = v["speed"].as<double>();}
    } else if (key == "turn") {
      s.type = Segment::TURN; s.yaw_deg = v["yaw_deg"].as<double>();
    } else if (key == "stairs") {
      s.type = Segment::STAIRS; s.to_floor = v["to_floor"].as<int>();
      for (const auto & p : v["path"]) {s.pts.push_back(xy(p));}
      if (v["speed"]) {s.speed = v["speed"].as<double>();}
    } else if (key == "cruise") {
      // rest -> constant-speed cruise -> rest along a polyline (smooth velocity ramps)
      s.type = Segment::CRUISE;
      for (const auto & p : v["path"]) {s.pts.push_back(xy(p));}
      if (v["speed"]) {s.speed = v["speed"].as<double>();}
      if (v["ramp"]) {s.ramp = v["ramp"].as<double>();}
      if (v["fillet"]) {s.fillet = v["fillet"].as<double>();}
    } else if (key == "elevator") {
      s.type = Segment::ELEVATOR; s.to_floor = v["to_floor"].as<int>();
      if (v["door_wait"]) {s.door_wait = v["door_wait"].as<double>();}
    } else {
      throw std::runtime_error("unknown segment type: " + key);
    }
    sc.segments.push_back(s);
  }
  return sc;
}

Building loadBuilding(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {throw std::runtime_error("cannot open building json: " + path);}
  const auto j = nlohmann::json::parse(f);
  Building b;
  for (const auto & fl : j.at("floors")) {
    const size_t idx = fl.at("index").get<size_t>();
    if (b.floor_z.size() <= idx) {b.floor_z.resize(idx + 1, 0.0);}
    b.floor_z[idx] = fl.at("z_floor").get<double>();
  }
  const auto & e = j.at("elevator");
  const char * key = e.contains("shaft_center_xy") ? "shaft_center_xy" :
    (e.contains("center_xy") ? "center_xy" : nullptr);
  if (!key) {
    throw std::runtime_error("building json: elevator has neither 'shaft_center_xy' nor 'center_xy'");
  }
  b.elev_x = e.at(key).at(0).get<double>();
  b.elev_y = e.at(key).at(1).get<double>();
  const auto & c = e.at("cabin_z_per_floor");
  if (c.is_array()) {
    for (const auto & v : c) {b.cabin_z_per_floor.push_back(v.get<double>());}
  } else {  // object keyed by floor index
    for (auto it = c.begin(); it != c.end(); ++it) {
      const size_t idx = std::stoul(it.key());
      if (b.cabin_z_per_floor.size() <= idx) {b.cabin_z_per_floor.resize(idx + 1, 0.0);}
      b.cabin_z_per_floor[idx] = it.value().get<double>();
    }
  }
  if (j.contains("rig") && j["rig"].contains("model_offset")) {
    const auto & o = j["rig"]["model_offset"];
    b.off_x = o.at(0).get<double>(); b.off_y = o.at(1).get<double>(); b.off_z = o.at(2).get<double>();
  }
  return b;
}

}  // namespace storeyloc
