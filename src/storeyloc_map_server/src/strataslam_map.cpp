#include "storeyloc_map_server/strataslam_map.hpp"

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <functional>
#include <map>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace fs = std::filesystem;

namespace storeyloc
{

FrameSource parseFrameSource(const std::string & s)
{
  if (s == "fused") {return FrameSource::Fused;}
  if (s == "placement") {return FrameSource::Placement;}
  if (s == "floor_local") {return FrameSource::FloorLocal;}
  throw std::invalid_argument("frame_source must be fused|placement|floor_local, got '" + s + "'");
}

std::string toString(FrameSource f)
{
  switch (f) {
    case FrameSource::Fused: return "fused";
    case FrameSource::Placement: return "placement";
    default: return "floor_local";
  }
}

namespace
{

YAML::Node loadYaml(const fs::path & p)
{
  if (!fs::exists(p)) {throw std::runtime_error("missing file: " + p.string());}
  try {
    return YAML::LoadFile(p.string());
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("cannot parse " + p.string() + ": " + e.what());
  }
}

// Pose4 (yaw about z, translation) -> T_map_floor
Eigen::Isometry3d pose4(double theta, double x, double y, double z)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, z);
  return T;
}

bool readPose4(const YAML::Node & n, Eigen::Isometry3d & out)
{
  if (!n || n.IsNull() || !n["theta"] || !n["t"] || n["t"].size() != 3) {return false;}
  out = pose4(n["theta"].as<double>(), n["t"][0].as<double>(), n["t"][1].as<double>(),
      n["t"][2].as<double>());
  return true;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr loadPcd(const fs::path & p)
{
  pcl::PCLPointCloud2 blob;
  if (pcl::io::loadPCDFile(p.string(), blob) < 0) {
    throw std::runtime_error("cannot read PCD: " + p.string());
  }
  pcl::PointCloud<pcl::PointXYZI>::Ptr c(new pcl::PointCloud<pcl::PointXYZI>);
  bool has_i = false;
  for (const auto & f : blob.fields) {has_i = has_i || f.name == "intensity";}
  if (has_i) {
    pcl::fromPCLPointCloud2(blob, *c);
  } else {  // xyz[rgb] maps: intensity 0
    pcl::PointCloud<pcl::PointXYZ> xyz;
    pcl::fromPCLPointCloud2(blob, xyz);
    c->resize(xyz.size());
    for (size_t i = 0; i < xyz.size(); ++i) {
      (*c)[i].x = xyz[i].x; (*c)[i].y = xyz[i].y; (*c)[i].z = xyz[i].z; (*c)[i].intensity = 0.f;
    }
  }
  return c;
}

std::vector<Keyframe> loadKeyframes(const fs::path & p)
{
  std::ifstream f(p);
  if (!f) {throw std::runtime_error("missing file: " + p.string());}
  std::vector<Keyframe> out;
  std::string line;
  std::getline(f, line);  // header
  while (std::getline(f, line)) {
    if (line.empty()) {continue;}
    std::stringstream ss(line);
    std::string tok;
    std::vector<std::string> cols;
    while (std::getline(ss, tok, ',')) {cols.push_back(tok);}
    if (cols.size() != 10) {
      throw std::runtime_error("keyframes.csv expects 10 columns: " + p.string());
    }
    Keyframe k;
    k.id = std::stoi(cols[0]);
    k.stamp_ns = std::stoll(cols[1]);
    k.pose.translation() = Eigen::Vector3d(
      std::stod(cols[3]), std::stod(cols[4]), std::stod(cols[5]));
    Eigen::Quaterniond q(std::stod(cols[9]), std::stod(cols[6]), std::stod(cols[7]),
      std::stod(cols[8]));
    q.normalize();
    k.pose.linear() = q.toRotationMatrix();
    out.push_back(k);
  }
  return out;
}

// Connected components of the keyframe graph over odometry and loop edges (bridge edges are weak links between
// sessions and do not connect). Returns the component index per keyframe (parallel to ids) and the count;
// false if edges.csv is missing.
bool keyframeComponents(
  const fs::path & edges_csv, const std::vector<int> & ids, std::vector<int> & comp, int & n_comp)
{
  std::ifstream f(edges_csv);
  if (!f) {return false;}
  std::map<int, int> parent;
  for (int id : ids) {parent[id] = id;}
  std::function<int(int)> find = [&](int a) {
      while (parent[a] != a) {parent[a] = parent[parent[a]]; a = parent[a];}
      return a;
    };
  std::string line;
  std::getline(f, line);  // header
  while (std::getline(f, line)) {
    std::stringstream ss(line);
    std::string type, from, to;
    std::getline(ss, type, ',');
    std::getline(ss, from, ',');
    std::getline(ss, to, ',');
    if (type != "odometry" && type != "loop") {continue;}
    try {
      const int a = std::stoi(from), b = std::stoi(to);
      if (parent.count(a) && parent.count(b)) {parent[find(a)] = find(b);}
    } catch (const std::exception &) {continue;}
  }
  std::map<int, int> index;
  comp.assign(ids.size(), 0);
  for (size_t i = 0; i < ids.size(); ++i) {
    const int r = find(ids[i]);
    auto it = index.emplace(r, static_cast<int>(index.size())).first;
    comp[i] = it->second;
  }
  n_comp = static_cast<int>(index.size());
  return true;
}

}  // namespace

pcl::PointCloud<pcl::PointXYZI>::Ptr voxelDownsample(
  const pcl::PointCloud<pcl::PointXYZI> & in, double leaf)
{
  pcl::PointCloud<pcl::PointXYZI>::Ptr out(new pcl::PointCloud<pcl::PointXYZI>);
  if (leaf <= 0.0 || in.empty()) {
    *out = in;
    return out;
  }
  pcl::VoxelGrid<pcl::PointXYZI> vg;
  vg.setLeafSize(leaf, leaf, leaf);
  pcl::PointCloud<pcl::PointXYZI>::Ptr src(new pcl::PointCloud<pcl::PointXYZI>(in));
  vg.setInputCloud(src);
  vg.filter(*out);
  return out;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr cropZ(
  const pcl::PointCloud<pcl::PointXYZI> & in, double z_lo, double z_hi)
{
  pcl::PointCloud<pcl::PointXYZI>::Ptr out(new pcl::PointCloud<pcl::PointXYZI>);
  out->reserve(in.size());
  for (const auto & p : in) {
    if (p.z >= z_lo && p.z <= z_hi) {out->push_back(p);}
  }
  out->width = out->size();
  out->height = 1;
  out->is_dense = in.is_dense;
  return out;
}

StrataMap StrataMap::load(const std::string & map_dir, const LoadOptions & opts)
{
  const fs::path root(map_dir);
  StrataMap m;
  const YAML::Node man = loadYaml(root / "manifest.yaml");
  if (!man["format_version"]) {throw std::runtime_error("manifest.yaml has no format_version");}
  m.format_version_ = man["format_version"].as<int>();
  if (m.format_version_ != 1) {
    throw std::runtime_error(
      "unsupported map format_version " + std::to_string(m.format_version_) +
      " (this reader only supports 1): " + map_dir);
  }
  if (!man["floors"] || !man["floors"].IsSequence() || man["floors"].size() == 0) {
    throw std::runtime_error("manifest.yaml lists no floors");
  }

  // Resolve the frame source with fallbacks.
  std::vector<Eigen::Isometry3d> fused;
  FrameSource eff = opts.frame_source;
  if (eff == FrameSource::Fused) {
    const fs::path ft = root / "fused" / "floor_transforms.yaml";
    if (fs::exists(ft)) {
      const YAML::Node n = loadYaml(ft);
      const size_t nf = man["floors"].size();
      fused.assign(nf, Eigen::Isometry3d::Identity());
      std::vector<bool> got(nf, false);
      for (const auto & e : n["floors"]) {
        const int id = e["floor"].as<int>();
        Eigen::Isometry3d T;
        if (!readPose4(e, T)) {continue;}
        for (size_t i = 0; i < nf; ++i) {
          if (man["floors"][i]["id"].as<int>() == id) {fused[i] = T; got[i] = true;}
        }
      }
      if (!std::all_of(got.begin(), got.end(), [](bool b) {return b;})) {
        throw std::runtime_error("fused/floor_transforms.yaml does not cover every floor");
      }
    } else {
      m.warnings_ += "fused/floor_transforms.yaml not found; falling back to placement. ";
      eff = FrameSource::Placement;
    }
  }
  m.effective_ = eff;

  int idx = 0;
  for (const auto & fe : man["floors"]) {
    Floor fl;
    fl.index = idx;
    fl.id = fe["id"].as<int>();
    fl.dir = fe["dir"].as<std::string>();
    const fs::path fdir = root / fl.dir;

    if (eff == FrameSource::Fused) {
      fl.T_map_floor = fused[idx];
    } else if (eff == FrameSource::Placement) {
      const fs::path mp = fdir / "metadata.yaml";
      const YAML::Node md = loadYaml(mp);
      if (!readPose4(md["placement"], fl.T_map_floor)) {
        m.warnings_ += fl.dir + ": placement is null/missing; using identity. ";
      }
    }

    fl.keyframes = loadKeyframes(fdir / "keyframes.csv");

    // Drop small keyframe groups that are not connected to the main group (tracking-lost islands).
    bool rebuild_cloud = false;
    if (opts.min_component_keyframes > 0 && !fl.keyframes.empty()) {
      std::vector<int> ids, comp;
      for (const auto & k : fl.keyframes) {ids.push_back(k.id);}
      int nc = 1;
      if (keyframeComponents(fdir / "edges.csv", ids, comp, nc)) {
        fl.n_components = nc;
        if (nc > 1) {
          std::vector<int> size(nc, 0);
          for (int c : comp) {++size[c];}
          const int main_c = static_cast<int>(
            std::max_element(size.begin(), size.end()) - size.begin());
          std::vector<bool> drop(nc, false);
          for (int c = 0; c < nc; ++c) {
            if (c == main_c) {continue;}
            if (size[c] < opts.min_component_keyframes) {
              drop[c] = true;
            } else {
              m.warnings_ += fl.dir + ": keyframe graph has a disconnected group of " +
                std::to_string(size[c]) + " keyframes (>= min_component_keyframes=" +
                std::to_string(opts.min_component_keyframes) + "), kept. ";
            }
          }
          bool any = false;
          for (int c = 0; c < nc; ++c) {any = any || drop[c];}
          bool can = any;
          if (any) {
            // the points of the dropped keyframes can only be removed from per-keyframe clouds in the base frame
            std::string cf = "sensor";
            const fs::path mp = fdir / "metadata.yaml";
            if (fs::exists(mp)) {
              const YAML::Node md = loadYaml(mp);
              if (md["cloud_frame"]) {cf = md["cloud_frame"].as<std::string>();}
            }
            if (cf != "base") {can = false;}
            for (size_t i = 0; i < ids.size() && can; ++i) {
              if (!drop[comp[i]] &&
                !fs::exists(fdir / "clouds" / (std::to_string(ids[i]) + ".pcd")))
              {
                can = false;
              }
            }
            if (!can) {
              m.warnings_ += fl.dir + ": " + std::to_string(nc - 1) +
                " disconnected keyframe group(s) found but not dropped (needs cloud_frame: base and "
                "clouds/<id>.pcd for every kept keyframe). ";
            }
          }
          if (can) {
            std::vector<Keyframe> kept;
            for (size_t i = 0; i < fl.keyframes.size(); ++i) {
              if (drop[comp[i]]) {
                fl.dropped_keyframes.push_back(fl.keyframes[i].id);
              } else {
                kept.push_back(fl.keyframes[i]);
              }
            }
            fl.keyframes = std::move(kept);
            rebuild_cloud = true;
            m.warnings_ += fl.dir + ": dropped " + std::to_string(fl.dropped_keyframes.size()) +
              " keyframe(s) in disconnected group(s) smaller than " +
              std::to_string(opts.min_component_keyframes) + ". ";
          }
        }
      }
    }
    double zsum = 0;
    for (auto & k : fl.keyframes) {
      k.pose = fl.T_map_floor * k.pose;
      zsum += k.pose.translation().z();
    }
    if (!fl.keyframes.empty()) {fl.height = zsum / fl.keyframes.size();}

    pcl::PointCloud<pcl::PointXYZI>::Ptr floor_cloud;
    const fs::path fc = fdir / "floor_cloud.pcd";
    if (fs::exists(fc) && !rebuild_cloud) {
      floor_cloud = loadPcd(fc);
    } else {
      // Optional file absent: accumulate per-keyframe clouds (cloud_frame: base) with keyframe poses.
      if (!rebuild_cloud) {
        m.warnings_ += fl.dir + ": no floor_cloud.pcd; accumulating clouds/<id>.pcd. ";
      }
      floor_cloud.reset(new pcl::PointCloud<pcl::PointXYZI>);
      // keyframe poses here are already in map frame; use floor-local pose = T^-1 * pose for clarity
      for (const auto & k : fl.keyframes) {
        const fs::path cp = fdir / "clouds" / (std::to_string(k.id) + ".pcd");
        if (!fs::exists(cp)) {continue;}
        auto c = loadPcd(cp);
        pcl::PointCloud<pcl::PointXYZI> t;
        pcl::transformPointCloud(*c, t, (fl.T_map_floor.inverse() * k.pose).matrix().cast<float>());
        *floor_cloud += t;
      }
    }

    pcl::PointCloud<pcl::PointXYZI> placed;
    pcl::transformPointCloud(*floor_cloud, placed, fl.T_map_floor.matrix().cast<float>());
    fl.cloud = voxelDownsample(placed, opts.voxel_leaf);
    fl.cloud->header.frame_id = "map";
    if (!fl.cloud->empty()) {
      fl.z_min = std::numeric_limits<double>::max();
      fl.z_max = std::numeric_limits<double>::lowest();
      for (const auto & p : *fl.cloud) {
        fl.z_min = std::min<double>(fl.z_min, p.z);
        fl.z_max = std::max<double>(fl.z_max, p.z);
      }
    }
    m.floors_.push_back(std::move(fl));
    ++idx;
  }

  const fs::path tp = root / "transitions.yaml";
  if (fs::exists(tp)) {
    const YAML::Node t = loadYaml(tp);
    if (t["transitions"]) {
      for (const auto & e : t["transitions"]) {
        Transition tr;
        tr.type = e["type"].as<std::string>();
        tr.from = e["from"].as<int>();
        tr.to = e["to"].as<int>();
        tr.kf_before = e["kf_before"].as<int>();
        tr.kf_after = e["kf_after"].as<int>();
        if (e["delta_z"] && !e["delta_z"].IsNull()) {
          tr.has_delta_z = true;
          tr.delta_z = e["delta_z"].as<double>();
        }
        m.transitions_.push_back(tr);
      }
    }
  }
  return m;
}

}  // namespace storeyloc
