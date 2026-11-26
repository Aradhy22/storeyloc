#include "storeyloc_multifloor/pose_search.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace storeyloc
{

void DistanceField::build(const std::vector<Eigen::Vector3d> & pts, double cell, double max_dist, size_t max_cells)
{
  d_.clear();
  if (pts.empty()) {return;}
  Eigen::Vector3d lo = pts[0], hi = pts[0];
  for (const auto & p : pts) {lo = lo.cwiseMin(p); hi = hi.cwiseMax(p);}
  lo -= Eigen::Vector3d::Constant(max_dist);
  hi += Eigen::Vector3d::Constant(max_dist);
  cell_ = cell;
  for (;;) {
    nx_ = static_cast<int>((hi.x() - lo.x()) / cell_) + 1;
    ny_ = static_cast<int>((hi.y() - lo.y()) / cell_) + 1;
    nz_ = static_cast<int>((hi.z() - lo.z()) / cell_) + 1;
    if (static_cast<size_t>(nx_) * ny_ * nz_ <= max_cells) {break;}
    cell_ *= 1.25;
  }
  origin_ = lo;
  max_ = max_dist;
  const float big = static_cast<float>(max_dist);
  d_.assign(static_cast<size_t>(nx_) * ny_ * nz_, big);
  auto idx = [&](int x, int y, int z) {return (static_cast<size_t>(z) * ny_ + y) * nx_ + x;};
  for (const auto & p : pts) {
    const int x = static_cast<int>((p.x() - lo.x()) / cell_), y = static_cast<int>((p.y() - lo.y()) / cell_),
      z = static_cast<int>((p.z() - lo.z()) / cell_);
    d_[idx(x, y, z)] = 0.0f;
  }
  // two-pass 3x3x3 chamfer
  const float c = static_cast<float>(cell_);
  struct Off {int dx, dy, dz; float w;};
  std::vector<Off> fwd, bwd;
  for (int dz = -1; dz <= 1; ++dz) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (!dx && !dy && !dz) {continue;}
        const float w = c * std::sqrt(static_cast<float>(dx * dx + dy * dy + dz * dz));
        const bool is_fwd = (dz < 0) || (dz == 0 && dy < 0) || (dz == 0 && dy == 0 && dx < 0);
        (is_fwd ? fwd : bwd).push_back({dx, dy, dz, w});
      }
    }
  }
  auto relax = [&](int x, int y, int z, const std::vector<Off> & offs) {
    float best = d_[idx(x, y, z)];
    for (const auto & o : offs) {
      const int X = x + o.dx, Y = y + o.dy, Z = z + o.dz;
      if (X < 0 || Y < 0 || Z < 0 || X >= nx_ || Y >= ny_ || Z >= nz_) {continue;}
      best = std::min(best, d_[idx(X, Y, Z)] + o.w);
    }
    d_[idx(x, y, z)] = best;
  };
  for (int z = 0; z < nz_; ++z) {for (int y = 0; y < ny_; ++y) {for (int x = 0; x < nx_; ++x) {relax(x, y, z, fwd);}}}
  for (int z = nz_ - 1; z >= 0; --z) {for (int y = ny_ - 1; y >= 0; --y) {for (int x = nx_ - 1; x >= 0; --x) {relax(x, y, z, bwd);}}}
}

double DistanceField::at(const Eigen::Vector3d & p) const
{
  const int x = static_cast<int>(std::floor((p.x() - origin_.x()) / cell_));
  const int y = static_cast<int>(std::floor((p.y() - origin_.y()) / cell_));
  const int z = static_cast<int>(std::floor((p.z() - origin_.z()) / cell_));
  if (x < 0 || y < 0 || z < 0 || x >= nx_ || y >= ny_ || z >= nz_) {return max_;}
  return d_[(static_cast<size_t>(z) * ny_ + y) * nx_ + x];
}

std::vector<Eigen::Vector3d> loadPcdXYZ(const std::string & path, double voxel)
{
  std::ifstream f(path, std::ios::binary);
  if (!f) {throw std::runtime_error("cannot open " + path);}
  std::string line;
  std::vector<int> sizes;
  size_t n = 0;
  bool binary = false;
  while (std::getline(f, line)) {
    std::istringstream ss(line);
    std::string key;
    ss >> key;
    if (key == "SIZE") {int v; while (ss >> v) {sizes.push_back(v);}}
    else if (key == "POINTS") {ss >> n;}
    else if (key == "DATA") {std::string m; ss >> m; binary = (m == "binary"); break;}
  }
  if (!binary || sizes.size() < 3 || n == 0) {throw std::runtime_error("unsupported PCD " + path);}
  size_t stride = 0;
  for (int v : sizes) {stride += v;}
  std::vector<char> buf(n * stride);
  f.read(buf.data(), buf.size());
  if (static_cast<size_t>(f.gcount()) != buf.size()) {throw std::runtime_error("short PCD " + path);}
  struct Key {long x, y, z; bool operator==(const Key & o) const {return x == o.x && y == o.y && z == o.z;}};
  struct H {size_t operator()(const Key & k) const {return (k.x * 73856093L) ^ (k.y * 19349663L) ^ (k.z * 83492791L);}};
  std::unordered_map<Key, Eigen::Vector3d, H> vox;
  std::vector<Eigen::Vector3d> out;
  for (size_t i = 0; i < n; ++i) {
    float xyz[3];
    std::memcpy(&xyz[0], &buf[i * stride], 4);
    std::memcpy(&xyz[1], &buf[i * stride + sizes[0]], 4);
    std::memcpy(&xyz[2], &buf[i * stride + sizes[0] + sizes[1]], 4);
    if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) {continue;}
    const Eigen::Vector3d q(xyz[0], xyz[1], xyz[2]);
    if (voxel <= 0) {out.push_back(q); continue;}
    vox.emplace(Key{static_cast<long>(std::floor(q.x() / voxel)), static_cast<long>(std::floor(q.y() / voxel)),
        static_cast<long>(std::floor(q.z() / voxel))}, q);
  }
  for (const auto & kv : vox) {out.push_back(kv.second);}
  return out;
}

std::vector<Eigen::Vector3d> prepareScan(const std::vector<Eigen::Vector3d> & raw, const SearchParams & p)
{
  struct Key {long x, y, z; bool operator==(const Key & o) const {return x == o.x && y == o.y && z == o.z;}};
  struct H {size_t operator()(const Key & k) const {return (k.x * 73856093L) ^ (k.y * 19349663L) ^ (k.z * 83492791L);}};
  std::unordered_map<Key, Eigen::Vector3d, H> vox;
  for (const auto & q : raw) {
    const double r = q.norm();
    if (!(r >= p.min_range && r <= p.max_range) || !std::isfinite(r)) {continue;}
    Key k{static_cast<long>(std::floor(q.x() / p.voxel)), static_cast<long>(std::floor(q.y() / p.voxel)),
      static_cast<long>(std::floor(q.z() / p.voxel))};
    vox.emplace(k, q);
  }
  std::vector<Eigen::Vector3d> out;
  out.reserve(vox.size());
  for (const auto & kv : vox) {out.push_back(kv.second);}
  std::sort(out.begin(), out.end(), [](const Eigen::Vector3d & a, const Eigen::Vector3d & b) {
    return a.x() != b.x() ? a.x() < b.x() : (a.y() != b.y() ? a.y() < b.y() : a.z() < b.z());
  });   // deterministic order
  if (out.size() > p.max_points) {
    std::vector<Eigen::Vector3d> sub;
    const double stride = static_cast<double>(out.size()) / p.max_points;
    for (size_t i = 0; i < p.max_points; ++i) {sub.push_back(out[static_cast<size_t>(i * stride)]);}
    out.swap(sub);
  }
  return out;
}

namespace
{
struct Cand {double x, y, z, yaw, cost;};

double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

double costOf(const DistanceField & df, const std::vector<Eigen::Vector3d> & pts, double x, double y, double z,
  double yaw, double clip, double inlier_dist, double * inlier)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  double sum = 0.0;
  size_t in = 0;
  for (const auto & q : pts) {
    const Eigen::Vector3d w(x + c * q.x() - s * q.y(), y + s * q.x() + c * q.y(), z + q.z());
    const double d = std::min(df.at(w), clip);
    sum += d;
    if (d <= inlier_dist) {++in;}
  }
  if (inlier) {*inlier = static_cast<double>(in) / pts.size();}
  return sum / pts.size();
}
}  // namespace

namespace
{
/// Pattern search on (x, y, z, yaw) from `c` (cost filled in).
Cand patternRefine(const DistanceField & df, const std::vector<Eigen::Vector3d> & pts, Cand c, const SearchParams & p)
{
  double sxy = 0.4, sz = 0.05, sa = 8.0 * M_PI / 180.0;
  double cur = costOf(df, pts, c.x, c.y, c.z, c.yaw, p.clip, p.inlier_dist, nullptr);
  for (int it = 0; it < 120 && sxy > 0.005; ++it) {
    bool improved = false;
    const double mv[10][4] = {{sxy, 0, 0, 0}, {-sxy, 0, 0, 0}, {0, sxy, 0, 0}, {0, -sxy, 0, 0},
      {0, 0, sz, 0}, {0, 0, -sz, 0}, {0, 0, 0, sa}, {0, 0, 0, -sa}, {sxy, sxy, 0, 0}, {-sxy, -sxy, 0, 0}};
    for (const auto & m : mv) {
      const double n = costOf(df, pts, c.x + m[0], c.y + m[1], c.z + m[2], c.yaw + m[3], p.clip, p.inlier_dist, nullptr);
      if (n < cur - 1e-9) {cur = n; c.x += m[0]; c.y += m[1]; c.z += m[2]; c.yaw = wrap(c.yaw + m[3]); improved = true;}
    }
    if (!improved) {sxy *= 0.5; sz *= 0.5; sa *= 0.5;}
  }
  c.cost = cur;
  return c;
}

/// NMS over scored coarse candidates + pattern-search refinement of the best `n` distinct ones (sorted by cost).
std::vector<Cand> refineTop(const DistanceField & df, const std::vector<Eigen::Vector3d> & pts, std::vector<Cand> cands,
  const SearchParams & p, int n)
{
  std::sort(cands.begin(), cands.end(), [](const Cand & a, const Cand & b) {return a.cost < b.cost;});
  std::vector<Cand> starts;
  for (const auto & c : cands) {
    bool dup = false;
    for (const auto & s : starts) {
      if (std::hypot(c.x - s.x, c.y - s.y) < p.nms_dist && std::abs(wrap(c.yaw - s.yaw)) < p.nms_yaw) {dup = true; break;}
    }
    if (!dup) {starts.push_back(c);}
    if (static_cast<int>(starts.size()) >= n) {break;}
  }
  std::vector<Cand> refined;
  for (auto c : starts) {refined.push_back(patternRefine(df, pts, c, p));}
  std::sort(refined.begin(), refined.end(), [](const Cand & a, const Cand & b) {return a.cost < b.cost;});
  return refined;
}

/// Pattern search that never leaves the box around the start (radius, yaw_range, 0.1 m in z).
Cand patternRefineBounded(const DistanceField & df, const std::vector<Eigen::Vector3d> & pts, Cand c, const SearchParams & p,
  double radius, double yaw_range)
{
  const Cand c0 = c;
  double sxy = std::min(0.2, std::max(0.02, radius / 2.0)), sz = 0.03, sa = std::min(4.0 * M_PI / 180.0, std::max(0.5 * M_PI / 180.0, yaw_range / 2.0));
  double cur = costOf(df, pts, c.x, c.y, c.z, c.yaw, p.clip, p.inlier_dist, nullptr);
  auto inside = [&](double x, double y, double z, double yaw) {
    return std::hypot(x - c0.x, y - c0.y) <= radius + 1e-9 && std::abs(wrap(yaw - c0.yaw)) <= yaw_range + 1e-9 &&
           std::abs(z - c0.z) <= 0.1 + 1e-9;
  };
  for (int it = 0; it < 80 && sxy > 0.004; ++it) {
    bool improved = false;
    const double mv[10][4] = {{sxy, 0, 0, 0}, {-sxy, 0, 0, 0}, {0, sxy, 0, 0}, {0, -sxy, 0, 0},
      {0, 0, sz, 0}, {0, 0, -sz, 0}, {0, 0, 0, sa}, {0, 0, 0, -sa}, {sxy, sxy, 0, 0}, {-sxy, -sxy, 0, 0}};
    for (const auto & m : mv) {
      const double x = c.x + m[0], y = c.y + m[1], z = c.z + m[2], yaw = c.yaw + m[3];
      if (!inside(x, y, z, yaw)) {continue;}
      const double n = costOf(df, pts, x, y, z, yaw, p.clip, p.inlier_dist, nullptr);
      if (n < cur - 1e-9) {cur = n; c.x = x; c.y = y; c.z = z; c.yaw = wrap(yaw); improved = true;}
    }
    if (!improved) {sxy *= 0.5; sz *= 0.5; sa *= 0.5;}
  }
  c.cost = cur;
  return c;
}

/// Shared second half of the search: NMS over the scored coarse candidates, pattern-search refinement of the best few,
/// then the acceptance tests (fit quality, ambiguity).
SearchResult refineAndDecide(const DistanceField & df, const std::vector<Eigen::Vector3d> & pts, std::vector<Cand> cands,
  const SearchParams & p, size_t n_candidates, std::vector<Cand> * refined_out = nullptr)
{
  SearchResult res;
  res.n_candidates = n_candidates;
  std::sort(cands.begin(), cands.end(), [](const Cand & a, const Cand & b) {return a.cost < b.cost;});
  // distinct starting points (non-maximum suppression)
  std::vector<Cand> starts;
  for (const auto & c : cands) {
    bool dup = false;
    for (const auto & s : starts) {
      if (std::hypot(c.x - s.x, c.y - s.y) < p.nms_dist && std::abs(wrap(c.yaw - s.yaw)) < p.nms_yaw) {dup = true; break;}
    }
    if (!dup) {starts.push_back(c);}
    if (static_cast<int>(starts.size()) >= p.refine_n) {break;}
  }
  // refinement: pattern search on (x, y, z, yaw)
  std::vector<Cand> refined;
  for (auto c : starts) {refined.push_back(patternRefine(df, pts, c, p));}
  std::sort(refined.begin(), refined.end(), [](const Cand & a, const Cand & b) {return a.cost < b.cost;});
  if (refined_out) {*refined_out = refined;}
  const Cand & best = refined.front();
  costOf(df, pts, best.x, best.y, best.z, best.yaw, p.clip, p.inlier_dist, &res.inlier);
  res.cost = best.cost;
  res.pose = Eigen::Isometry3d::Identity();
  res.pose.linear() = Eigen::AngleAxisd(best.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  res.pose.translation() = Eigen::Vector3d(best.x, best.y, best.z);
  for (size_t i = 1; i < refined.size(); ++i) {
    const auto & o = refined[i];
    if (std::hypot(o.x - best.x, o.y - best.y) > p.far_dist || std::abs(wrap(o.yaw - best.yaw)) > p.far_yaw) {
      res.far_cost = o.cost;
      break;
    }
  }
  if (res.inlier < p.min_inlier) {res.why = "poor fit (inlier fraction below threshold)"; return res;}
  if (res.cost > p.max_cost) {res.why = "poor fit (mean point-to-map distance above threshold)"; return res;}
  if (res.far_cost >= 0.0 && res.far_cost < p.ambiguity_ratio * res.cost) {res.why = "ambiguous (a far candidate fits almost as well)"; return res;}
  res.ok = true;
  res.why = "ok";
  return res;
}

bool prepare(const std::vector<Eigen::Vector3d> & scan_lidar, const SearchParams & p, std::vector<Eigen::Vector3d> * pts)
{
  *pts = prepareScan(scan_lidar, p);
  if (pts->size() < 50) {return false;}
  for (auto & q : *pts) {q.z() += p.lidar_z;}   // points in the base frame (lidar_z above base, no rotation)
  return true;
}
}  // namespace

bool scorePose(const DistanceField & df, const std::vector<Eigen::Vector3d> & scan_lidar, const Eigen::Isometry3d & pose,
  const SearchParams & p, double * cost, double * inlier)
{
  if (df.empty()) {return false;}
  std::vector<Eigen::Vector3d> pts;
  if (!prepare(scan_lidar, p, &pts)) {return false;}
  const double yaw = std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
  double in = 0.0;
  const double c = costOf(df, pts, pose.translation().x(), pose.translation().y(), pose.translation().z(), yaw, p.clip,
      p.inlier_dist, &in);
  if (cost) {*cost = c;}
  if (inlier) {*inlier = in;}
  return true;
}

SearchResult searchPose(const DistanceField & df, const std::vector<Eigen::Vector3d> & scan_lidar,
  const std::vector<Seed> & seeds, const SearchParams & p, double radius)
{
  SearchResult res;
  if (df.empty() || seeds.empty()) {res.why = "no map or no seeds"; return res;}
  std::vector<Eigen::Vector3d> pts;
  if (!prepare(scan_lidar, p, &pts)) {res.why = "too few scan points"; return res;}
  const double R = radius > 0 ? radius : p.radius;
  const double step = std::max(p.step, R / 8.0);   // keep the grid size bounded when the radius is widened

  std::vector<Cand> cands;
  for (const auto & sd : seeds) {
    const double sx = sd.pose.translation().x(), sy = sd.pose.translation().y(), sz = sd.pose.translation().z();
    const double syaw = std::atan2(sd.pose.linear()(1, 0), sd.pose.linear()(0, 0));
    const int nk = static_cast<int>(std::floor(R / step));
    const int ny = static_cast<int>(std::round(p.yaw_range / p.yaw_step));
    for (int iy = -nk; iy <= nk; ++iy) {
      for (int ix = -nk; ix <= nk; ++ix) {
        if (std::hypot(ix * step, iy * step) > R + 1e-9) {continue;}
        for (int ia = -ny; ia <= ny; ++ia) {
          Cand c{sx + ix * step, sy + iy * step, sz, wrap(syaw + ia * p.yaw_step), 0.0};
          c.cost = costOf(df, pts, c.x, c.y, c.z, c.yaw, p.clip, p.inlier_dist, nullptr);
          cands.push_back(c);
        }
      }
    }
  }
  const size_t n = cands.size();
  return refineAndDecide(df, pts, std::move(cands), p, n);
}

SearchResult searchPoseGlobal(const DistanceField & df, const std::vector<Eigen::Vector3d> & scan_lidar, double base_z,
  const SearchParams & p, double step, double yaw_step, const std::vector<Eigen::Isometry3d> * candidates,
  std::vector<SearchResult> * candidate_results)
{
  SearchResult res;
  if (candidate_results) {candidate_results->clear();}
  if (df.empty()) {res.why = "no map"; return res;}
  std::vector<Eigen::Vector3d> pts;
  if (!prepare(scan_lidar, p, &pts)) {res.why = "too few scan points"; return res;}
  Eigen::Vector3d lo, hi;
  df.bounds(&lo, &hi);
  std::vector<Cand> cands;
  const int na = std::max(1, static_cast<int>(std::round(2.0 * M_PI / yaw_step)));
  for (double x = lo.x(); x <= hi.x(); x += step) {
    for (double y = lo.y(); y <= hi.y(); y += step) {
      for (int ia = 0; ia < na; ++ia) {
        Cand c{x, y, base_z, wrap(ia * 2.0 * M_PI / na), 0.0};
        c.cost = costOf(df, pts, c.x, c.y, c.z, c.yaw, p.clip, p.inlier_dist, nullptr);
        cands.push_back(c);
      }
    }
  }
  const size_t n = cands.size();
  if (n == 0) {res.why = "empty search grid"; return res;}
  std::vector<Cand> refined;
  res = refineAndDecide(df, pts, std::move(cands), p, n, candidates ? &refined : nullptr);
  if (candidates && candidate_results) {
    for (const auto & cp : *candidates) {
      SearchResult r;
      r.n_candidates = n;
      Cand c{cp.translation().x(), cp.translation().y(), cp.translation().z(),
        std::atan2(cp.linear()(1, 0), cp.linear()(0, 0)), 0.0};
      c = patternRefine(df, pts, c, p);
      r.cost = c.cost;
      costOf(df, pts, c.x, c.y, c.z, c.yaw, p.clip, p.inlier_dist, &r.inlier);
      r.pose = Eigen::Isometry3d::Identity();
      r.pose.linear() = Eigen::AngleAxisd(c.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      r.pose.translation() = Eigen::Vector3d(c.x, c.y, c.z);
      // ambiguity guard: the best whole-floor candidate (refined) farther than far_dist / far_yaw from this pose
      for (const auto & o : refined) {   // sorted by cost
        if (std::hypot(o.x - c.x, o.y - c.y) > p.cand_far_dist || std::abs(wrap(o.yaw - c.yaw)) > p.cand_far_yaw) {r.far_cost = o.cost; break;}
      }
      r.ok = true;
      r.why = "ok";
      if (r.inlier < p.min_inlier) {r.ok = false; r.why = "poor fit (inlier fraction below threshold)";}
      else if (r.cost > p.max_cost) {r.ok = false; r.why = "poor fit (mean point-to-map distance above threshold)";}
      else if (r.far_cost >= 0.0 && r.far_cost < p.ambiguity_ratio * r.cost) {r.ok = false; r.why = "ambiguous (a far candidate fits almost as well)";}
      candidate_results->push_back(r);
    }
  }
  return res;
}

ScanScorer::ScanScorer(const DistanceField & df, const std::vector<Eigen::Vector3d> & scan_lidar, const SearchParams & p)
: df_(df), p_(p)
{
  valid_ = !df.empty() && prepare(scan_lidar, p, &pts_);
}

bool ScanScorer::score(const Eigen::Isometry3d & pose, double * cost, double * inlier) const
{
  if (!valid_) {return false;}
  const double yaw = std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
  double in = 0.0;
  const double c = costOf(df_, pts_, pose.translation().x(), pose.translation().y(), pose.translation().z(), yaw, p_.clip,
      p_.inlier_dist, &in);
  if (cost) {*cost = c;}
  if (inlier) {*inlier = in;}
  return true;
}

Refined ScanScorer::finish(double x, double y, double z, double yaw, double cost) const
{
  Refined r;
  r.ok = true;
  r.cost = cost;
  costOf(df_, pts_, x, y, z, yaw, p_.clip, p_.inlier_dist, &r.inlier);
  r.pose = Eigen::Isometry3d::Identity();
  r.pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  r.pose.translation() = Eigen::Vector3d(x, y, z);
  // flatness along the body axes
  const double cs = std::cos(yaw), sn = std::sin(yaw), d = p_.flat_shift;
  double worst = 1e9;
  for (int axis = 0; axis < 2; ++axis) {
    const double ax = axis == 0 ? cs : -sn, ay = axis == 0 ? sn : cs;
    const double cp = costOf(df_, pts_, x + d * ax, y + d * ay, z, yaw, p_.clip, p_.inlier_dist, nullptr);
    const double cm = costOf(df_, pts_, x - d * ax, y - d * ay, z, yaw, p_.clip, p_.inlier_dist, nullptr);
    worst = std::min(worst, std::min(cp, cm) - cost);
  }
  r.flat_delta = worst;
  return r;
}

Refined ScanScorer::refine(const Eigen::Isometry3d & start, double radius, double yaw_range) const
{
  if (!valid_) {return Refined{};}
  Cand c{start.translation().x(), start.translation().y(), start.translation().z(),
    std::atan2(start.linear()(1, 0), start.linear()(0, 0)), 0.0};
  c = patternRefineBounded(df_, pts_, c, p_, radius, yaw_range);
  return finish(c.x, c.y, c.z, c.yaw, c.cost);
}

std::vector<Refined> ScanScorer::gridCandidates(double base_z, double step, double yaw_step, int n) const
{
  std::vector<Refined> out;
  if (!valid_) {return out;}
  Eigen::Vector3d lo, hi;
  df_.bounds(&lo, &hi);
  std::vector<Cand> cands;
  const int na = std::max(1, static_cast<int>(std::round(2.0 * M_PI / yaw_step)));
  for (double x = lo.x(); x <= hi.x(); x += step) {
    for (double y = lo.y(); y <= hi.y(); y += step) {
      for (int ia = 0; ia < na; ++ia) {
        Cand c{x, y, base_z, wrap(ia * 2.0 * M_PI / na), 0.0};
        c.cost = costOf(df_, pts_, c.x, c.y, c.z, c.yaw, p_.clip, p_.inlier_dist, nullptr);
        cands.push_back(c);
      }
    }
  }
  for (const auto & c : refineTop(df_, pts_, std::move(cands), p_, n)) {out.push_back(finish(c.x, c.y, c.z, c.yaw, c.cost));}
  return out;
}

std::vector<Refined> ScanScorer::localCandidates(const std::vector<Seed> & seeds, double radius, double yaw_range, int n) const
{
  std::vector<Refined> out;
  if (!valid_ || seeds.empty()) {return out;}
  const double step = std::max(p_.step, radius / 8.0);
  std::vector<Cand> cands;
  for (const auto & sd : seeds) {
    const double sx = sd.pose.translation().x(), sy = sd.pose.translation().y(), sz = sd.pose.translation().z();
    const double syaw = std::atan2(sd.pose.linear()(1, 0), sd.pose.linear()(0, 0));
    const int nk = static_cast<int>(std::floor(radius / step));
    const int ny = static_cast<int>(std::round(yaw_range / p_.yaw_step));
    for (int iy = -nk; iy <= nk; ++iy) {
      for (int ix = -nk; ix <= nk; ++ix) {
        if (std::hypot(ix * step, iy * step) > radius + 1e-9) {continue;}
        for (int ia = -ny; ia <= ny; ++ia) {
          Cand c{sx + ix * step, sy + iy * step, sz, wrap(syaw + ia * p_.yaw_step), 0.0};
          c.cost = costOf(df_, pts_, c.x, c.y, c.z, c.yaw, p_.clip, p_.inlier_dist, nullptr);
          cands.push_back(c);
        }
      }
    }
  }
  for (const auto & c : refineTop(df_, pts_, std::move(cands), p_, n)) {out.push_back(finish(c.x, c.y, c.z, c.yaw, c.cost));}
  return out;
}

}  // namespace storeyloc
