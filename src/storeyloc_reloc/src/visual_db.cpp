#include "storeyloc_reloc/visual_db.hpp"

#include <cstring>
#include <fstream>

namespace storeyloc_reloc {

namespace {
constexpr char kMagic[8] = {'S', 'L', 'V', 'D', 'B', '0', '0', '1'};

template <class T>
void wr(std::ostream& o, const T& v) {
  o.write(reinterpret_cast<const char*>(&v), sizeof(T));
}
template <class T>
bool rd(std::istream& i, T* v) {
  i.read(reinterpret_cast<char*>(v), sizeof(T));
  return static_cast<bool>(i);
}
void wrPose(std::ostream& o, const Eigen::Isometry3d& T) {
  const Eigen::Quaterniond q(T.rotation());
  const double v[7] = {T.translation().x(), T.translation().y(), T.translation().z(), q.x(), q.y(), q.z(), q.w()};
  o.write(reinterpret_cast<const char*>(v), sizeof(v));
}
bool rdPose(std::istream& i, Eigen::Isometry3d* T) {
  double v[7];
  i.read(reinterpret_cast<char*>(v), sizeof(v));
  if (!i) return false;
  *T = poseFromXyzQuat(v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
  return true;
}
bool fail(std::string* err, const std::string& m) {
  if (err) *err = m;
  return false;
}
}  // namespace

Eigen::Isometry3d poseFromXyzQuat(double x, double y, double z, double qx, double qy, double qz, double qw) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, z);
  return T;
}

size_t KeyframeVisual::validPoints() const {
  size_t n = 0;
  for (const auto& p : points) n += p.allFinite() ? 1 : 0;
  return n;
}

const FloorDb* VisualDb::floor(int id) const {
  for (const auto& f : floors)
    if (f.floor_id == id) return &f;
  return nullptr;
}

bool VisualDb::save(const std::string& path, std::string* err) const {
  std::ofstream o(path, std::ios::binary);
  if (!o) return fail(err, "cannot open " + path);
  o.write(kMagic, 8);
  wr<uint32_t>(o, kVersion);
  wr(o, camera.fx); wr(o, camera.fy); wr(o, camera.cx); wr(o, camera.cy);
  wr<int32_t>(o, camera.width); wr<int32_t>(o, camera.height);
  wrPose(o, T_base_cam);
  wr<uint32_t>(o, static_cast<uint32_t>(floors.size()));
  for (const auto& f : floors) {
    wr<int32_t>(o, f.floor_id);
    wr<uint32_t>(o, static_cast<uint32_t>(f.keyframes.size()));
    for (const auto& k : f.keyframes) {
      if (k.descriptors.rows != static_cast<int>(k.points.size()) || (k.descriptors.rows > 0 && (k.descriptors.cols != 32 || k.descriptors.type() != CV_8U)))
        return fail(err, "inconsistent keyframe " + std::to_string(k.id));
      wr<uint64_t>(o, k.id); wr<int64_t>(o, k.stamp_ns); wr(o, k.match_dt_ms);
      wrPose(o, k.T_floor_base);
      const uint32_t n = static_cast<uint32_t>(k.points.size());
      wr(o, n);
      for (int r = 0; r < k.descriptors.rows; ++r) o.write(reinterpret_cast<const char*>(k.descriptors.ptr<uint8_t>(r)), 32);
      for (const auto& p : k.points) { wr<float>(o, p.x()); wr<float>(o, p.y()); wr<float>(o, p.z()); }
      wr<uint32_t>(o, static_cast<uint32_t>(k.bow.size()));
      for (const auto& [w, x] : k.bow) { wr<uint32_t>(o, w); wr<float>(o, x); }
    }
  }
  o.flush();
  return o ? true : fail(err, "write error " + path);
}

bool VisualDb::load(const std::string& path, VisualDb* out, std::string* err) {
  std::ifstream i(path, std::ios::binary);
  if (!i) return fail(err, "cannot open " + path);
  char magic[8];
  i.read(magic, 8);
  if (!i || std::memcmp(magic, kMagic, 8) != 0) return fail(err, "bad magic in " + path);
  uint32_t version = 0;
  if (!rd(i, &version) || version != kVersion) return fail(err, "unsupported version " + std::to_string(version));
  VisualDb db;
  int32_t w, h;
  if (!rd(i, &db.camera.fx) || !rd(i, &db.camera.fy) || !rd(i, &db.camera.cx) || !rd(i, &db.camera.cy) ||
      !rd(i, &w) || !rd(i, &h) || !rdPose(i, &db.T_base_cam))
    return fail(err, "truncated header");
  db.camera.width = w; db.camera.height = h;
  uint32_t nf;
  if (!rd(i, &nf) || nf > 1000) return fail(err, "bad floor count");
  for (uint32_t fi = 0; fi < nf; ++fi) {
    FloorDb f;
    int32_t fid; uint32_t nk;
    if (!rd(i, &fid) || !rd(i, &nk) || nk > 10000000) return fail(err, "bad floor header");
    f.floor_id = fid;
    f.keyframes.resize(nk);
    for (auto& k : f.keyframes) {
      uint32_t n;
      if (!rd(i, &k.id) || !rd(i, &k.stamp_ns) || !rd(i, &k.match_dt_ms) || !rdPose(i, &k.T_floor_base) || !rd(i, &n) || n > 10000000)
        return fail(err, "truncated keyframe");
      k.descriptors = cv::Mat(static_cast<int>(n), 32, CV_8U);
      for (uint32_t r = 0; r < n; ++r) i.read(reinterpret_cast<char*>(k.descriptors.ptr<uint8_t>(r)), 32);
      k.points.resize(n);
      for (auto& p : k.points) {
        float v[3];
        i.read(reinterpret_cast<char*>(v), sizeof(v));
        p = Eigen::Vector3f(v[0], v[1], v[2]);
      }
      uint32_t nb;
      if (!rd(i, &nb) || nb > 10000000) return fail(err, "truncated bow");
      k.bow.resize(nb);
      for (auto& [wd, x] : k.bow) { if (!rd(i, &wd) || !rd(i, &x)) return fail(err, "truncated bow data"); }
      if (!i) return fail(err, "truncated keyframe data");
    }
    db.floors.push_back(std::move(f));
  }
  *out = std::move(db);
  return true;
}

}  // namespace storeyloc_reloc
