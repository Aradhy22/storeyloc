// build_visual_db <map_dir> <bag_dir> <out_dir> [--vocab train|<vocabulary.bin>] [--train-stride N]
// Builds the per-floor visual keyframe DB of a StrataSLAM map from its mapping bag (see visual_db.hpp for the format).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>

#include "storeyloc_reloc/bag_frames.hpp"
#include "storeyloc_reloc/features.hpp"
#include "storeyloc_reloc/visual_db.hpp"

using namespace storeyloc_reloc;
namespace fs = std::filesystem;

namespace {
struct Kf {
  int floor;
  uint64_t id;
  int64_t stamp;
  Eigen::Isometry3d T;
  // best frame so far
  double best_dt = 1e18;
  std::shared_ptr<Frame> frame;
  bool done = false;
};
}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) {
    std::cerr << "usage: build_visual_db <map_dir> <bag_dir> <out_dir> [--vocab train|<file>] [--train-stride N]\n";
    return 2;
  }
  const std::string map_dir = argv[1], bag_dir = argv[2], out_dir = argv[3];
  std::string vocab_opt = "train";
  int train_stride = 4;
  for (int i = 4; i + 1 < argc; i += 2) {
    if (std::string(argv[i]) == "--vocab") vocab_opt = argv[i + 1];
    else if (std::string(argv[i]) == "--train-stride") train_stride = std::stoi(argv[i + 1]);
  }
  const double kMaxDtNs = 40e6;

  std::vector<Kf> kfs;
  for (const auto& e : fs::directory_iterator(map_dir)) {
    const std::string name = e.path().filename().string();
    if (name.rfind("floor_", 0) != 0 || !fs::exists(e.path() / "keyframes.csv")) continue;
    const int floor = std::stoi(name.substr(6));
    std::ifstream f(e.path() / "keyframes.csv");
    std::string line;
    std::getline(f, line);
    while (std::getline(f, line)) {
      std::stringstream ss(line);
      std::string c;
      std::vector<double> v;
      while (std::getline(ss, c, ',')) v.push_back(std::stod(c));
      if (v.size() < 10) continue;
      Kf k;
      k.floor = floor;
      k.id = static_cast<uint64_t>(v[0]);
      k.stamp = static_cast<int64_t>(std::llround(v[1]));
      k.T = poseFromXyzQuat(v[3], v[4], v[5], v[6], v[7], v[8], v[9]);
      kfs.push_back(std::move(k));
    }
  }
  if (kfs.empty()) { std::cerr << "no keyframes in " << map_dir << "\n"; return 1; }
  std::sort(kfs.begin(), kfs.end(), [](const Kf& a, const Kf& b) { return a.stamp < b.stamp; });
  std::cout << "keyframes: " << kfs.size() << "  stamps " << kfs.front().stamp * 1e-9 << " .. " << kfs.back().stamp * 1e-9 << " s\n";

  std::vector<int64_t> kstamps;
  for (const auto& k : kfs) kstamps.push_back(k.stamp);
  auto near_any = [&](int64_t s) {
    auto it = std::lower_bound(kstamps.begin(), kstamps.end(), s - static_cast<int64_t>(kMaxDtNs));
    return it != kstamps.end() && *it <= s + static_cast<int64_t>(kMaxDtNs);
  };

  // Per keyframe: extracted features (all keypoints), points in the floor frame.
  VisualDb db;
  std::map<int, FloorDb> floors;
  size_t matched = 0, dropped = 0;
  std::vector<double> dts;
  size_t first_unfinal = 0;
  auto t0 = std::chrono::steady_clock::now();

  auto finalize = [&](Kf& k, const BagMeta& meta) {
    k.done = true;
    if (!k.frame || k.best_dt > kMaxDtNs) { ++dropped; k.frame.reset(); return; }
    ++matched;
    dts.push_back(k.best_dt * 1e-6);
    std::vector<cv::KeyPoint> kps;
    cv::Mat desc;
    extractOrb(k.frame->rgb, OrbParams{}, &kps, &desc);
    KeyframeVisual kv;
    kv.id = k.id; kv.stamp_ns = k.stamp; kv.match_dt_ms = k.best_dt * 1e-6; kv.T_floor_base = k.T;
    kv.descriptors = desc;
    const Eigen::Isometry3d T_floor_cam = k.T * meta.T_base_cam;
    for (const auto& kp : kps) {
      const float z = validDepthAt(k.frame->depth, kp);
      if (!std::isfinite(z)) { kv.points.emplace_back(NAN, NAN, NAN); continue; }
      kv.points.push_back((T_floor_cam * backproject(meta.camera, kp.pt.x, kp.pt.y, z)).cast<float>());
    }
    floors[k.floor].floor_id = k.floor;
    floors[k.floor].keyframes.push_back(std::move(kv));
    k.frame.reset();
  };

  BagMeta meta;
  ReadStats st;
  std::string err;
  bool printed = false;
  const bool ok = readFrames(
      bag_dir, near_any,
      [&](const Frame& f, const BagMeta& m) {
        if (!printed) {
          printed = true;
          const Eigen::Matrix3d R = m.T_base_cam.rotation();
          std::cout << "camera frame_id=" << m.image_frame_id << " fx=" << m.camera.fx << " cx=" << m.camera.cx
                    << "  T_base_cam t=" << m.T_base_cam.translation().transpose() << "\n  optical z-axis in base = "
                    << (R * Eigen::Vector3d::UnitZ()).transpose() << " (expect 1 0 0), optical x-axis in base = "
                    << (R * Eigen::Vector3d::UnitX()).transpose() << " (expect 0 -1 0), y = "
                    << (R * Eigen::Vector3d::UnitY()).transpose() << " (expect 0 0 -1)\n";
        }
        auto sp = std::make_shared<Frame>(f);
        auto lo = std::lower_bound(kstamps.begin(), kstamps.end(), f.stamp_ns - static_cast<int64_t>(kMaxDtNs));
        for (size_t i = static_cast<size_t>(lo - kstamps.begin()); i < kfs.size() && kfs[i].stamp <= f.stamp_ns + kMaxDtNs; ++i) {
          const double dt = std::fabs(static_cast<double>(kfs[i].stamp - f.stamp_ns));
          if (dt < kfs[i].best_dt) { kfs[i].best_dt = dt; kfs[i].frame = sp; }
        }
        while (first_unfinal < kfs.size() && kfs[first_unfinal].stamp + 100000000LL < f.stamp_ns) finalize(kfs[first_unfinal++], m);
        if (first_unfinal % 100 == 0) {
          std::cout << "\r  processed keyframes " << first_unfinal << "/" << kfs.size() << std::flush;
        }
        return true;
      },
      &meta, &st, &err);
  if (!ok) { std::cerr << err << "\n"; return 1; }
  while (first_unfinal < kfs.size()) finalize(kfs[first_unfinal++], meta);
  const double read_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::cout << "\nbag: rgb msgs " << st.rgb_msgs << " depth msgs " << st.depth_msgs << "; read+features " << read_s << " s\n";
  if (!meta.complete()) { std::cerr << "bag lacks camera_info or tf_static\n"; return 1; }
  std::sort(dts.begin(), dts.end());
  std::cout << "stamp match: " << matched << "/" << kfs.size() << " keyframes matched within 40 ms (dropped " << dropped
            << "), median dt " << (dts.empty() ? 0 : dts[dts.size() / 2]) << " ms, max " << (dts.empty() ? 0 : dts.back()) << " ms\n";

  db.camera = meta.camera;
  db.T_base_cam = meta.T_base_cam;
  for (auto& [id, f] : floors) {
    std::sort(f.keyframes.begin(), f.keyframes.end(), [](const KeyframeVisual& a, const KeyframeVisual& b) { return a.stamp_ns < b.stamp_ns; });
    db.floors.push_back(std::move(f));
  }

  // Vocabulary.
  std::shared_ptr<strataslam::BowVocabulary> vocab;
  fs::create_directories(out_dir);
  if (vocab_opt == "train") {
    std::vector<strataslam::Descriptor> train;
    size_t n = 0;
    for (const auto& f : db.floors)
      for (const auto& k : f.keyframes)
        if (n++ % static_cast<size_t>(train_stride) == 0) {
          auto d = toDescriptors(k.descriptors);
          train.insert(train.end(), d.begin(), d.end());
        }
    std::cout << "training vocabulary on " << train.size() << " descriptors (every " << train_stride << "th keyframe)...\n";
    auto t1 = std::chrono::steady_clock::now();
    vocab = std::make_shared<strataslam::BowVocabulary>(strataslam::BowVocabulary::train(train, strataslam::BowConfig{}));
    std::cout << "  vocabulary words " << vocab->words() << ", " << std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count() << " s\n";
    auto r = vocab->save(out_dir + "/vocabulary.bin");
    if (!r.ok()) { std::cerr << r.error().message << "\n"; return 1; }
  } else {
    auto r = strataslam::BowVocabulary::load(vocab_opt);
    if (!r.ok()) { std::cerr << "vocab: " << r.error().message << "\n"; return 1; }
    vocab = std::make_shared<strataslam::BowVocabulary>(std::move(r.value()));
    fs::copy_file(vocab_opt, out_dir + "/vocabulary.bin", fs::copy_options::overwrite_existing);
    std::cout << "loaded vocabulary " << vocab_opt << " (" << vocab->words() << " words)\n";
  }
  for (auto& f : db.floors)
    for (auto& k : f.keyframes) k.bow = vocab->transform(toDescriptors(k.descriptors));

  std::string serr;
  if (!db.save(out_dir + "/visual_db.bin", &serr)) { std::cerr << serr << "\n"; return 1; }

  std::ofstream js(out_dir + "/stats.json");
  js << "{\n  \"map_dir\": \"" << map_dir << "\",\n  \"bag_dir\": \"" << bag_dir << "\",\n  \"vocabulary\": \"" << vocab_opt
     << "\",\n  \"words\": " << vocab->words() << ",\n  \"keyframes_in_map\": " << kfs.size() << ",\n  \"matched\": " << matched
     << ",\n  \"match_rate\": " << static_cast<double>(matched) / kfs.size() << ",\n  \"floors\": [\n";
  for (size_t i = 0; i < db.floors.size(); ++i) {
    const auto& f = db.floors[i];
    double kp = 0, pts = 0;
    for (const auto& k : f.keyframes) { kp += static_cast<double>(k.points.size()); pts += static_cast<double>(k.validPoints()); }
    const double n = std::max<size_t>(1, f.keyframes.size());
    js << "    {\"floor\": " << f.floor_id << ", \"keyframes\": " << f.keyframes.size() << ", \"mean_keypoints\": " << kp / n
       << ", \"mean_3d_points\": " << pts / n << "}" << (i + 1 < db.floors.size() ? "," : "") << "\n";
    std::cout << "floor " << f.floor_id << ": " << f.keyframes.size() << " keyframes, mean keypoints " << kp / n << ", mean 3D points " << pts / n << "\n";
  }
  js << "  ]\n}\n";
  std::cout << "wrote " << out_dir << "\n";
  return 0;
}
