// eval_reloc <db_dir> <out_dir> <rec_dir>... [--t-prefix <prefix>] [--period 2.0] [--max-frames N] [--min-inliers N]
// Samples one RGB-D frame every `period` s from each recording's bag, queries the DB (floor given and all floors) and
// compares with the recording's ground truth (world frame). GT is used for evaluation only.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <opencv2/imgcodecs.hpp>
#include <sstream>

#include "storeyloc_reloc/bag_frames.hpp"
#include "storeyloc_reloc/relocalizer.hpp"

using namespace storeyloc_reloc;
namespace fs = std::filesystem;

namespace {
struct GtSample { double t; Eigen::Vector3d p; Eigen::Quaterniond q; };

std::vector<GtSample> loadGt(const std::string& path) {
  std::vector<GtSample> v;
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    std::stringstream ss(line);
    double t, x, y, z, qx, qy, qz, qw;
    if (ss >> t >> x >> y >> z >> qx >> qy >> qz >> qw) v.push_back({t, {x, y, z}, Eigen::Quaterniond(qw, qx, qy, qz).normalized()});
  }
  return v;
}
bool gtAt(const std::vector<GtSample>& g, double t, Eigen::Isometry3d* T) {
  if (g.empty() || t < g.front().t - 0.05 || t > g.back().t + 0.05) return false;
  auto it = std::lower_bound(g.begin(), g.end(), t, [](const GtSample& s, double tt) { return s.t < tt; });
  if (it == g.begin()) it = g.begin() + 1;
  if (it == g.end()) it = g.end() - 1;
  const GtSample& b = *it;
  const GtSample& a = *(it - 1);
  const double w = std::clamp((t - a.t) / std::max(1e-9, b.t - a.t), 0.0, 1.0);
  T->setIdentity();
  T->linear() = a.q.slerp(w, b.q).toRotationMatrix();
  T->translation() = (1 - w) * a.p + w * b.p;
  return true;
}
struct FloorRow { double t; int floor; int trans; };
std::vector<FloorRow> loadFloors(const std::string& path) {
  std::vector<FloorRow> v;
  std::ifstream f(path);
  std::string line;
  std::getline(f, line);
  while (std::getline(f, line)) {
    std::stringstream ss(line);
    std::string a, b, c;
    std::getline(ss, a, ','); std::getline(ss, b, ','); std::getline(ss, c, ',');
    v.push_back({std::stod(a), std::stoi(b), std::stoi(c)});
  }
  return v;
}
Eigen::Isometry3d loadT(const std::string& path) {
  std::ifstream f(path);
  Eigen::Matrix4d M = Eigen::Matrix4d::Identity();
  for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) f >> M(r, c);
  Eigen::Isometry3d T;
  T.matrix() = M;
  return T;
}

struct Row {
  std::string rec, mode, cls;
  double stamp;
  int true_floor, in_transition;
  Eigen::Vector3d gt_p, res_p = Eigen::Vector3d::Constant(NAN);
  double cov_dist = NAN;  // nearest DB keyframe (true floor) within 45 deg heading, NaN if none within 6 m
  bool covered = false;   // such a keyframe within 2 m
  double gt_yaw = NAN, res_yaw = NAN;  // degrees, world
  RelocResult r;
  double pos_err = NAN, rot_err = NAN;       // of the returned (accepted) pose in world
  double raw_pos_err = NAN, raw_rot_err = NAN;  // of the best verified candidate even if rejected
  bool floor_ok = false;
  double ms = 0;
  bool correct() const { return r.valid && floor_ok && pos_err < 0.5 && rot_err < 10.0; }
  bool rawCorrect() const { return r.raw_floor_id >= 0 && raw_pos_err < 0.5 && raw_rot_err < 10.0; }
};

double rotErrDeg(const Eigen::Matrix3d& A, const Eigen::Matrix3d& B) {
  return Eigen::AngleAxisd(A.transpose() * B).angle() * 180.0 / M_PI;
}
double pct(std::vector<double> v, double p) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<size_t>(p * (v.size() - 1) + 0.5))];
}
std::string num(double x) {
  if (!std::isfinite(x)) return "null";
  std::ostringstream o;
  o << std::setprecision(5) << x;
  return o.str();
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) { std::cerr << "usage: eval_reloc <db_dir> <out_dir> <rec_dir>... [options]\n"; return 2; }
  const std::string db_dir = argv[1], out_dir = argv[2];
  std::vector<std::string> recs;
  std::string tprefix = "data/maps/p3_s06b_floor";
  double period = 2.0;
  int max_frames = 1 << 30;
  double dump_stamp = -1;
  RelocParams params;
  for (int i = 3; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--t-prefix" && i + 1 < argc) tprefix = argv[++i];
    else if (a == "--period" && i + 1 < argc) period = std::stod(argv[++i]);
    else if (a == "--max-frames" && i + 1 < argc) max_frames = std::stoi(argv[++i]);
    else if (a == "--dump-stamp" && i + 1 < argc) dump_stamp = std::stod(argv[++i]);
    else if (a == "--top-k" && i + 1 < argc) params.top_k = std::stoi(argv[++i]);
    else if (a == "--ambiguity-ratio" && i + 1 < argc) params.ambiguity_ratio = std::stod(argv[++i]);
    else if (a == "--min-inliers" && i + 1 < argc) params.min_inliers = std::stoi(argv[++i]);
    else recs.push_back(a);
  }
  std::string err;
  auto reloc = VisualRelocalizer::load(db_dir, params, &err);
  if (!reloc) { std::cerr << err << "\n"; return 1; }
  std::map<int, Eigen::Isometry3d> T_world_floor;
  for (const auto& f : reloc->db().floors) T_world_floor[f.floor_id] = loadT(tprefix + std::to_string(f.floor_id) + "_T_world_floor.txt");
  fs::create_directories(out_dir);

  std::vector<Row> rows;
  for (const auto& rec : recs) {
    const std::string name = fs::path(rec).filename().string();
    const auto gt = loadGt(rec + "/groundtruth.tum");
    const auto floors = loadFloors(rec + "/floors.csv");
    if (gt.empty() || floors.empty()) { std::cerr << "missing GT/floors in " << rec << "\n"; return 1; }
    std::cout << name << ": GT " << gt.size() << " poses t=" << gt.front().t << ".." << gt.back().t << "\n";
    double last = -1e9;
    int64_t cur_stamp = -1;
    int taken = 0;
    bool first = true;
    auto t0 = std::chrono::steady_clock::now();
    readFrames(
        rec + "/bag",
        [&](int64_t s) {
          const double t = s * 1e-9;
          if (s == cur_stamp) return true;  // the other topic (rgb/depth) of the chosen frame
          if (t - last >= period - 1e-6) { last = t; cur_stamp = s; return true; }
          return false;
        },
        [&](const Frame& f, const BagMeta& m) {
          const double t = f.stamp_ns * 1e-9;
          if (first) {
            first = false;
            std::cout << "  first sampled stamp " << t << " s; camera frame " << m.image_frame_id << "\n";
          }
          Eigen::Isometry3d T_gt;
          if (!gtAt(gt, t, &T_gt)) return true;
          auto it = std::lower_bound(floors.begin(), floors.end(), t, [](const FloorRow& r, double tt) { return r.t < tt; });
          if (it == floors.end()) --it;
          if (it != floors.begin() && std::fabs((it - 1)->t - t) < std::fabs(it->t - t)) --it;
          for (int mode = 0; mode < 2; ++mode) {
            Row row;
            row.rec = name; row.mode = mode == 0 ? "floor_given" : "all_floors";
            row.stamp = t; row.true_floor = it->floor; row.in_transition = it->trans; row.gt_p = T_gt.translation(); row.gt_yaw = std::atan2(T_gt.rotation()(1, 0), T_gt.rotation()(0, 0)) * 180.0 / M_PI;
            const bool corridor = it->floor == 0 && T_gt.translation().x() >= 3 && T_gt.translation().x() <= 19 && std::fabs(T_gt.translation().y()) < 1.4;
            row.cls = it->trans ? "transition" : (corridor ? "corridor" : "other");
            {
              const FloorDb* fdb = reloc->db().floor(it->floor);
              if (fdb) {
                double best = 1e9;
                for (const auto& kf : fdb->keyframes) {
                  const Eigen::Isometry3d Tk = T_world_floor.at(it->floor) * kf.T_floor_base;
                  const double d = (Tk.translation() - T_gt.translation()).norm();
                  const double yd = std::fabs(std::atan2(Tk.rotation()(1, 0), Tk.rotation()(0, 0)) * 180.0 / M_PI - row.gt_yaw);
                  if (std::min(yd, 360.0 - yd) < 45.0) best = std::min(best, d);
                }
                if (best < 6.0) row.cov_dist = best;
                row.covered = best < 2.0;
              }
            }
            auto q0 = std::chrono::steady_clock::now();
            row.r = reloc->query(f.rgb, f.depth, mode == 0 ? it->floor : -1);
            row.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - q0).count();
            auto score = [&](int fl, const Eigen::Isometry3d& Tfb, double* pe, double* re) {
              const Eigen::Isometry3d Tw = T_world_floor.at(fl) * Tfb;
              *pe = (Tw.translation() - T_gt.translation()).norm();
              *re = rotErrDeg(T_gt.rotation(), Tw.rotation());
              row.res_p = Tw.translation();
              row.res_yaw = std::atan2(Tw.rotation()(1, 0), Tw.rotation()(0, 0)) * 180.0 / M_PI;
            };
            if (row.r.valid) { score(row.r.floor_id, row.r.T_floor_base, &row.pos_err, &row.rot_err); row.floor_ok = row.r.floor_id == it->floor; }
            if (row.r.raw_floor_id >= 0) score(row.r.raw_floor_id, row.r.raw_T_floor_base, &row.raw_pos_err, &row.raw_rot_err);
            if (dump_stamp > 0 && std::fabs(t - dump_stamp) < 0.05 && mode == 0) {
              std::cout << "\nDUMP t=" << t << " true_floor " << it->floor << " gt world " << T_gt.translation().transpose() << " covered " << row.covered << "\n";
              for (const auto& c : row.r.candidate_info)
                std::cout << "  cand kf " << c.keyframe << " bow " << c.bow_score << " kfpos " << c.kf_position.transpose() << " matches " << c.matches
                          << " inliers " << c.inliers << " result_pos " << c.result_position.transpose() << "\n";
              cv::imwrite(out_dir + "/dump_rgb.png", f.rgb);
            }
            rows.push_back(std::move(row));
          }
          ++taken;
          if (taken % 20 == 0) std::cout << "\r  " << taken << " frames" << std::flush;
          return taken < max_frames;
        },
        nullptr, nullptr, &err);
    std::cout << "\r  " << taken << " frames sampled in " << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s\n";
  }

  // Per-query CSV.
  {
    std::ofstream c(out_dir + "/queries.csv");
    c << "rec,mode,class,stamp,true_floor,in_transition,gt_x,gt_y,gt_z,valid,reason,res_floor,floor_ok,inliers,matches,depth_consistency,confidence,"
         "best_bow,second_bow,second_inliers,second_inliers_other_floor,ambiguous,floor_ambiguous,n_keypoints,pos_err_m,rot_err_deg,"
         "raw_floor,raw_pos_err_m,raw_rot_err_deg,ms,gt_yaw_deg,raw_world_x,raw_world_y,raw_world_z,raw_world_yaw_deg,covered,cov_dist_m\n";
    for (const auto& r : rows)
      c << r.rec << ',' << r.mode << ',' << r.cls << ',' << std::fixed << std::setprecision(3) << r.stamp << ',' << r.true_floor << ',' << r.in_transition << ','
        << r.gt_p.x() << ',' << r.gt_p.y() << ',' << r.gt_p.z() << ',' << r.r.valid << ',' << '"' << r.r.reason << '"' << ',' << r.r.floor_id << ',' << r.floor_ok << ','
        << r.r.inliers << ',' << r.r.matches << ',' << r.r.depth_consistency << ',' << r.r.confidence << ',' << r.r.best_bow_score << ',' << r.r.second_bow_score << ','
        << r.r.second_inliers << ',' << r.r.second_inliers_other_floor << ',' << r.r.ambiguous << ',' << r.r.floor_ambiguous << ',' << r.r.n_keypoints << ','
        << r.pos_err << ',' << r.rot_err << ',' << r.r.raw_floor_id << ',' << r.raw_pos_err << ',' << r.raw_rot_err << ',' << r.ms << ',' << r.gt_yaw << ',' << r.res_p.x() << ',' << r.res_p.y() << ',' << r.res_p.z() << ',' << r.res_yaw << ',' << r.covered << ',' << r.cov_dist << '\n';
  }

  // Summary.
  auto group = [&](const std::string& rec, const std::string& mode, const std::string& cls) {
    std::vector<const Row*> g;
    for (const auto& r : rows)
      if ((rec == "ALL" || r.rec == rec) && r.mode == mode && (cls == "all" || (cls == "covered" ? r.covered : r.cls == cls))) g.push_back(&r);
    return g;
  };
  auto stats = [&](const std::vector<const Row*>& g) {
    const double n = static_cast<double>(g.size());
    int res = 0, ok = 0, fa = 0, wrong_floor = 0, floor_amb = 0;
    std::vector<double> pe, re, ms;
    for (const auto* r : g) {
      res += r->r.valid;
      ms.push_back(r->ms);
      if (r->r.valid) {
        if (r->correct()) { ++ok; pe.push_back(r->pos_err); re.push_back(r->rot_err); } else ++fa;
        wrong_floor += !r->floor_ok;
        floor_amb += r->r.floor_ambiguous;
      }
    }
    std::ostringstream o;
    o << "{\"n\": " << g.size() << ", \"with_result\": " << res << ", \"frac_result\": " << num(n ? res / n : NAN)
      << ", \"correct\": " << ok << ", \"frac_correct\": " << num(n ? ok / n : NAN) << ", \"false_accept\": " << fa
      << ", \"frac_false_accept_of_all\": " << num(n ? fa / n : NAN) << ", \"frac_false_accept_of_results\": " << num(res ? static_cast<double>(fa) / res : NAN)
      << ", \"median_pos_err_m_correct\": " << num(pct(pe, 0.5)) << ", \"p90_pos_err_m_correct\": " << num(pct(pe, 0.9))
      << ", \"median_rot_err_deg_correct\": " << num(pct(re, 0.5)) << ", \"wrong_floor_results\": " << wrong_floor
      << ", \"frac_wrong_floor_of_results\": " << num(res ? static_cast<double>(wrong_floor) / res : NAN)
      << ", \"floor_ambiguous_results\": " << floor_amb << ", \"mean_ms\": " << num(ms.empty() ? NAN : std::accumulate(ms.begin(), ms.end(), 0.0) / ms.size())
      << ", \"p90_ms\": " << num(pct(ms, 0.9)) << "}";
    return o.str();
  };
  std::vector<std::string> names = {"ALL"};
  for (const auto& r : recs) names.push_back(fs::path(r).filename().string());
  std::ofstream js(out_dir + "/summary.json");
  js << "{\n  \"db\": \"" << db_dir << "\",\n  \"period_s\": " << period << ",\n  \"min_inliers\": " << params.min_inliers << ",\n  \"top_k\": " << params.top_k << ",\n  \"ambiguity_ratio\": " << params.ambiguity_ratio
     << ",\n  \"criteria\": \"correct = result returned on the true floor and world position error < 0.5 m and rotation error < 10 deg (3D)\",\n  \"groups\": {\n";
  bool firstg = true;
  for (const auto& nm : names)
    for (const std::string mode : {"floor_given", "all_floors"})
      for (const std::string cls : {"all", "other", "corridor", "transition", "covered"}) {
        const auto g = group(nm, mode, cls);
        if (g.empty()) continue;
        js << (firstg ? "" : ",\n") << "    \"" << nm << "/" << mode << "/" << cls << "\": " << stats(g);
        firstg = false;
      }
  js << "\n  },\n  \"raw_inlier_sweep_floor_given_all_classes\": {\n";
  {
    bool f1 = true;
    const auto g = group("ALL", "floor_given", "all");
    for (int th : {15, 20, 25, 30, 40, 50, 60, 80, 100}) {
      int res = 0, ok = 0;
      for (const auto* r : g)
        if (r->r.raw_floor_id >= 0 && r->r.inliers >= th) { ++res; ok += r->rawCorrect(); }
      js << (f1 ? "" : ",\n") << "    \"" << th << "\": {\"frac_result\": " << num(res / static_cast<double>(g.size())) << ", \"frac_correct\": "
         << num(ok / static_cast<double>(g.size())) << ", \"frac_false_accept_of_all\": " << num((res - ok) / static_cast<double>(g.size())) << "}";
      f1 = false;
    }
  }
  js << "\n  }\n}\n";
  std::cout << "wrote " << out_dir << "/summary.json and queries.csv (" << rows.size() << " queries)\n";
  return 0;
}
