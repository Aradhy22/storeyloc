// Offline visual-inertial odometry on a recorded bag (no ROS graph): IMU + RGB-D VO through the ESKF.
//   vio_bag_tool <bag_dir> <out_dir> [--start s] [--duration s] [--vo-dropout t0:dur[,t0:dur...]] [--gt file.tum]
//                [--optical auto|apply|none] [--param key=value]... [--freeze-bias] [--base-frame base_link]
//                [--profile default|sim_rig]  (applied before --param overrides, so give it first)
//                [--vo-cache-save f | --vo-cache-load f]  (store / replay the per-frame VO results: fast parameter sweeps; a replayed
//                camera outage synthesises the chain-start frame instead of re-running the VO)
// start/duration/dropout times are sim seconds of the message header stamps. Output (in out_dir):
//   vio_traj.tum   base_link pose, anchored at the GT pose of the first output frame when --gt is given (identity otherwise)
//   vio_stats.csv  one row per processed camera frame (status, update, NEES, bias, covariance, ESKF delta covariance)
//   meta.json      extrinsics, parameters, initialisation, IMU still means, counters
#include <Eigen/Dense>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/converter_options.hpp>
#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <chrono>
#include <functional>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>

#include "storeyloc_vio/vio_pipeline.hpp"
#include "storeyloc_vo/camera_extrinsics.hpp"
#include "vio_ros_utils.hpp"

namespace
{
using Iso = Eigen::Isometry3d;
using namespace storeyloc_vio;  // NOLINT

struct GtPose {double t; Eigen::Vector3d p; Eigen::Quaterniond q;};

std::vector<GtPose> loadGt(const std::string & path)
{
  std::vector<GtPose> g;
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') {continue;}
    std::istringstream ss(line);
    double t, x, y, z, qx, qy, qz, qw;
    if (ss >> t >> x >> y >> z >> qx >> qy >> qz >> qw) {
      g.push_back({t, {x, y, z}, Eigen::Quaterniond(qw, qx, qy, qz).normalized()});
    }
  }
  return g;
}

bool gtAt(const std::vector<GtPose> & g, double t, Iso & T)
{
  if (g.size() < 2 || t < g.front().t || t > g.back().t) {return false;}
  size_t lo = 0, hi = g.size() - 1;
  while (hi - lo > 1) {
    const size_t mid = (lo + hi) / 2;
    (g[mid].t <= t ? lo : hi) = mid;
  }
  const double a = (t - g[lo].t) / std::max(1e-9, g[hi].t - g[lo].t);
  T = Iso::Identity();
  T.translation() = (1 - a) * g[lo].p + a * g[hi].p;
  T.linear() = g[lo].q.slerp(a, g[hi].q).toRotationMatrix();
  return true;
}

void writeTum(std::ofstream & f, double t, const Iso & T)
{
  const Eigen::Quaterniond q(T.linear());
  char buf[256];
  std::snprintf(buf, sizeof buf, "%.6f %.6f %.6f %.6f %.7f %.7f %.7f %.7f\n", t, T.translation().x(),
    T.translation().y(), T.translation().z(), q.x(), q.y(), q.z(), q.w());
  f << buf;
}

int64_t stampNs(const builtin_interfaces::msg::Time & s) {return static_cast<int64_t>(s.sec) * 1000000000LL + s.nanosec;}

std::string jsonMat(const Iso & T)
{
  std::ostringstream ss;
  ss.precision(12);
  ss << "[";
  for (int r = 0; r < 4; ++r) {
    ss << (r ? ", [" : "[");
    for (int c = 0; c < 4; ++c) {ss << (c ? ", " : "") << T.matrix()(r, c);}
    ss << "]";
  }
  ss << "]";
  return ss.str();
}

std::string jsonVec(const Eigen::VectorXd & v)
{
  std::ostringstream ss;
  ss.precision(10);
  ss << "[";
  for (int i = 0; i < v.size(); ++i) {ss << (i ? ", " : "") << v(i);}
  ss << "]";
  return ss.str();
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "usage: vio_bag_tool <bag_dir> <out_dir> [--start s] [--duration s] [--vo-dropout t0:dur,...] "
                 "[--gt file.tum] [--optical auto|apply|none] [--param key=value]... [--freeze-bias]\n";
    return 2;
  }
  const std::string bag_dir = argv[1], out_dir = argv[2];
  double start = -1e18, duration = -1.0;
  std::string gt_path;   // ground truth is opt-in: only with --gt (the trajectory is then anchored at the GT pose of the first output)
  std::string base_frame = "base_link", dropout_spec, optical_arg = "auto", cache_save, cache_load, profile = "default";
  VioConfig cfg;
  std::vector<std::pair<std::string, double>> overrides;
  for (int i = 3; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--start" && i + 1 < argc) {start = std::stod(argv[++i]);}
    else if (a == "--duration" && i + 1 < argc) {duration = std::stod(argv[++i]);}
    else if (a == "--gt" && i + 1 < argc) {gt_path = argv[++i];}
    else if (a == "--base-frame" && i + 1 < argc) {base_frame = argv[++i];}
    else if (a == "--vo-dropout" && i + 1 < argc) {dropout_spec = argv[++i];}
    else if (a == "--optical" && i + 1 < argc) {optical_arg = argv[++i];}
    else if (a == "--profile" && i + 1 < argc) {
      if (!cfg.applyProfile(argv[++i])) {std::cerr << "unknown profile " << argv[i] << " (default|sim_rig)\n"; return 2;}
      profile = argv[i];
    }
    else if (a == "--vo-cache-save" && i + 1 < argc) {cache_save = argv[++i];}
    else if (a == "--vo-cache-load" && i + 1 < argc) {cache_load = argv[++i];}
    else if (a == "--freeze-bias") {overrides.emplace_back("freeze_biases", 1.0);}
    else if (a == "--param" && i + 1 < argc) {
      const std::string kv = argv[++i];
      const auto eq = kv.find('=');
      if (eq == std::string::npos) {std::cerr << "--param expects key=value\n"; return 2;}
      overrides.emplace_back(kv.substr(0, eq), std::stod(kv.substr(eq + 1)));
    } else {std::cerr << "unknown arg " << a << "\n"; return 2;}
  }
  for (const auto & kv : overrides) {
    if (!cfg.set(kv.first, kv.second)) {
      std::cerr << "unknown parameter '" << kv.first << "'; known:";
      for (const auto & k : VioConfig::keys()) {std::cerr << " " << k;}
      std::cerr << "\n";
      return 2;
    }
  }
  const bool has_user_start = start > -1e17;
  std::vector<std::pair<double, double>> dropouts;   // [t0, t1)
  {
    std::istringstream ss(dropout_spec);
    std::string item;
    while (std::getline(ss, item, ',')) {
      if (item.empty()) {continue;}
      const auto c = item.find(':');
      if (c == std::string::npos) {std::cerr << "--vo-dropout expects t0:dur[,t0:dur...]\n"; return 2;}
      const double t0 = std::stod(item.substr(0, c)), d = std::stod(item.substr(c + 1));
      dropouts.emplace_back(t0, t0 + d);
    }
  }
  storeyloc_vo::OpticalMode optical_mode;
  try {optical_mode = storeyloc_vo::parseOpticalMode(optical_arg);}
  catch (const std::exception & e) {std::cerr << e.what() << "\n"; return 2;}
  std::filesystem::create_directories(out_dir);

  std::vector<GtPose> gt;
  if (!gt_path.empty()) {
    if (!std::filesystem::exists(gt_path)) {std::cerr << "ground truth file not found: " << gt_path << "\n"; return 2;}
    gt = loadGt(gt_path);
  }
  std::cout << "ground truth: " << (gt.empty() ? std::string("none (identity start; pass --gt to anchor at the GT pose)") :
    gt_path + " (" + std::to_string(gt.size()) + " poses)") << "\n";

  rosbag2_cpp::readers::SequentialReader reader;
  rosbag2_storage::StorageOptions so;
  so.uri = bag_dir;
  so.storage_id = "mcap";
  rosbag2_cpp::ConverterOptions co;
  co.input_serialization_format = "cdr";
  co.output_serialization_format = "cdr";
  reader.open(so, co);
  rosbag2_storage::StorageFilter filt;
  filt.topics = {"/rgbd/image", "/rgbd/depth_image", "/rgbd/camera_info", "/tf_static", "/imu"};
  if (!cache_load.empty()) {filt.topics = {"/rgbd/camera_info", "/tf_static", "/imu"};}
  reader.set_filter(filt);

  rclcpp::Serialization<sensor_msgs::msg::Image> ser_img;
  rclcpp::Serialization<sensor_msgs::msg::CameraInfo> ser_ci;
  rclcpp::Serialization<sensor_msgs::msg::Imu> ser_imu;
  rclcpp::Serialization<tf2_msgs::msg::TFMessage> ser_tf;

  Iso T_base_imu = Iso::Identity(), T_base_camlink = Iso::Identity();
  bool have_imu_tf = false, have_cam_tf = false, have_K = false;
  storeyloc_vo::CameraExtrinsic cam_ex;
  storeyloc_vo::Intrinsics K;
  std::unique_ptr<VoAdapter> vo;
  VioPipeline pipe(cfg);
  bool extrinsics_set = false;

  std::map<int64_t, sensor_msgs::msg::Image> rgb_pending, depth_pending;
  std::ofstream f_traj(out_dir + "/vio_traj.tum"), f_stats(out_dir + "/vio_stats.csv");
  f_stats << "stamp,vo_status,updated,gate_rejected,update_status,mahal2,bridging_s,shifted,chain_start,"
             "bgx,bgy,bgz,bax,bay,baz,sbgx,sbgy,sbgz,sbax,sbay,sbaz,vx,vy,vz,"
             "cxx,cyy,czz,crr,cpp,cyw,vo_inliers,vo_sigma_t_max,vo_ms,dropout,gnorm,res_rx,res_ry,res_rz,res_px,res_py,res_pz";
  for (int i = 0; i < 6; ++i) {for (int j = i; j < 6; ++j) {f_stats << ",dc" << i << j;}}
  f_stats << "\n";

  Iso T_anchor = Iso::Identity();
  bool anchored = false;
  size_t n_frames = 0, n_skipped_gt = 0, n_dropout_frames = 0, n_updates = 0, n_gate_rej = 0, n_out = 0;
  size_t n_ok = 0, n_deg = 0, n_lost = 0;
  double total_vo_ms = 0, last_stamp = 0;
  bool was_in_dropout = false, done = false;
  std::vector<std::pair<double, std::pair<Eigen::Vector3d, Eigen::Vector3d>>> imu_head;  // for still means
  double imu_t0 = -1;
  Eigen::Vector3d still_gyro = Eigen::Vector3d::Zero(), still_acc = Eigen::Vector3d::Zero(),
    still_gyro_sq = Eigen::Vector3d::Zero(), still_acc_sq = Eigen::Vector3d::Zero();
  size_t still_n = 0;
  const double kStillSeconds = 4.0;

  auto flushOutputs = [&](bool dropout, int inliers, double sigma_t, double vo_ms) {
      for (const VioOutput & o : pipe.takeOutputs()) {
        if (!anchored) {
          Iso Tgt;
          if (!gt.empty() && gtAt(gt, o.stamp, Tgt)) {T_anchor = Tgt * o.T_odom_base.inverse();}
          anchored = true;
        }
        writeTum(f_traj, o.stamp, T_anchor * o.T_odom_base);
        ++n_out;
        if (o.updated) {++n_updates;}
        if (o.gate_rejected) {++n_gate_rej;}
        char buf[2048];
        int n = std::snprintf(buf, sizeof buf,
            "%.6f,%s,%d,%d,%s,%.4f,%.4f,%d,%d,%.6e,%.6e,%.6e,%.6e,%.6e,%.6e,%.3e,%.3e,%.3e,%.3e,%.3e,%.3e,%.5f,%.5f,%.5f,"
            "%.4e,%.4e,%.4e,%.4e,%.4e,%.4e,%d,%.4f,%.2f,%d,%.6f,%.4e,%.4e,%.4e,%.4e,%.4e,%.4e",
            o.stamp, toString(o.vo_quality), o.updated ? 1 : 0, o.gate_rejected ? 1 : 0, toString(o.update_status),
            o.mahalanobis2, o.bridging_s, o.shifted ? 1 : 0, o.chain_start ? 1 : 0, o.bias_gyro.x(), o.bias_gyro.y(),
            o.bias_gyro.z(), o.bias_accel.x(), o.bias_accel.y(), o.bias_accel.z(), o.sigma_bias_gyro.x(),
            o.sigma_bias_gyro.y(), o.sigma_bias_gyro.z(), o.sigma_bias_accel.x(), o.sigma_bias_accel.y(),
            o.sigma_bias_accel.z(), o.v_base.x(), o.v_base.y(), o.v_base.z(), o.cov_pose(0, 0), o.cov_pose(1, 1),
            o.cov_pose(2, 2), o.cov_pose(3, 3), o.cov_pose(4, 4), o.cov_pose(5, 5), inliers, sigma_t, vo_ms,
            dropout ? 1 : 0, o.gravity_odom.norm(), o.residual(0), o.residual(1), o.residual(2), o.residual(3), o.residual(4), o.residual(5));
        std::string row(buf, static_cast<size_t>(n));
        for (int i = 0; i < 6; ++i) {
          for (int j = i; j < 6; ++j) {
            n = std::snprintf(buf, sizeof buf, ",%.5e", o.delta_cov(i, j));
            row.append(buf, static_cast<size_t>(n));
          }
        }
        f_stats << row << "\n";
      }
    };

  struct CachedFrame
  {
    double stamp;
    int quality, flags;   // flags: 1 = chain_start, 2 = reinitialized
    double T[16], cov[36];
    int inliers;
    double sigma_t;
  };
  std::vector<CachedFrame> cache_out, cache_in;
  size_t cache_idx = 0;
  if (!cache_load.empty()) {
    std::ifstream f(cache_load, std::ios::binary);
    if (!f) {std::cerr << "cannot read " << cache_load << "\n"; return 2;}
    CachedFrame c;
    while (f.read(reinterpret_cast<char *>(&c), sizeof c)) {cache_in.push_back(c);}
    std::cout << "VO cache: " << cache_in.size() << " frames from " << cache_load << "\n";
  }

  // Common per-frame path. make() returns the VO measurement (runs the VO or reads the cache); it is not called for frames
  // that are skipped or fall into a camera outage.
  auto processFrame = [&](double t, const std::function<VoMeasurement(int &, double &, double &)> & make) {
      if (t < start) {return;}
      if (duration >= 0 && start >= -1e17 && t > start + duration) {done = true; return;}
      if (!gt.empty()) {
        Iso Tgt;
        if (!gtAt(gt, t, Tgt)) {++n_skipped_gt; return;}
      }
      // --duration without --start counts from the first processed frame (GT-covered if --gt is given)
      if (duration >= 0 && start < -1e17) {start = t;}
      last_stamp = t;
      ++n_frames;
      bool in_dropout = false;
      for (const auto & d : dropouts) {in_dropout |= (t >= d.first && t < d.second);}
      if (in_dropout) {
        ++n_dropout_frames;
        VoMeasurement m;   // no camera: LOST, not a re-initialisation
        m.stamp = t;
        pipe.addVo(m);
        was_in_dropout = true;
        flushOutputs(true, 0, 0.0, 0.0);
        return;
      }
      int inliers = 0;
      double sigma_t = 0.0, ms = 0.0;
      VoMeasurement m = make(inliers, sigma_t, ms);
      if (was_in_dropout) {
        was_in_dropout = false;
        if (!cache_in.empty()) {   // (live: the VO was restarted inside make() before tracking this frame)
          // replay: the restarted VO would deliver a fresh chain start here
          m = VoMeasurement();
          m.stamp = t;
          m.quality = VoQuality::kOk;
          m.chain_start = true;
          m.cov_prev_curr.setZero();
        }
      }
      total_vo_ms += ms;
      (m.quality == VoQuality::kOk ? n_ok : m.quality == VoQuality::kDegraded ? n_deg : n_lost)++;
      pipe.addVo(m);
      flushOutputs(false, inliers, sigma_t, ms);
    };

  auto process = [&](const sensor_msgs::msg::Image & rgb, const sensor_msgs::msg::Image & dep) {
      const double t = stampSec(rgb.header.stamp);
      processFrame(t, [&](int & inliers, double & sigma_t, double & ms) {
          if (was_in_dropout) {vo->restart();}   // (processFrame resets the flag afterwards; restart before tracking)
          const cv::Mat gray = toGray(rgb);
          const cv::Mat d = toDepthMeters(dep);
          const auto t0 = std::chrono::steady_clock::now();
          const VoMeasurement m = vo->process(gray, d, t);
          ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
          inliers = vo->last().inliers;
          sigma_t = vo->last().sigma_t_max;
          if (!cache_save.empty()) {
            CachedFrame c{};
            c.stamp = t;
            c.quality = static_cast<int>(m.quality);
            c.flags = (m.chain_start ? 1 : 0) | (m.reinitialized ? 2 : 0);
            Eigen::Map<Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(c.T) = m.T_prev_curr.matrix();
            Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>(c.cov) = m.cov_prev_curr;
            c.inliers = inliers;
            c.sigma_t = sigma_t;
            cache_out.push_back(c);
          }
          return m;
        });
    };

  auto processCached = [&](const CachedFrame & c) {
      processFrame(c.stamp, [&](int & inliers, double & sigma_t, double &) {
          VoMeasurement m;
          m.stamp = c.stamp;
          m.quality = static_cast<VoQuality>(c.quality);
          m.chain_start = c.flags & 1;
          m.reinitialized = c.flags & 2;
          m.T_prev_curr.matrix() = Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(c.T);
          m.cov_prev_curr = Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>(c.cov);
          inliers = c.inliers;
          sigma_t = c.sigma_t;
          return m;
        });
    };

  bool failed = false;
  while (reader.has_next() && !done && !failed) {
    auto msg = reader.read_next();
    rclcpp::SerializedMessage sm(*msg->serialized_data);
    if (msg->topic_name == "/tf_static") {
      tf2_msgs::msg::TFMessage tf;
      ser_tf.deserialize_message(&sm, &tf);
      for (const auto & x : tf.transforms) {
        if (x.header.frame_id != base_frame) {continue;}
        if (x.child_frame_id == "camera_link") {T_base_camlink = toIso(x.transform); have_cam_tf = true;}
        if (x.child_frame_id == "imu_link") {T_base_imu = toIso(x.transform); have_imu_tf = true;}
      }
      if (have_cam_tf && have_imu_tf && !extrinsics_set) {
        cam_ex = storeyloc_vo::resolveCameraExtrinsic(T_base_camlink, optical_mode);
        Extrinsics ex;
        ex.T_base_imu = T_base_imu;
        ex.T_base_cam = cam_ex.T_base_optical;
        pipe.setExtrinsics(ex);
        extrinsics_set = true;
        std::cout << "base->imu_link t=(" << T_base_imu.translation().transpose() << ")  base->camera_link t=("
                  << T_base_camlink.translation().transpose() << ")  " << cam_ex.reason << "\n";
      }
    } else if (msg->topic_name == "/rgbd/camera_info") {
      if (have_K) {continue;}
      sensor_msgs::msg::CameraInfo ci;
      ser_ci.deserialize_message(&sm, &ci);
      K.fx = ci.k[0]; K.fy = ci.k[4]; K.cx = ci.k[2]; K.cy = ci.k[5];
      have_K = true;
      std::cout << "intrinsics fx=" << K.fx << " fy=" << K.fy << " cx=" << K.cx << " cy=" << K.cy << "\n";
      vo = std::make_unique<VoAdapter>(K);
    } else if (msg->topic_name == "/imu") {
      if (!extrinsics_set) {continue;}
      sensor_msgs::msg::Imu im;
      ser_imu.deserialize_message(&sm, &im);
      const double t = stampSec(im.header.stamp);
      if (has_user_start && t < start) {continue;}
      if (imu_t0 < 0) {imu_t0 = t;}
      ImuSample s;
      s.timestamp_s = t;
      s.gyro = Eigen::Vector3d(im.angular_velocity.x, im.angular_velocity.y, im.angular_velocity.z);
      s.accel = Eigen::Vector3d(im.linear_acceleration.x, im.linear_acceleration.y, im.linear_acceleration.z);
      if (t - imu_t0 <= kStillSeconds) {
        still_gyro += s.gyro; still_acc += s.accel;
        still_gyro_sq += s.gyro.cwiseAbs2(); still_acc_sq += s.accel.cwiseAbs2();
        ++still_n;
      }
      while (cache_idx < cache_in.size() && cache_in[cache_idx].stamp <= t && !done) {processCached(cache_in[cache_idx++]);}
      pipe.addImu(s);
      if (pipe.state() == PipelineState::kInitFailed) {failed = true;}
    } else {
      if (!extrinsics_set || !have_K) {continue;}
      sensor_msgs::msg::Image im;
      ser_img.deserialize_message(&sm, &im);
      const int64_t key = stampNs(im.header.stamp);
      const bool is_rgb = msg->topic_name == "/rgbd/image";
      auto & mine = is_rgb ? rgb_pending : depth_pending;
      auto & other = is_rgb ? depth_pending : rgb_pending;
      auto it = other.find(key);
      if (it != other.end()) {
        process(is_rgb ? im : it->second, is_rgb ? it->second : im);
        other.erase(it);
        for (auto * m : {&rgb_pending, &depth_pending}) {
          while (!m->empty() && m->begin()->first < key - 1000000000LL) {m->erase(m->begin());}
        }
      } else {
        mine[key] = std::move(im);
      }
      if (pipe.state() == PipelineState::kInitFailed) {failed = true;}
    }
  }
  while (cache_idx < cache_in.size() && !done && !failed) {processCached(cache_in[cache_idx++]);}
  flushOutputs(false, 0, 0.0, 0.0);
  if (!cache_save.empty()) {
    std::ofstream f(cache_save, std::ios::binary);
    for (const auto & c : cache_out) {f.write(reinterpret_cast<const char *>(&c), sizeof c);}
    std::cout << "VO cache: wrote " << cache_out.size() << " frames to " << cache_save << "\n";
  }
  f_traj.close();
  f_stats.close();

  const bool init_failed = pipe.state() == PipelineState::kInitFailed || !pipe.running();
  // meta.json
  {
    std::ofstream m(out_dir + "/meta.json");
    m << "{\n";
    m << "  \"tool\": \"vio_bag_tool\",\n  \"bag\": \"" << bag_dir << "\",\n";
    m << "  \"start\": " << (start < -1e17 ? std::string("null") : std::to_string(start)) << ", \"duration\": "
      << (duration < 0 ? std::string("null") : std::to_string(duration)) << ",\n";
    m << "  \"gt\": " << (gt.empty() ? std::string("null") : "\"" + gt_path + "\"") << ",\n";
    m << "  \"vo_dropouts\": [";
    for (size_t i = 0; i < dropouts.size(); ++i) {
      m << (i ? ", " : "") << "[" << dropouts[i].first << ", " << dropouts[i].second << "]";
    }
    m << "],\n";
    m << "  \"base_frame\": \"" << base_frame << "\", \"profile\": \"" << profile << "\",\n";
    m << "  \"T_base_imu\": " << jsonMat(T_base_imu) << ",\n";
    m << "  \"T_base_camera_link\": " << jsonMat(cam_ex.T_base_link) << ",\n";
    m << "  \"T_base_camera_optical\": " << jsonMat(cam_ex.T_base_optical) << ",\n";
    m << "  \"optical_rotation_applied\": " << (cam_ex.optical_applied ? "true" : "false") << ",\n";
    m << "  \"optical_mode\": \"" << optical_arg << "\", \"optical_reason\": \"" << cam_ex.reason << "\",\n";
    m << "  \"intrinsics\": {\"fx\": " << K.fx << ", \"fy\": " << K.fy << ", \"cx\": " << K.cx << ", \"cy\": " << K.cy << "},\n";
    m << "  \"params\": {";
    bool first = true;
    for (const auto & kv : pipe.config().asMap()) {
      m << (first ? "" : ", ") << "\"" << kv.first << "\": " << kv.second;
      first = false;
    }
    m << "},\n";
    m << "  \"init_ok\": " << (pipe.running() ? "true" : "false") << ", \"init_time\": " << pipe.initTime() << ",\n";
    m << "  \"init_summary\": \"" << pipe.initSummary() << "\", \"failure\": \"" << pipe.failureReason() << "\",\n";
    m << "  \"init_gyro_bias\": " << jsonVec(pipe.initResult().gyro_bias) << ",\n";
    if (still_n > 0) {
      const Eigen::Vector3d gm = still_gyro / static_cast<double>(still_n), am = still_acc / static_cast<double>(still_n);
      const Eigen::Vector3d gs = (still_gyro_sq / static_cast<double>(still_n) - gm.cwiseAbs2()).cwiseMax(0.0).cwiseSqrt();
      const Eigen::Vector3d as = (still_acc_sq / static_cast<double>(still_n) - am.cwiseAbs2()).cwiseMax(0.0).cwiseSqrt();
      m << "  \"imu_first_seconds\": {\"seconds\": " << kStillSeconds << ", \"n\": " << still_n << ", \"gyro_mean\": "
        << jsonVec(gm) << ", \"gyro_std\": " << jsonVec(gs) << ", \"accel_mean\": " << jsonVec(am) << ", \"accel_std\": "
        << jsonVec(as) << "},\n";
    }
    m << "  \"counts\": {\"frames\": " << n_frames << ", \"outputs\": " << n_out << ", \"skipped_outside_gt\": "
      << n_skipped_gt << ", \"dropout_frames\": " << n_dropout_frames << ", \"vo_ok\": " << n_ok << ", \"vo_degraded\": "
      << n_deg << ", \"vo_lost\": " << n_lost << ", \"updates_accepted\": " << n_updates << ", \"gate_rejected\": "
      << n_gate_rej << ", \"dropped_vo\": " << pipe.droppedVo() << ", \"imu_gaps\": " << pipe.filter().imuGaps()
      << ", \"imu_dropped\": " << pipe.filter().droppedImuSamples() << "},\n";
    m << "  \"vo_mean_ms\": " << (n_frames > n_dropout_frames ? total_vo_ms / static_cast<double>(n_frames - n_dropout_frames) : 0.0)
      << "\n}\n";
  }
  if (init_failed) {
    std::cerr << "VIO FAILED: " << (pipe.failureReason().empty() ? "pipeline never initialised (no IMU / frames?)" :
      pipe.failureReason()) << "\n";
    return 3;
  }
  std::printf("init: %s\n", pipe.initSummary().c_str());
  std::printf("frames=%zu outputs=%zu (skipped outside GT: %zu, dropout frames: %zu)  VO OK=%zu DEG=%zu LOST=%zu  "
    "updates accepted=%zu gate-rejected=%zu  mean VO %.2f ms/frame\n", n_frames, n_out, n_skipped_gt, n_dropout_frames,
    n_ok, n_deg, n_lost, n_updates, n_gate_rej,
    n_frames > n_dropout_frames ? total_vo_ms / static_cast<double>(n_frames - n_dropout_frames) : 0.0);
  (void)last_stamp;
  return n_out == 0 ? 1 : 0;
}
