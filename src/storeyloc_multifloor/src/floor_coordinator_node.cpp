// Multi-floor coordinator node. See floor_coordinator.hpp for the state machine.
//
// In : /floor/belief, /pcl_pose, /lidar/points, /map/floor_info
// Out: /lidar/points_gated (localizer input), /map/select_floor, /initialpose,
//      /localization/pose (PoseStamped in the current floor's frame, header.frame_id = "floor_<k>"),
//      /localization/pose_hint (same, but also repeated at `hint_rate_hz` while scans are gated: input for the floor
//      estimator's zone test), /coordinator/event (JSON log of every step).
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <deque>
#include <iomanip>
#include <map>
#include <mutex>
#include <thread>
#include <sstream>

#include "storeyloc_interfaces/msg/floor_belief.hpp"
#include "storeyloc_multifloor/floor_coordinator.hpp"
#include "storeyloc_map_server/strataslam_map.hpp"

using storeyloc::CoordAction;

class CoordinatorNode : public rclcpp::Node
{
public:
  CoordinatorNode()
  : Node("floor_coordinator")
  {
    const auto map_dir = declare_parameter<std::string>("map_dir", "");
    auto p = storeyloc::loadCoordinatorParamsFromMap(map_dir);
    p.initial_floor = declare_parameter<int>("initial_floor", 0);
    p.rewind_s = declare_parameter<double>("rewind_s", p.rewind_s);
    p.map_wait_timeout_s = declare_parameter<double>("map_wait_timeout_s", p.map_wait_timeout_s);
    p.post_map_delay_s = declare_parameter<double>("post_map_delay_s", p.post_map_delay_s);
    p.resume_delay_s = declare_parameter<double>("resume_delay_s", p.resume_delay_s);
    p.gate_elevator = declare_parameter<bool>("gate_elevator", true);
    p.elevator_max_speed = declare_parameter<double>("elevator_max_speed", p.elevator_max_speed);
    p.elevator_speed_window_s = declare_parameter<double>("elevator_speed_window_s", p.elevator_speed_window_s);
    p.gate_stairs = declare_parameter<bool>("gate_stairs", true);
    p.search_enabled = declare_parameter<bool>("search_enabled", true);
    p.search_radius = declare_parameter<double>("search_radius", p.search_radius);
    p.search_retry_s = declare_parameter<double>("search_retry_s", p.search_retry_s);
    p.search_stage1_after_s = declare_parameter<double>("search_stage1_after_s", p.search_stage1_after_s);
    p.search_stage2_after_s = declare_parameter<double>("search_stage2_after_s", p.search_stage2_after_s);
    p.search_stage1_radius_mult = declare_parameter<double>("search_stage1_radius_mult", p.search_stage1_radius_mult);
    p.search_max_radius = declare_parameter<double>("search_max_radius", p.search_max_radius);
    p.fit_bad_score = declare_parameter<double>("fit_bad_score", p.fit_bad_score);
    p.fit_bad_s = declare_parameter<double>("fit_bad_s", p.fit_bad_s);
    p.fit_grace_s = declare_parameter<double>("fit_grace_s", p.fit_grace_s);
    p.max_gate_s = declare_parameter<double>("max_gate_s", p.max_gate_s);
    p.fit_suspect_floor = declare_parameter<double>("fit_suspect_floor", p.fit_suspect_floor);
    p.fit_suspect_ratio = declare_parameter<double>("fit_suspect_ratio", p.fit_suspect_ratio);
    p.verify_min_dist = declare_parameter<double>("verify_min_dist", p.verify_min_dist);
    p.verify_cost_ratio = declare_parameter<double>("verify_cost_ratio", p.verify_cost_ratio);
    p.verify_window_s = declare_parameter<double>("verify_window_s", p.verify_window_s);
    const bool verify_enabled = declare_parameter<bool>("verify_enabled", true);
    verify_radius_ = declare_parameter<double>("verify_radius", 2.5);
    // Acceptance ceilings at EVERY stage (lost, false-alarm and switch searches). Accepted healthy searches (fix/, heldout_s08/
    // logs, 40 searches): cost 0.001-0.031 (0.047 in one baseline run), inlier 0.94-1.00; wrongly accepted ones: cost 0.08 / 0.13,
    // inlier 0.83 / 0.76-0.88.
    wide_min_inlier_ = declare_parameter<double>("search_min_inlier_wide", 0.9);
    wide_max_cost_ = declare_parameter<double>("search_max_cost_wide", 0.05);
    global_step_ = declare_parameter<double>("search_global_step", 0.75);
    p.lost_timeout_s = declare_parameter<double>("lost_timeout_s", p.lost_timeout_s);
    p.post_switch_lost_timeout_s = declare_parameter<double>("post_switch_lost_timeout_s", p.post_switch_lost_timeout_s);
    p.lost_radius_rate = declare_parameter<double>("lost_radius_rate", p.lost_radius_rate);
    sp_.step = declare_parameter<double>("search_step", sp_.step);
    sp_.yaw_range = declare_parameter<double>("search_yaw_range_deg", 45.0) * M_PI / 180.0;
    sp_.yaw_step = declare_parameter<double>("search_yaw_step_deg", 15.0) * M_PI / 180.0;
    sp_.min_inlier = declare_parameter<double>("search_min_inlier", 0.9);
    sp_.max_cost = declare_parameter<double>("search_max_cost", 0.05);
    sp_.ambiguity_ratio = declare_parameter<double>("search_ambiguity_ratio", sp_.ambiguity_ratio);
    sp_.max_range = declare_parameter<double>("search_max_range", sp_.max_range);
    sp_.lidar_z = declare_parameter<double>("lidar_z", sp_.lidar_z);
    const auto zones_file = declare_parameter<std::string>("zones_file", "");
    if (!zones_file.empty()) {
      const YAML::Node y = YAML::LoadFile(zones_file);
      if (y["arrival_poses"]) {
        for (const auto & n : y["arrival_poses"]) {
          storeyloc::ArrivalPose a;
          a.floor = n["floor"].as<int>();
          a.kind = n["kind"].as<std::string>();
          a.label = n["label"] ? n["label"].as<std::string>() : "arrival";
          const auto v = n["pose"].as<std::vector<double>>();
          a.pose.linear() = Eigen::AngleAxisd(v[2], Eigen::Vector3d::UnitZ()).toRotationMatrix();
          a.pose.translation() = Eigen::Vector3d(v[0], v[1], static_cast<size_t>(a.floor) < p.floor_z.size() ? p.floor_z[a.floor] : 0.0);
          p.arrivals.push_back(a);
        }
        RCLCPP_INFO(get_logger(), "loaded %zu arrival poses from %s", p.arrivals.size(), zones_file.c_str());
      }
    }
    if (declare_parameter<bool>("prebuild_distance_fields", true) && p.search_enabled) {
      // Same filtered clouds the map server publishes (floor-local frame, min_component_keyframes=20 drops islands).
      const int min_comp = declare_parameter<int>("min_component_keyframes", 20);
      workers_.emplace_back([this, map_dir, min_comp]() {
        try {
          storeyloc::LoadOptions lo;
          lo.frame_source = storeyloc::FrameSource::FloorLocal;
          lo.voxel_leaf = 0.1;
          lo.min_component_keyframes = min_comp;
          const auto map = storeyloc::StrataMap::load(map_dir, lo);
          for (const auto & fl : map.floors()) {
            const auto t0 = std::chrono::steady_clock::now();
            std::vector<Eigen::Vector3d> pts;
            pts.reserve(fl.cloud->size());
            for (const auto & q : *fl.cloud) {pts.emplace_back(q.x, q.y, q.z);}
            auto df = std::make_shared<storeyloc::DistanceField>();
            df->build(pts, 0.15, sp_.clip);
            std::lock_guard<std::mutex> lk(mtx_);
            if (!df_.count(fl.index)) {df_[fl.index] = df;}
            RCLCPP_INFO(get_logger(), "prebuilt distance field floor %d from filtered map (dropped %zu keyframes): %zu points, %.0f ms",
              fl.index, fl.dropped_keyframes.size(), pts.size(),
              1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
          }
        } catch (const std::exception & e) {
          RCLCPP_WARN(get_logger(), "prebuild distance fields failed: %s", e.what());
        }
      });
    }
    p.search_fn = [this](const storeyloc::SearchRequest & rq) {return runSearch(rq);};
    if (verify_enabled) {p.verify_fn = [this](const storeyloc::VerifyRequest & rq) {return runVerify(rq);};}
    const double hint_hz = declare_parameter<double>("hint_rate_hz", 5.0);
    sp_.radius = p.search_radius;
    coord_ = std::make_unique<storeyloc::FloorCoordinator>(p);
    for (size_t i = 0; i < p.floor_z.size(); ++i) {
      RCLCPP_INFO(get_logger(), "floor %zu: T_map_floor t=(%.3f %.3f %.3f) base z at rest %.3f", i,
        p.T_map_floor[i].translation().x(), p.T_map_floor[i].translation().y(),
        p.T_map_floor[i].translation().z(), p.floor_z[i]);
    }

    gated_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/lidar/points_gated", rclcpp::SensorDataQoS());
    select_pub_ = create_publisher<std_msgs::msg::Int32>("/map/select_floor", 10);
    init_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", rclcpp::SystemDefaultsQoS());
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/localization/pose", 50);
    hint_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/localization/pose_hint", 50);
    event_pub_ = create_publisher<std_msgs::msg::String>("/coordinator/event", 50);
    status_pub_ = create_publisher<std_msgs::msg::String>("/localization/status", 50);

    belief_sub_ = create_subscription<storeyloc_interfaces::msg::FloorBelief>(
      "/floor/belief", 10, [this](storeyloc_interfaces::msg::FloorBelief::ConstSharedPtr m) {
        coord_->onBelief(stamp(m->header.stamp), m->floor, m->state, m->transition_kind);
        flush();
      });
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/pcl_pose", 50, [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {
        const auto & q = m->pose.pose.orientation;
        const auto & t = m->pose.pose.position;
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
        T.translation() = Eigen::Vector3d(t.x, t.y, t.z);
        if (coord_->onPose(now().seconds(), stamp(m->header.stamp), T)) {
          geometry_msgs::msg::PoseStamped out;
          out.header = m->header;
          out.header.frame_id = "floor_" + std::to_string(coord_->floor());
          out.pose = m->pose.pose;
          pose_pub_->publish(out);
          hint_pub_->publish(out);
        }
      });
    align_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/alignment_status", rclcpp::QoS(rclcpp::KeepLast(50)).reliable(),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {
        for (const auto & st : m->status) {
          for (const auto & kv : st.values) {
            if (kv.key == "fitness_score") {
              try {coord_->onAlignment(now().seconds(), std::stod(kv.value), stamp(m->header.stamp));} catch (const std::exception &) {}
            }
          }
        }
        flush();
      });
    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/lidar/points", rclcpp::SensorDataQoS().keep_last(20),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
        ++n_in_;
        last_scan_ = m;
        {
          std::lock_guard<std::mutex> lk(scan_mtx_);
          recent_scans_.push_back(m);
          while (recent_scans_.size() > 12) {recent_scans_.pop_front();}
        }
        if (coord_->onScan(now().seconds(), stamp(m->header.stamp))) {
          ++n_fwd_;
          gated_pub_->publish(*m);
        }
      });
    map_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {onMap(*m);});
    info_sub_ = create_subscription<std_msgs::msg::String>(
      "/map/floor_info", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        const auto pos = m->data.find("\"floor\":");
        if (pos == std::string::npos) {return;}
        const int fl = std::atoi(m->data.c_str() + pos + 8);
        ensureField(fl);
        coord_->onFloorInfo(now().seconds(), fl);
        flush();
      });
    timer_ = create_timer(std::chrono::milliseconds(50), [this]() {
      coord_->tick(now().seconds());
      flush();
      const std::string st = coord_->status();
      if (st != last_status_) {
        last_status_ = st;
        std_msgs::msg::String sm;
        sm.data = st;
        status_pub_->publish(sm);
        std::ostringstream js;
        js << std::fixed << std::setprecision(3) << "{\"t\": " << now().seconds() << ", \"type\": \"status\", \"floor\": "
           << coord_->floor() << ", \"text\": \"" << st << "\"}";
        std_msgs::msg::String ev;
        ev.data = js.str();
        event_pub_->publish(ev);
      }
    });
    if (hint_hz > 0.0) {
      hint_timer_ = create_timer(std::chrono::duration<double>(1.0 / hint_hz), [this]() {
        int f;
        Eigen::Isometry3d T;
        if (coord_->state() != storeyloc::CoordState::Tracking && coord_->hint(&f, &T)) {publishHint(f, T);}
      });
    }
    RCLCPP_INFO(get_logger(), "floor_coordinator ready: initial_floor=%d", p.initial_floor);
  }

  ~CoordinatorNode() override
  {
    for (auto & w : workers_) {if (w.joinable()) {w.join();}}
    RCLCPP_INFO(get_logger(), "scans in=%ld forwarded=%ld (gated %ld)", n_in_, n_fwd_, n_in_ - n_fwd_);
  }

private:
  static double stamp(const builtin_interfaces::msg::Time & t) {return t.sec + t.nanosec * 1e-9;}

  void onMap(const sensor_msgs::msg::PointCloud2 & m)
  {
    pending_map_ = std::make_shared<sensor_msgs::msg::PointCloud2>(m);   // distance field built lazily if the floor has none
  }

  void ensureField(int floor)
  {
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (df_.count(floor) || !pending_map_) {return;}
    }
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<Eigen::Vector3d> pts;
    pts.reserve(pending_map_->width * pending_map_->height);
    sensor_msgs::PointCloud2ConstIterator<float> ix(*pending_map_, "x"), iy(*pending_map_, "y"), iz(*pending_map_, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {pts.emplace_back(*ix, *iy, *iz);}
    auto df = std::make_shared<storeyloc::DistanceField>();
    df->build(pts, 0.15, sp_.clip);
    std::lock_guard<std::mutex> lk(mtx_);
    df_[floor] = df;
    RCLCPP_INFO(get_logger(), "distance field for floor %d built from /map: %zu points, %.0f ms", floor, pts.size(),
      1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  }

  storeyloc::SearchOutcome runSearch(const storeyloc::SearchRequest & rq)
  {
    const int floor = rq.floor;
    storeyloc::SearchOutcome o;
    std::shared_ptr<storeyloc::DistanceField> dfp;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      auto it = df_.find(floor);
      if (it != df_.end()) {dfp = it->second;}
    }
    if (!dfp) {o.info = "no distance field for floor " + std::to_string(floor); return o;}
    if (!last_scan_ || stamp(last_scan_->header.stamp) <= last_searched_stamp_) {return o;}   // wait for a new scan
    last_searched_stamp_ = stamp(last_scan_->header.stamp);
    std::vector<Eigen::Vector3d> raw;
    raw.reserve(last_scan_->width * last_scan_->height);
    sensor_msgs::PointCloud2ConstIterator<float> ix(*last_scan_, "x"), iy(*last_scan_, "y"), iz(*last_scan_, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {raw.emplace_back(*ix, *iy, *iz);}
    const auto t0 = std::chrono::steady_clock::now();
    storeyloc::SearchParams sp = sp_;
    sp.yaw_range = rq.yaw_range;
    if (rq.stage >= 1) {sp.min_inlier = std::max(sp.min_inlier, wide_min_inlier_); sp.max_cost = std::min(sp.max_cost, wide_max_cost_);}
    storeyloc::SearchResult r;
    if (rq.global) {
      const double z = rq.seeds.empty() ? 0.0 : rq.seeds.front().pose.translation().z();
      r = storeyloc::searchPoseGlobal(*dfp, raw, z, sp, global_step_, sp.yaw_step);
    } else {
      r = storeyloc::searchPose(*dfp, raw, rq.seeds, sp, rq.radius);
    }
    const double ms = 1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    o.ran = true;
    o.ok = r.ok;
    o.pose = r.pose;
    char b[256];
    std::snprintf(b, sizeof b, "%s; cost %.3f inlier %.2f far_cost %.3f cand %zu pose (%.3f, %.3f, yaw %.3f) %.0f ms",
      r.why.c_str(), r.cost, r.inlier, r.far_cost, r.n_candidates, r.pose.translation().x(), r.pose.translation().y(),
      std::atan2(r.pose.linear()(1, 0), r.pose.linear()(0, 0)), ms);
    o.info = b;
    return o;
  }

  storeyloc::VerifyOutcome runVerify(const storeyloc::VerifyRequest & rq)
  {
    storeyloc::VerifyOutcome o;
    std::shared_ptr<storeyloc::DistanceField> dfp;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      auto it = df_.find(rq.floor);
      if (it != df_.end()) {dfp = it->second;}
    }
    sensor_msgs::msg::PointCloud2::ConstSharedPtr scan;
    {
      std::lock_guard<std::mutex> lk(scan_mtx_);
      for (auto it = recent_scans_.rbegin(); it != recent_scans_.rend(); ++it) {
        if (std::abs(stamp((*it)->header.stamp) - rq.stamp) < 0.02) {scan = *it; break;}
      }
    }
    if (!dfp || !scan) {o.info = "no map or no scan for this stamp"; return o;}
    std::vector<Eigen::Vector3d> raw;
    raw.reserve(scan->width * scan->height);
    sensor_msgs::PointCloud2ConstIterator<float> ix(*scan, "x"), iy(*scan, "y"), iz(*scan, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {raw.emplace_back(*ix, *iy, *iz);}
    storeyloc::SearchParams sp = sp_;
    sp.yaw_range = 20.0 * M_PI / 180.0;
    sp.min_inlier = 0.0; sp.max_cost = 1e9; sp.ambiguity_ratio = 0.0;   // report the best fit and far_cost, the coordinator decides
    sp.far_dist = 0.5; sp.far_yaw = 15.0 * M_PI / 180.0;
    if (!storeyloc::scorePose(*dfp, raw, rq.pose, sp, &o.loc_cost, &o.loc_inlier)) {return o;}
    storeyloc::Seed sd;
    sd.pose = rq.pose;
    sd.pose.translation().z() = rq.base_z;
    const auto r = storeyloc::searchPose(*dfp, raw, {sd}, sp, rq.radius > 0 ? rq.radius : verify_radius_);
    // searchPose also reports the current pose's neighbourhood; the best candidate includes poses near the localizer's own
    o.best_cost = r.cost;
    o.best_inlier = r.inlier;
    o.best_pose = r.pose;
    o.far_cost = r.far_cost;
    o.ran = r.n_candidates > 0;
    return o;
  }

  void publishHint(int floor, const Eigen::Isometry3d & T)
  {
    geometry_msgs::msg::PoseStamped h;
    h.header.stamp = now();
    h.header.frame_id = "floor_" + std::to_string(floor);
    fill(h.pose, T);
    hint_pub_->publish(h);
  }

  static void fill(geometry_msgs::msg::Pose & p, const Eigen::Isometry3d & T)
  {
    p.position.x = T.translation().x();
    p.position.y = T.translation().y();
    p.position.z = T.translation().z();
    const Eigen::Quaterniond q(T.rotation());
    p.orientation.x = q.x(); p.orientation.y = q.y(); p.orientation.z = q.z(); p.orientation.w = q.w();
  }

  void flush()
  {
    for (const auto & a : coord_->takeActions()) {
      if (a.type == CoordAction::SelectFloor) {
        std_msgs::msg::Int32 m;
        m.data = a.floor;
        select_pub_->publish(m);
      } else if (a.type == CoordAction::InitialPose) {
        geometry_msgs::msg::PoseWithCovarianceStamped m;
        m.header.stamp = now();
        m.header.frame_id = "map";
        fill(m.pose.pose, a.pose);
        m.pose.covariance[0] = m.pose.covariance[7] = 0.25;
        m.pose.covariance[35] = 0.07;
        init_pub_->publish(m);
      }
      const char * ty = a.type == CoordAction::SelectFloor ? "select_floor" :
        (a.type == CoordAction::InitialPose ? "initialpose" : "event");
      std::ostringstream js;
      js << std::fixed << std::setprecision(3) << "{\"t\": " << now().seconds() << ", \"type\": \"" << ty
         << "\", \"floor\": " << a.floor << ", \"text\": \"" << a.text << "\"}";
      std_msgs::msg::String s;
      s.data = js.str();
      event_pub_->publish(s);
      RCLCPP_INFO(get_logger(), "[sim %.3f] %s: %s", now().seconds(), ty, a.text.c_str());
    }
  }

  storeyloc::SearchParams sp_;
  double wide_min_inlier_{0.9}, wide_max_cost_{0.05}, global_step_{0.75}, verify_radius_{2.5};
  std::mutex scan_mtx_;
  std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> recent_scans_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr align_sub_;
  std::map<int, std::shared_ptr<storeyloc::DistanceField>> df_;
  sensor_msgs::msg::PointCloud2::SharedPtr pending_map_;
  std::mutex mtx_;
  std::vector<std::thread> workers_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr last_scan_;
  double last_searched_stamp_{-1.0};
  std::string last_status_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_sub_;
  std::unique_ptr<storeyloc::FloorCoordinator> coord_;
  long n_in_{0}, n_fwd_{0};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr gated_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr select_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_, hint_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::Subscription<storeyloc_interfaces::msg::FloorBelief>::SharedPtr belief_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr info_sub_;
  rclcpp::TimerBase::SharedPtr timer_, hint_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CoordinatorNode>());
  rclcpp::shutdown();
  return 0;
}
