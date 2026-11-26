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
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <yaml-cpp/yaml.h>

#include <atomic>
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
#include "storeyloc_reloc/relocalizer.hpp"

using storeyloc::CoordAction;

class CoordinatorNode : public rclcpp::Node
{
public:
  CoordinatorNode()
  : Node("floor_coordinator")
  {
    const auto map_dir = declare_parameter<std::string>("map_dir", "");
    auto p = storeyloc::loadCoordinatorParamsFromMap(map_dir);
    p.initial_floor = declare_parameter<int>("initial_floor", 0);   // < 0: cold start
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
    p.lost_trust_last_pose = declare_parameter<bool>("lost_trust_last_pose", true);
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
    // Camera relocalization (accelerator for cold start / lost localizer; every candidate is verified by the LiDAR in runSearch)
    use_camera_ = declare_parameter<bool>("use_camera_reloc", false);
    const auto visual_db = declare_parameter<std::string>("visual_db", "");
    camera_rate_hz_ = declare_parameter<double>("camera_rate_hz", 4.0);
    camera_max_age_s_ = declare_parameter<double>("camera_max_age_s", 0.6);
    if (use_camera_) {
      std::string err;
      storeyloc_reloc::RelocParams rp;
      const auto t0 = std::chrono::steady_clock::now();
      reloc_ = storeyloc_reloc::VisualRelocalizer::load(visual_db, rp, &err);
      if (!reloc_) {throw std::runtime_error("cannot load visual DB '" + visual_db + "': " + err);}
      RCLCPP_INFO(get_logger(), "visual DB loaded from %s in %.1f s", visual_db.c_str(),
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    }
    p.search_fn = [this](const storeyloc::SearchRequest & rq) {return runSearch(rq);};
    // Hypothesis tracking (T7b): proposals from camera / grid / local search, propagated by a NON-ground-truth odometry
    // (reloc_odom_topic, default the VIO output; never /rig/odom) and re-scored on every scan.
    p.hypothesis_tracking = declare_parameter<bool>("reloc_hypotheses", true);
    p.scan_fn = [this](const storeyloc::HypRequest & rq) {return runHypScan(rq);};
    p.regrid_period_s = declare_parameter<double>("hyp_regrid_period_s", p.regrid_period_s);
    p.hyp.min_travel_m = declare_parameter<double>("hyp_min_travel_m", p.hyp.min_travel_m);
    p.hyp.min_rotation = declare_parameter<double>("hyp_min_rotation_deg", 30.0) * M_PI / 180.0;
    p.hyp.static_s = declare_parameter<double>("hyp_static_s", p.hyp.static_s);
    p.hyp.static_scans = declare_parameter<int>("hyp_static_scans", p.hyp.static_scans);
    p.hyp.camera_confirms = declare_parameter<int>("hyp_camera_confirms", p.hyp.camera_confirms);
    p.hyp.accept_cum_ratio = declare_parameter<double>("hyp_accept_cum_ratio", p.hyp.accept_cum_ratio);
    p.hyp.flat_abs = declare_parameter<double>("hyp_flat_abs", p.hyp.flat_abs);
    p.hyp.prune_ratio = declare_parameter<double>("hyp_prune_ratio", p.hyp.prune_ratio);
    p.hyp.accept_max_cost = wide_max_cost_;       // the same strict ceilings as every search stage
    p.hyp.accept_min_inlier = wide_min_inlier_;
    // Fix 2: marginal-acceptance hold (hypothesis_set.hpp). Off here (= the baseline behaviour); localize_multifloor.launch.py turns it on
    // for the Phase 4 modes and run_multifloor.sh PHASE3=1 turns it off explicitly.
    p.hyp.marginal_enabled = declare_parameter<bool>("marginal_accept_enabled", p.hyp.marginal_enabled);
    p.hyp.marginal_cost_above = declare_parameter<double>("marginal_cost_above", p.hyp.marginal_cost_above);
    p.hyp.marginal_inlier_at_most = declare_parameter<double>("marginal_inlier_at_most", p.hyp.marginal_inlier_at_most);
    p.hyp.marginal_hold_s = declare_parameter<double>("marginal_hold_s", p.hyp.marginal_hold_s);
    p.hyp.marginal_hold_mean_cost = declare_parameter<double>("marginal_hold_mean_cost", p.hyp.marginal_hold_mean_cost);
    p.hyp.marginal_hold_min_inlier = declare_parameter<double>("marginal_hold_min_inlier", p.hyp.marginal_hold_min_inlier);
    p.hyp.marginal_hold_scan_cost = declare_parameter<double>("marginal_hold_scan_cost", p.hyp.marginal_hold_scan_cost);
    // Fix 1: sustained poor tracking quality near the mapped places => localizer lost (floor_coordinator.hpp)
    p.quality_gate_enabled = declare_parameter<bool>("quality_gate_enabled", p.quality_gate_enabled);
    p.quality_window_scans = declare_parameter<int>("quality_window_scans", p.quality_window_scans);
    p.quality_inlier_min = declare_parameter<double>("quality_inlier_min", p.quality_inlier_min);
    p.quality_cost_max = declare_parameter<double>("quality_cost_max", p.quality_cost_max);
    p.quality_kf_radius = declare_parameter<double>("quality_kf_radius", p.quality_kf_radius);
    p.quality_persist_s = declare_parameter<double>("quality_persist_s", p.quality_persist_s);
    p.quality_grace_s = declare_parameter<double>("quality_grace_s", p.quality_grace_s);
    p.quality_gap_s = declare_parameter<double>("quality_gap_s", p.quality_gap_s);
    // Fix 3: camera cross-check keyframe gate (only effective together with quality_gate_enabled)
    p.crosscheck_kf_gate_enabled = declare_parameter<bool>("crosscheck_kf_gate_enabled", p.crosscheck_kf_gate_enabled);
    p.crosscheck_kf_radius = declare_parameter<double>("crosscheck_kf_radius", p.crosscheck_kf_radius);
    if (p.crosscheck_kf_gate_enabled && !p.quality_gate_enabled) {
      RCLCPP_WARN(get_logger(), "crosscheck_kf_gate_enabled is ignored: the camera cross-check keyframe gate is valid only together with quality_gate_enabled");
    }
    RCLCPP_INFO(get_logger(), "safety rules: quality_gate=%d (median of %d scans: inlier < %.2f or cost > %.3f within %.2f m of a keyframe for %.1f s, grace %.1f s), "
      "marginal_accept=%d (cost > %.3f and inlier <= %.3f: hold %.1f s), crosscheck_kf_gate=%d (tracked pose > %.2f m from a keyframe)",
      static_cast<int>(p.quality_gate_enabled), p.quality_window_scans, p.quality_inlier_min, p.quality_cost_max, p.quality_kf_radius,
      p.quality_persist_s, p.quality_grace_s, static_cast<int>(p.hyp.marginal_enabled), p.hyp.marginal_cost_above, p.hyp.marginal_inlier_at_most,
      p.hyp.marginal_hold_s, static_cast<int>(p.crosscheck_kf_gate_enabled && p.quality_gate_enabled), p.crosscheck_kf_radius);
    grid_candidates_ = declare_parameter<int>("hyp_grid_candidates", 20);
    p.camera_crosscheck = declare_parameter<bool>("camera_crosscheck", false);
    p.crosscheck_count = declare_parameter<int>("crosscheck_count", p.crosscheck_count);
    p.crosscheck_timeout_s = declare_parameter<double>("crosscheck_timeout_s", p.crosscheck_timeout_s);
    p.check_fn = [this](const storeyloc::CheckRequest & rq) {return runCheck(rq);};
    camera_check_rate_hz_ = declare_parameter<double>("camera_check_rate_hz", 1.0);
    const auto odom_topic = declare_parameter<std::string>("reloc_odom_topic", "/vio/odom");
    allow_force_pose_ = declare_parameter<bool>("allow_force_pose", false);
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
    if (use_camera_) {
      // camera callbacks run in their own callback group (multi-threaded executor): image queries keep their rate while the
      // main group is busy with a 250-330 ms whole-floor search
      cam_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      rclcpp::SubscriptionOptions co;
      co.callback_group = cam_group_;
      depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "/rgbd/depth_image", rclcpp::SensorDataQoS().keep_last(8),
        [this](sensor_msgs::msg::Image::ConstSharedPtr m) {
          recent_depth_.push_back(m);
          while (recent_depth_.size() > 6) {recent_depth_.pop_front();}
        }, co);
      rgb_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "/rgbd/image", rclcpp::SensorDataQoS().keep_last(4),
        [this](sensor_msgs::msg::Image::ConstSharedPtr m) {onRgb(m);}, co);
      check_timer_ = create_timer(std::chrono::milliseconds(100), [this]() {
        std::vector<CheckItem> items;
        {
          std::lock_guard<std::mutex> lk(cam_mtx_);
          items.swap(check_queue_);
        }
        for (const auto & it : items) {coord_->onCameraCheck(now().seconds(), it.stamp, it.floor, it.pose);}
        if (!items.empty()) {flush();}
      });
    }
    if (!odom_topic.empty()) {
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::SensorDataQoS().keep_last(200),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const auto & q = m->pose.pose.orientation;
          const auto & t = m->pose.pose.position;
          Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
          T.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
          T.translation() = Eigen::Vector3d(t.x, t.y, t.z);
          if (n_odom_ == 0) {
            RCLCPP_INFO(get_logger(), "odometry: first message on the reloc odometry topic, stamp %.2f", stamp(m->header.stamp));
          }
          ++n_odom_;
          odom_buf_.emplace_back(stamp(m->header.stamp), T);
          while (odom_buf_.size() > 600) {odom_buf_.pop_front();}
        });
    }
    if (allow_force_pose_) {
      force_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/coordinator/force_pose", 10,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {
          int k = -1;
          if (std::sscanf(m->header.frame_id.c_str(), "floor_%d", &k) != 1) {return;}
          const auto & q = m->pose.pose.orientation;
          const auto & t = m->pose.pose.position;
          Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
          T.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
          T.translation() = Eigen::Vector3d(t.x, t.y, t.z);
          coord_->forcePose(now().seconds(), k, T);
          flush();
        });
    }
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
    RCLCPP_INFO(get_logger(), "floor_coordinator ready: initial_floor=%d%s camera_reloc=%d", p.initial_floor,
      p.initial_floor < 0 ? " (cold start)" : "", static_cast<int>(use_camera_));
  }

  ~CoordinatorNode() override
  {
    for (auto & w : workers_) {if (w.joinable()) {w.join();}}
    RCLCPP_INFO(get_logger(), "scans in=%ld forwarded=%ld (gated %ld)", n_in_, n_fwd_, n_in_ - n_fwd_);
    RCLCPP_INFO(get_logger(), "odometry: %ld message(s) received; hypothesis-tracking scans %ld, of which with odometry %ld",
      n_odom_, n_hyp_scans_, n_hyp_scans_odom_);
    if (use_camera_) {
      RCLCPP_INFO(get_logger(), "camera: queries=%ld (while searching %ld) results=%ld legacy lidar-accepted=%ld lidar-rejected=%ld",
        cam_queries_.load(), cam_queries_searching_.load(), cam_results_.load(), cam_accepted_, cam_rejected_);
    }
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

  // --- camera relocalization -------------------------------------------------------------------------------------------
  static bool toMat(const sensor_msgs::msg::Image & m, const char * enc, int type, size_t px_bytes, cv::Mat * out)
  {
    if (m.encoding != enc || m.data.size() < static_cast<size_t>(m.step) * m.height) {return false;}
    cv::Mat v(static_cast<int>(m.height), static_cast<int>(m.width), type, const_cast<uint8_t *>(m.data.data()), m.step);
    (void)px_bytes;
    *out = v.clone();
    return true;
  }

  void cameraEvent(const std::string & text, int floor)
  {
    std_msgs::msg::String s;
    std::ostringstream js;
    js << std::fixed << std::setprecision(3) << "{\"t\": " << now().seconds() << ", \"type\": \"camera\", \"floor\": "
       << floor << ", \"text\": \"" << text << "\"}";
    s.data = js.str();
    event_pub_->publish(s);
  }

  void onRgb(sensor_msgs::msg::Image::ConstSharedPtr m)
  {
    // Runs in the camera callback group: only atomics and the cam_mtx_-protected queues are shared with the main group.
    const int mode = cam_mode_.load();   // 0 off, 1 searching (cold / lost / cross-check), 2 tracking cross-check
    if (!reloc_ || mode == 0) {return;}
    const double tnow = now().seconds();
    const double period = 1.0 / std::max(0.1, mode == 1 ? camera_rate_hz_ : camera_check_rate_hz_);
    if (tnow - last_cam_query_ < period) {return;}
    sensor_msgs::msg::Image::ConstSharedPtr depth;
    for (auto it = recent_depth_.rbegin(); it != recent_depth_.rend(); ++it) {
      if (std::abs(stamp((*it)->header.stamp) - stamp(m->header.stamp)) < 0.02) {depth = *it; break;}
    }
    if (!depth) {return;}
    cv::Mat rgb, dep;
    if (!toMat(*m, "rgb8", CV_8UC3, 3, &rgb) || !toMat(*depth, "32FC1", CV_32FC1, 4, &dep)) {return;}
    last_cam_query_ = tnow;
    const int floor = cam_floor_.load();
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = reloc_->query(rgb, dep, floor);
    const double ms = 1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    ++cam_queries_;
    if (mode == 1) {++cam_queries_searching_;}
    char b[260];
    // a valid result, or one only flagged ambiguous by the place recognition (enough inliers): both are proposals; the hypothesis
    // tracker decides (the LiDAR scores them, look-alikes stay alive as competitors)
    const bool amb_ok = !r.valid && r.ambiguous && r.inliers >= reloc_->params().min_inliers && r.floor_id == floor;
    if ((r.valid || amb_ok) && r.floor_id == floor) {
      ++cam_results_;
      std::lock_guard<std::mutex> lk(cam_mtx_);
      if (mode == 2) {
        if (r.valid && !r.ambiguous) {check_queue_.push_back({stamp(m->header.stamp), floor, r.T_floor_base});}
      } else {
        CamCand c;
        c.valid = true; c.ambiguous = !r.valid; c.consumed = false; c.stamp = stamp(m->header.stamp); c.recv = tnow; c.floor = floor;
        c.pose = r.T_floor_base; c.inliers = r.inliers; c.conf = r.confidence;
        cam_queue_.push_back(c);
        while (cam_queue_.size() > 8) {cam_queue_.pop_front();}
        if (!c.ambiguous) {cam_ = c;}   // latest unambiguous candidate for the legacy single-shot path
      }
      std::snprintf(b, sizeof b, "%s inliers %d conf %.2f pose (%.2f, %.2f, yaw %.2f) %.0f ms (mode %d)", r.valid ? "candidate" : "ambiguous candidate",
        r.inliers, r.confidence, r.T_floor_base.translation().x(), r.T_floor_base.translation().y(),
        std::atan2(r.T_floor_base.linear()(1, 0), r.T_floor_base.linear()(0, 0)), ms, mode);
    } else {
      std::snprintf(b, sizeof b, "no result (%s) %.0f ms (mode %d)", r.reason.c_str(), ms, mode);
    }
    cameraEvent(b, floor);
  }

  /// odom->base pose at `t` (linear/slerp interpolation); false when no odometry brackets t within 0.25 s.
  bool odomAt(double t, Eigen::Isometry3d * T) const
  {
    if (odom_buf_.size() < 2) {return false;}
    if (t < odom_buf_.front().first - 0.25 || t > odom_buf_.back().first + 0.25) {return false;}
    size_t i = 0;
    while (i + 1 < odom_buf_.size() && odom_buf_[i + 1].first < t) {++i;}
    const auto & a = odom_buf_[i];
    const auto & b = odom_buf_[std::min(i + 1, odom_buf_.size() - 1)];
    const double dt = b.first - a.first;
    const double u = dt > 1e-9 ? std::min(1.0, std::max(0.0, (t - a.first) / dt)) : 0.0;
    Eigen::Isometry3d o = Eigen::Isometry3d::Identity();
    o.translation() = (1 - u) * a.second.translation() + u * b.second.translation();
    o.linear() = Eigen::Quaterniond(a.second.rotation()).slerp(u, Eigen::Quaterniond(b.second.rotation())).toRotationMatrix();
    *T = o;
    return true;
  }

  static storeyloc::HypScore toHyp(const storeyloc::Refined & r)
  {
    storeyloc::HypScore h;
    h.ok = r.ok; h.pose = r.pose; h.cost = r.cost; h.inlier = r.inlier; h.flat_delta = r.flat_delta;
    return h;
  }

  storeyloc::ScanContext runHypScan(const storeyloc::HypRequest & rq)
  {
    storeyloc::ScanContext ctx;
    std::shared_ptr<storeyloc::DistanceField> dfp;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      auto it = df_.find(rq.floor);
      if (it != df_.end()) {dfp = it->second;}
    }
    if (!dfp || !last_scan_ || stamp(last_scan_->header.stamp) <= last_hyp_stamp_) {return ctx;}
    const auto scan = last_scan_;
    last_hyp_stamp_ = stamp(scan->header.stamp);
    const auto t0 = std::chrono::steady_clock::now();
    storeyloc::SearchParams sp = sp_;
    auto ps = std::make_shared<storeyloc::ScanScorer>(*dfp, cloudPoints(*scan), sp);
    if (!ps->valid()) {return ctx;}
    ctx.ran = true;
    ctx.stamp = last_hyp_stamp_;
    ctx.have_odom = odomAt(ctx.stamp, &ctx.odom);
    ++n_hyp_scans_;
    n_hyp_scans_odom_ += ctx.have_odom ? 1 : 0;
    ctx.refine = [ps, dfp](const Eigen::Isometry3d & pose, double radius, double yaw) {return toHyp(ps->refine(pose, radius, yaw));};
    auto add = [&](const storeyloc::Refined & r, unsigned src, double vote = -1.0, bool amb = false) {
      if (!r.ok) {return;}
      storeyloc::HypProposal p;
      p.pose = r.pose; p.source = src; p.cost = r.cost; p.inlier = r.inlier; p.flat_delta = r.flat_delta; p.vote_stamp = vote;
      p.ambiguous = amb;
      ctx.proposals.push_back(p);
    };
    int n_grid = 0, n_local = 0, n_cam = 0;
    if (rq.run_grid) {
      for (const auto & r : ps->gridCandidates(rq.base_z, global_step_, sp.yaw_step, grid_candidates_)) {add(r, storeyloc::kSrcGrid); ++n_grid;}
    }
    if (!rq.local_seeds.empty()) {
      for (const auto & r : ps->localCandidates(rq.local_seeds, rq.local_radius, rq.local_yaw, 10)) {add(r, storeyloc::kSrcLocal); ++n_local;}
    }
    for (const auto & ds : rq.direct_seeds) {
      add(ps->refine(ds.second, 0.6, 15.0 * M_PI / 180.0), ds.first, (ds.first & storeyloc::kSrcCamera) ? rq.camera_vote_stamp : -1.0);
    }
    // camera candidates collected since the last scan (all of them, ambiguous ones too), moved to this scan by the odometry
    std::vector<CamCand> cams;
    {
      std::lock_guard<std::mutex> lk(cam_mtx_);
      for (auto & c : cam_queue_) {
        if (!c.consumed && c.floor == rq.floor && now().seconds() - c.recv < 2.0) {cams.push_back(c);}
        c.consumed = true;
      }
    }
    for (const auto & c : cams) {
      Eigen::Isometry3d P = c.pose;
      Eigen::Isometry3d o1, o2;
      if (odomAt(c.stamp, &o1) && odomAt(ctx.stamp, &o2)) {P = P * o1.inverse() * o2;}
      P.translation().z() = rq.base_z;
      add(ps->refine(P, 0.5, 10.0 * M_PI / 180.0), storeyloc::kSrcCamera, c.stamp, c.ambiguous);
      ++n_cam;
    }
    char b[200];
    std::snprintf(b, sizeof b, "proposals: grid %d local %d camera %d, %.0f ms", n_grid, n_local, n_cam,
      1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    ctx.info = b;
    return ctx;
  }

  storeyloc::CheckOutcome runCheck(const storeyloc::CheckRequest & rq)
  {
    storeyloc::CheckOutcome o;
    std::shared_ptr<storeyloc::DistanceField> dfp;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      auto it = df_.find(rq.floor);
      if (it != df_.end()) {dfp = it->second;}
    }
    sensor_msgs::msg::PointCloud2::ConstSharedPtr scan;
    {
      std::lock_guard<std::mutex> lk(scan_mtx_);
      double best = 0.15;
      for (const auto & sc : recent_scans_) {
        const double d = std::abs(stamp(sc->header.stamp) - rq.stamp);
        if (d < best) {best = d; scan = sc;}
      }
    }
    if (!dfp || !scan) {return o;}
    storeyloc::ScanScorer ps(*dfp, cloudPoints(*scan), sp_);
    if (!ps.valid()) {return o;}
    const auto c = ps.refine(rq.camera_pose, 0.5, 10.0 * M_PI / 180.0);
    const auto t = ps.refine(rq.tracked_pose, 0.3, 5.0 * M_PI / 180.0);
    if (!c.ok || !t.ok) {return o;}
    o.ran = true;
    o.cam_cost = c.cost; o.cam_inlier = c.inlier; o.trk_cost = t.cost; o.trk_inlier = t.inlier;
    return o;
  }

  static std::vector<Eigen::Vector3d> cloudPoints(const sensor_msgs::msg::PointCloud2 & m)
  {
    std::vector<Eigen::Vector3d> raw;
    raw.reserve(m.width * m.height);
    sensor_msgs::PointCloud2ConstIterator<float> ix(m, "x"), iy(m, "y"), iz(m, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {raw.emplace_back(*ix, *iy, *iz);}
    return raw;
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
    std::string cam_note;
    CamCand cam_local;
    {
      std::lock_guard<std::mutex> lk(cam_mtx_);
      cam_local = cam_;
      if (cam_.valid && !cam_.consumed) {cam_.consumed = true;}
    }
    if (use_camera_ && cam_local.valid && !cam_local.consumed && cam_local.floor == floor && now().seconds() - cam_local.recv < camera_max_age_s_) {
      // LiDAR verification of the camera candidate on the scan nearest in time to the image
      sensor_msgs::msg::PointCloud2::ConstSharedPtr scan;
      {
        std::lock_guard<std::mutex> lk(scan_mtx_);
        double best = 0.2;
        for (const auto & sc : recent_scans_) {
          const double d = std::abs(stamp(sc->header.stamp) - cam_local.stamp);
          if (d < best) {best = d; scan = sc;}
        }
      }
      if (scan) {
        o.stamp = stamp(scan->header.stamp);
        last_searched_stamp_ = std::max(last_searched_stamp_, o.stamp);   // the grid path needs a strictly newer scan
        const auto raw = cloudPoints(*scan);
        const auto t0 = std::chrono::steady_clock::now();
        storeyloc::SearchParams sp = sp_;
        sp.min_inlier = std::max(sp.min_inlier, wide_min_inlier_);   // the strict acceptance ceilings of every stage
        sp.max_cost = std::min(sp.max_cost, wide_max_cost_);
        sp.refine_n = 8;
        const double z = rq.seeds.empty() ? cam_local.pose.translation().z() : rq.seeds.front().pose.translation().z();
        Eigen::Isometry3d cp = cam_local.pose;
        cp.translation().z() = z;
        std::vector<storeyloc::SearchResult> cres;
        const std::vector<Eigen::Isometry3d> cands{cp};
        const auto g = storeyloc::searchPoseGlobal(*dfp, raw, z, sp, global_step_, sp.yaw_step, &cands, &cres);
        const double ms = 1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        o.ran = true;
        char b[300];
        if (!cres.empty() && cres[0].ok) {
          const auto & r = cres[0];
          o.ok = true; o.pose = r.pose; o.path = "camera";
          std::snprintf(b, sizeof b, "camera candidate (inliers %d) verified by LiDAR; cost %.3f inlier %.2f far_cost %.3f pose (%.3f, %.3f, yaw %.3f) %.0f ms",
            cam_local.inliers, r.cost, r.inlier, r.far_cost, r.pose.translation().x(), r.pose.translation().y(),
            std::atan2(r.pose.linear()(1, 0), r.pose.linear()(0, 0)), ms);
          o.info = b;
          ++cam_accepted_;
          return o;
        }
        if (!cres.empty()) {
          std::snprintf(b, sizeof b, "camera candidate (inliers %d) rejected by LiDAR: %s cost %.3f inlier %.2f far_cost %.3f; ",
            cam_local.inliers, cres[0].why.c_str(), cres[0].cost, cres[0].inlier, cres[0].far_cost);
          cam_note = b;
          ++cam_rejected_;
          cameraEvent(cam_note, floor);
        }
        if (!rq.global) {o = storeyloc::SearchOutcome();}   // legacy ladder, local stage: the normal local search below runs; no empty attempt
        if (rq.global) {   // the grid result of the same call is the LiDAR-only path
          o.ok = g.ok; o.pose = g.pose; o.path = "grid";
          std::snprintf(b, sizeof b, "%s; cost %.3f inlier %.2f far_cost %.3f cand %zu pose (%.3f, %.3f, yaw %.3f) %.0f ms",
            g.why.c_str(), g.cost, g.inlier, g.far_cost, g.n_candidates, g.pose.translation().x(), g.pose.translation().y(),
            std::atan2(g.pose.linear()(1, 0), g.pose.linear()(0, 0)), ms);
          o.info = cam_note + b;
          return o;
        }
      }
    }
    if (!last_scan_ || stamp(last_scan_->header.stamp) <= last_searched_stamp_) {return o;}   // wait for a new scan
    last_searched_stamp_ = stamp(last_scan_->header.stamp);
    o.stamp = last_searched_stamp_;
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
    o.path = rq.global ? "grid" : "local";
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
    // camera query mode for the camera thread: 1 = a relocalization search wants candidates, 2 = tracking cross-check
    if (use_camera_) {
      if (coord_->wantsCamera()) {cam_floor_ = coord_->searchFloor(); cam_mode_ = 1;}
      else if (coord_->wantsCameraCheck(now().seconds())) {cam_floor_ = coord_->floor(); cam_mode_ = 2;}
      else {cam_mode_ = 0;}
    }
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

  struct CamCand
  {
    bool valid{false}, consumed{false}, ambiguous{false};
    double stamp{0.0}, recv{0.0};
    int floor{0}, inliers{0};
    double conf{0.0};
    Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  };
  bool use_camera_{false};
  double camera_rate_hz_{4.0}, camera_max_age_s_{0.6}, last_cam_query_{-1e9};
  std::atomic<long> cam_queries_{0}, cam_results_{0};
  long cam_accepted_{0}, cam_rejected_{0};
  CamCand cam_;
  std::deque<CamCand> cam_queue_;
  struct CheckItem {double stamp; int floor; Eigen::Isometry3d pose;};
  std::vector<CheckItem> check_queue_;
  std::mutex cam_mtx_;
  std::atomic<int> cam_mode_{0}, cam_floor_{0};
  std::atomic<long> cam_queries_searching_{0};
  double camera_check_rate_hz_{1.0};
  int grid_candidates_{20};
  bool allow_force_pose_{false};
  double last_hyp_stamp_{-1.0};
  long n_odom_{0}, n_hyp_scans_{0}, n_hyp_scans_odom_{0};
  std::deque<std::pair<double, Eigen::Isometry3d>> odom_buf_;
  rclcpp::CallbackGroup::SharedPtr cam_group_;
  rclcpp::TimerBase::SharedPtr check_timer_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr force_sub_;
  std::unique_ptr<storeyloc_reloc::VisualRelocalizer> reloc_;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> recent_depth_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub_, depth_sub_;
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
  auto node = std::make_shared<CoordinatorNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);   // main group + camera group (+ spare)
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
