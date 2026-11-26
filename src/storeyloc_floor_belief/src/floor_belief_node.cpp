#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <cstdio>
#include <deque>
#include <iomanip>
#include <memory>
#include <sstream>

#include <yaml-cpp/yaml.h>

#include "storeyloc_floor_belief/floor_belief.hpp"
#include "storeyloc_floor_belief/threshold_floor.hpp"
#include "storeyloc_interfaces/msg/floor_belief.hpp"

using storeyloc::FloorBeliefOutput;

class FloorBeliefNode : public rclcpp::Node
{
public:
  FloorBeliefNode()
  : Node("floor_belief")
  {
    mode_ = declare_parameter<std::string>("mode", "bayes");  // bayes | threshold
    const auto heights = declare_parameter<std::vector<double>>("floor_heights", {0.0, 3.5, 7.0});
    const int init_floor = declare_parameter<int>("initial_floor", 0);
    const double pa_per_m = declare_parameter<double>("pa_per_m", 12.0);
    const double ref_init = declare_parameter<double>("ref_init_s", 1.0);
    const double ref_start = declare_parameter<double>("ref_start_s", 0.0);
    // Cold start: initial_floor < 0 and the per-floor mapping-time reference pressure ("floors_file", written by
    // make_floor_pressure.py, or the floor_ref_pressure_pa parameter) -> the floor comes from the absolute pressure.
    std::vector<double> ref_pa = declare_parameter<std::vector<double>>("floor_ref_pressure_pa", std::vector<double>{});
    const auto floors_file = declare_parameter<std::string>("floors_file", "");
    if (ref_pa.empty() && !floors_file.empty()) {
      const YAML::Node y = YAML::LoadFile(floors_file);
      ref_pa.assign(heights.size(), 0.0);
      for (const auto & n : y["floors"]) {
        const size_t k = n["floor"].as<size_t>();
        if (k < ref_pa.size()) {ref_pa[k] = n["pressure_pa"].as<double>();}
      }
    }
    if (init_floor >= static_cast<int>(heights.size()) || (init_floor < 0 && ref_pa.size() != heights.size())) {
      throw std::runtime_error("initial_floor out of range of floor_heights (or < 0 without floor reference pressures)");
    }

    if (mode_ == "threshold") {
      storeyloc::ThresholdParams tp;
      if (init_floor < 0) {throw std::runtime_error("cold start (initial_floor < 0) needs mode bayes");}
      tp.floor_heights = heights;
      tp.initial_floor = init_floor;
      tp.pa_per_m = pa_per_m;
      tp.ref_init_s = ref_init;
      tp.ref_start_s = ref_start;
      tp.enter_band = declare_parameter<double>("threshold_enter_band", tp.enter_band);
      tp.window_s = declare_parameter<double>("threshold_window_s", tp.window_s);
      thr_ = std::make_unique<storeyloc::ThresholdFloor>(tp);
    } else if (mode_ == "bayes") {
      storeyloc::FloorBeliefParams p;
      p.floor_heights = heights;
      p.initial_floor = init_floor;
      p.floor_ref_pressure_pa = ref_pa;
      p.pa_per_m = pa_per_m;
      p.ref_init_s = ref_init;
      p.ref_start_s = ref_start;
      p.baro_sigma_pa = declare_parameter<double>("baro_sigma_pa", p.baro_sigma_pa);
      p.gravity = declare_parameter<double>("gravity", p.gravity);
      p.accel_sigma = declare_parameter<double>("accel_sigma", p.accel_sigma);
      p.accel_bias_walk = declare_parameter<double>("accel_bias_walk", p.accel_bias_walk);
      p.use_zones = declare_parameter<bool>("use_zones", true);
      const auto zf = declare_parameter<std::string>("zones_file", "");
      if (p.use_zones) {
        if (zf.empty()) {
          RCLCPP_WARN(get_logger(), "use_zones=true but zones_file is empty: floors can never change");
        } else {
          p.zones = storeyloc::loadZonesYaml(zf);
          RCLCPP_INFO(get_logger(), "Loaded %zu zones from %s", p.zones.size(), zf.c_str());
        }
      }
      p.zone_margin = declare_parameter<double>("zone_margin", p.zone_margin);
      p.zone_hold_s = declare_parameter<double>("zone_hold_s", p.zone_hold_s);
      p.position_timeout_s = declare_parameter<double>("position_timeout_s", p.position_timeout_s);
      p.leave_rate_zone = declare_parameter<double>("leave_rate_zone", p.leave_rate_zone);
      p.leave_rate_outside = declare_parameter<double>("leave_rate_outside", p.leave_rate_outside);
      p.emission_sigma = declare_parameter<double>("emission_sigma", p.emission_sigma);
      p.outlier_weight = declare_parameter<double>("outlier_weight", p.outlier_weight);
      p.evidence_scale = declare_parameter<double>("evidence_scale", p.evidence_scale);
      p.anchor_enabled = declare_parameter<bool>("anchor_enabled", p.anchor_enabled);
      p.anchor_tau_s = declare_parameter<double>("anchor_tau_s", p.anchor_tau_s);
      p.anchor_max_err = declare_parameter<double>("anchor_max_err", p.anchor_max_err);
      p.moving_speed_hi = declare_parameter<double>("moving_speed_hi", p.moving_speed_hi);
      p.moving_speed_lo = declare_parameter<double>("moving_speed_lo", p.moving_speed_lo);
      p.transition_far_band = declare_parameter<double>("transition_far_band", p.transition_far_band);
      p.enter_min_rise_m = declare_parameter<double>("enter_min_rise_m", p.enter_min_rise_m);
      p.enter_window_s = declare_parameter<double>("enter_window_s", p.enter_window_s);
      p.enter_dip_s = declare_parameter<double>("enter_dip_s", p.enter_dip_s);
      p.fast_speed = declare_parameter<double>("fast_speed", p.fast_speed);
      p.fast_rise_m = declare_parameter<double>("fast_rise_m", p.fast_rise_m);
      p.fast_confirm_s = declare_parameter<double>("fast_confirm_s", p.fast_confirm_s);
      p.arrive_speed = declare_parameter<double>("arrive_speed", p.arrive_speed);
      p.arrive_band = declare_parameter<double>("arrive_band", p.arrive_band);
      p.enter_confirm_s = declare_parameter<double>("enter_confirm_s", p.enter_confirm_s);
      p.refractory_s = declare_parameter<double>("refractory_s", p.refractory_s);
      p.refractory_rise_m = declare_parameter<double>("refractory_rise_m", p.refractory_rise_m);
      p.anchor_free_outside_zones = declare_parameter<bool>("anchor_free_outside_zones", p.anchor_free_outside_zones);
      p.zev_enabled = declare_parameter<bool>("zev_enabled", p.zev_enabled);
      p.zev_enter_m = declare_parameter<double>("zev_enter_m", p.zev_enter_m);
      p.zev_confirm_s = declare_parameter<double>("zev_confirm_s", p.zev_confirm_s);
      p.zev_hold_s = declare_parameter<double>("zev_hold_s", p.zev_hold_s);
      p.zev_min_rise_m = declare_parameter<double>("zev_min_rise_m", p.zev_min_rise_m);
      p.walk_speed = declare_parameter<double>("walk_speed", p.walk_speed);
      p.stop_max_v = declare_parameter<double>("stop_max_v", p.stop_max_v);
      p.elevator_commit_frac = declare_parameter<double>("elevator_commit_frac", p.elevator_commit_frac);
      p.far_latch_s = declare_parameter<double>("far_latch_s", p.far_latch_s);
      fb_ = std::make_unique<storeyloc::FloorBelief>(p);
    } else {
      throw std::runtime_error("mode must be 'bayes' or 'threshold'");
    }

    belief_pub_ = create_publisher<storeyloc_interfaces::msg::FloorBelief>("/floor/belief", 10);
    id_pub_ = create_publisher<std_msgs::msg::Int32>(
      "/floor/id", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    event_pub_ = create_publisher<std_msgs::msg::String>("/floor/event", 10);

    baro_sub_ = create_subscription<sensor_msgs::msg::FluidPressure>(
      "/air_pressure", rclcpp::SensorDataQoS().keep_last(200),
      [this](sensor_msgs::msg::FluidPressure::ConstSharedPtr m) {onBaro(*m);});
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu", rclcpp::SensorDataQoS().keep_last(500),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {onImu(*m);});
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/pcl_pose", 10,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {
        if (fb_ && !use_hint_) {fb_->onPosition(stamp(m->header.stamp), m->pose.pose.position.x, m->pose.pose.position.y, -1, m->pose.pose.position.z);}
      });

    // Optional position hint with an explicit floor frame ("floor_<k>" in header.frame_id), e.g. the
    // multi-floor coordinator's pose: it keeps arriving (held) while scans are gated during an elevator ride.
    const auto hint_topic = declare_parameter<std::string>("pose_hint_topic", "");
    use_hint_ = !hint_topic.empty();
    if (!hint_topic.empty()) {
      hint_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        hint_topic, 10,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
          int k = -1;
          if (std::sscanf(m->header.frame_id.c_str(), "floor_%d", &k) != 1) {k = -1;}
          if (fb_) {fb_->onPosition(stamp(m->header.stamp), m->pose.position.x, m->pose.position.y, k, m->pose.position.z);}
        });
    }

    last_floor_ = init_floor;
    if (init_floor >= 0) {
      std_msgs::msg::Int32 id;
      id.data = init_floor;
      id_pub_->publish(id);
    }
    RCLCPP_INFO(get_logger(), "floor_belief mode=%s, %zu floors, initial_floor=%d",
      mode_.c_str(), heights.size(), init_floor);
  }

  ~FloorBeliefNode() override
  {
    RCLCPP_INFO(get_logger(), "received imu=%ld (max gap %.3f s) baro=%ld (max gap %.3f s)",
      n_imu_, max_imu_gap_, n_baro_, max_baro_gap_);
  }

private:
  static double stamp(const builtin_interfaces::msg::Time & t) {return t.sec + t.nanosec * 1e-9;}

  void onImu(const sensor_msgs::msg::Imu & m)
  {
    ++n_imu_;
    {
      const double ts = stamp(m.header.stamp);
      if (last_imu_t_ > 0.0) {max_imu_gap_ = std::max(max_imu_gap_, ts - last_imu_t_);}
      last_imu_t_ = ts;
    }
    if (!fb_) {return;}
    const bool valid = m.orientation_covariance[0] >= 0.0;  // -1 => no orientation
    fb_->onImu(stamp(m.header.stamp), m.linear_acceleration.x, m.linear_acceleration.y,
      m.linear_acceleration.z, m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w, valid);
    flushBaro();
  }

  // Pressure samples are processed in time order with the IMU: a sample is held until an IMU
  // sample with stamp >= its own has arrived (the two topics are separate DDS streams and can
  // be delivered out of order), unless the IMU is silent for imu_wait_s (then baro-only).
  void flushBaro()
  {
    while (!pending_.empty() &&
      (!fb_ || stamp(pending_.front().header.stamp) <= last_imu_t_ ||
      stamp(pending_.front().header.stamp) - last_imu_t_ > imu_wait_s_))
    {
      processBaro(pending_.front());
      pending_.pop_front();
    }
  }

  void onBaro(const sensor_msgs::msg::FluidPressure & m)
  {
    pending_.push_back(m);
    flushBaro();
  }

  void processBaro(const sensor_msgs::msg::FluidPressure & m)
  {
    const double t = stamp(m.header.stamp);
    ++n_baro_;
    if (last_baro_t_ > 0.0) {max_baro_gap_ = std::max(max_baro_gap_, t - last_baro_t_);}
    last_baro_t_ = t;
    const FloorBeliefOutput * o;
    std::vector<storeyloc::FloorEvent> ev;
    if (fb_) {
      o = &fb_->onPressure(t, m.fluid_pressure);
      ev = fb_->takeEvents();
    } else {
      o = &thr_->onPressure(t, m.fluid_pressure);
      ev = thr_->takeEvents();
    }
    if (fb_ && !cold_logged_ && fb_->floorKnown() && last_floor_ < 0) {
      cold_logged_ = true;
      RCLCPP_INFO(get_logger(), "cold start: initial floor %d from absolute pressure (margin %.1f Pa) at t=%.3f", o->floor,
        fb_->coldStartMarginPa(), t);
    }
    storeyloc_interfaces::msg::FloorBelief msg;
    msg.header = m.header;
    msg.floor = o->floor;
    msg.probabilities = o->probabilities;
    msg.confidence = o->confidence;
    msg.entropy = o->entropy;
    msg.baro_height = o->height;
    msg.vertical_velocity = o->vertical_velocity;
    msg.in_transition_zone = o->in_zone;
    msg.state = o->state;
    msg.transition_kind = o->kind;
    belief_pub_->publish(msg);

    for (const auto & e : ev) {
      std::ostringstream js;
      js << std::fixed << std::setprecision(3) << "{\"time\": " << e.t << ", \"from\": " << e.from
         << ", \"to\": " << e.to << ", \"kind\": \"" << e.kind << "\"}";
      std_msgs::msg::String s;
      s.data = js.str();
      event_pub_->publish(s);
      RCLCPP_INFO(get_logger(), "floor change: %s", s.data.c_str());
    }
    if (o->floor != last_floor_) {
      last_floor_ = o->floor;
      std_msgs::msg::Int32 id;
      id.data = o->floor;
      id_pub_->publish(id);
    }
  }

  std::deque<sensor_msgs::msg::FluidPressure> pending_;
  double imu_wait_s_{0.5};
  std::string mode_;
  std::unique_ptr<storeyloc::FloorBelief> fb_;
  std::unique_ptr<storeyloc::ThresholdFloor> thr_;
  int last_floor_{0};
  bool use_hint_{false};
  bool cold_logged_{false};
  long n_imu_{0}, n_baro_{0};
  double last_imu_t_{-1.0}, last_baro_t_{-1.0}, max_imu_gap_{0.0}, max_baro_gap_{0.0};
  rclcpp::Publisher<storeyloc_interfaces::msg::FloorBelief>::SharedPtr belief_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr id_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::Subscription<sensor_msgs::msg::FluidPressure>::SharedPtr baro_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr hint_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FloorBeliefNode>());
  rclcpp::shutdown();
  return 0;
}
