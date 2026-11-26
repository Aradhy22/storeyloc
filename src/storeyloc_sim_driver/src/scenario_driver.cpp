#include <chrono>
#include <cstdio>
#include <memory>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "storeyloc_sim_driver/scenario_io.hpp"

using std_msgs::msg::Float64;

class ScenarioDriver : public rclcpp::Node
{
public:
  ScenarioDriver() : Node("scenario_driver")
  {
    const auto scen = declare_parameter<std::string>("scenario_file", "");
    const auto bjson = declare_parameter<std::string>("building_json", "");
    p_.settle_seconds = declare_parameter("settle_seconds", p_.settle_seconds);
    p_.sensor_height = declare_parameter("sensor_height", p_.sensor_height);
    p_.max_yaw_rate = declare_parameter("max_yaw_rate", p_.max_yaw_rate);
    p_.step_bob_amplitude = declare_parameter("step_bob_amplitude", p_.step_bob_amplitude);
    p_.step_frequency = declare_parameter("step_frequency", p_.step_frequency);
    p_.cabin_max_speed = declare_parameter("cabin_max_speed", p_.cabin_max_speed);
    p_.fillet_radius = declare_parameter("fillet_radius", p_.fillet_radius);
    p_.settle_max_speed = declare_parameter("settle_max_speed", p_.settle_max_speed);
    p_.settle_max_yaw_rate = declare_parameter("settle_max_yaw_rate", p_.settle_max_yaw_rate);
    p_.settle_hold = declare_parameter("settle_hold", p_.settle_hold);
    engage_seconds_ = declare_parameter("engage_seconds", 1.0);
    rate_ = declare_parameter("setpoint_rate", 250.0);
    scenario_ = storeyloc::loadScenario(scen);
    building_ = storeyloc::loadBuilding(bjson);
    // validate the scenario now (fail fast); rebuilt from the real initial pose later
    {
      auto pv = p_;
      const auto tr = storeyloc::Trajectory::build(scenario_, building_, pv);
      RCLCPP_INFO(get_logger(), "Scenario parsed OK (duration %.1f s with default settle)",
        tr.duration());
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("/rig/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        if (have_odom_) {return;}
        const auto & q = m->pose.pose.orientation;
        init_x_ = m->pose.pose.position.x; init_y_ = m->pose.pose.position.y;
        init_z_ = m->pose.pose.position.z;
        init_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        have_odom_ = true;
      });

    px_ = create_publisher<Float64>("/rig/cmd/x", 10);
    py_ = create_publisher<Float64>("/rig/cmd/y", 10);
    pz_ = create_publisher<Float64>("/rig/cmd/z", 10);
    pyaw_ = create_publisher<Float64>("/rig/cmd/yaw", 10);
    pcab_ = create_publisher<Float64>("/elevator/cmd_pos", 10);
    pstate_ = create_publisher<std_msgs::msg::String>("/scenario/state", 10);
    pdone_ = create_publisher<std_msgs::msg::Bool>("/scenario/done", rclcpp::QoS(1).transient_local().reliable());

    timer_ = create_timer(std::chrono::duration<double>(1.0 / rate_), [this]() {tick();});
    state_div_ = static_cast<int>(std::max(1.0, std::round(rate_ / 50.0)));
  }

private:
  void tick()
  {
    const auto now = get_clock()->now();
    if (now.nanoseconds() == 0 && get_parameter("use_sim_time").as_bool()) {return;}  // no /clock yet
    auto pub = [](auto & pb, double v) {Float64 m; m.data = v; pb->publish(m);};
    if (!started_) {
      if (!have_odom_) {return;}  // wait for the first /rig/odom
      if (!engaged_) {
        engage_t0_ = now; engaged_ = true;
        RCLCPP_INFO(get_logger(), "First odom: x=%.3f y=%.3f z=%.3f yaw=%.3f; holding it for %.1f s",
          init_x_, init_y_, init_z_, init_yaw_, engage_seconds_);
      }
      // engage the joint controllers at the current pose before any motion
      pub(px_, init_x_ - building_.off_x); pub(py_, init_y_ - building_.off_y);
      pub(pz_, init_z_ - building_.off_z); pub(pyaw_, init_yaw_);
      pub(pcab_, 0.0);
      if ((now - engage_t0_).seconds() < engage_seconds_) {return;}
      p_.has_initial_pose = true;
      p_.init_x = init_x_; p_.init_y = init_y_; p_.init_z = init_z_; p_.init_yaw = init_yaw_;
      traj_ = storeyloc::Trajectory::build(scenario_, building_, p_);
      RCLCPP_INFO(get_logger(), "Trajectory duration %.1f s (incl. soft settle)", traj_.duration());
      t0_ = now; started_ = true;
    }
    const double t = (now - t0_).seconds();
    const auto s = traj_.sample(t);
    pub(px_, s.x - building_.off_x); pub(py_, s.y - building_.off_y); pub(pz_, s.z - building_.off_z);
    pub(pyaw_, s.yaw); pub(pcab_, s.cab);
    if (++count_ % state_div_ == 0) {
      char buf[256];
      std::snprintf(buf, sizeof buf,
        "{\"segment_index\": %d, \"type\": \"%s\", \"true_floor\": %d, \"in_transition\": %s}",
        s.seg_index, s.type.c_str(), s.true_floor, s.in_transition ? "true" : "false");
      std_msgs::msg::String m; m.data = buf; pstate_->publish(m);
    }
    if (s.done && !done_sent_) {
      std_msgs::msg::Bool b; b.data = true; pdone_->publish(b); done_sent_ = true;
      RCLCPP_INFO(get_logger(), "Scenario done");
    }
  }

  storeyloc::Params p_;
  storeyloc::Scenario scenario_;
  storeyloc::Building building_;
  double rate_ = 250.0, engage_seconds_ = 1.0;
  double init_x_ = 0, init_y_ = 0, init_z_ = 0, init_yaw_ = 0;
  bool have_odom_ = false, engaged_ = false;
  rclcpp::Time engage_t0_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  storeyloc::Trajectory traj_;
  rclcpp::Publisher<Float64>::SharedPtr px_, py_, pz_, pyaw_, pcab_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pstate_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pdone_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time t0_{0, 0, RCL_ROS_TIME};
  bool started_ = false, done_sent_ = false;
  int count_ = 0, state_div_ = 5;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ScenarioDriver>());
  } catch (const std::exception & e) {
    std::fprintf(stderr, "scenario_driver: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
