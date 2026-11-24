#include <chrono>
#include <cstdio>
#include <memory>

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
    storeyloc::Params p;
    p.settle_seconds = declare_parameter("settle_seconds", p.settle_seconds);
    p.sensor_height = declare_parameter("sensor_height", p.sensor_height);
    p.max_yaw_rate = declare_parameter("max_yaw_rate", p.max_yaw_rate);
    p.step_bob_amplitude = declare_parameter("step_bob_amplitude", p.step_bob_amplitude);
    p.step_frequency = declare_parameter("step_frequency", p.step_frequency);
    p.cabin_max_speed = declare_parameter("cabin_max_speed", p.cabin_max_speed);
    p.fillet_radius = declare_parameter("fillet_radius", p.fillet_radius);
    const double rate = declare_parameter("setpoint_rate", 250.0);

    traj_ = storeyloc::Trajectory::build(
      storeyloc::loadScenario(scen), storeyloc::loadBuilding(bjson), p);
    RCLCPP_INFO(get_logger(), "Trajectory duration %.1f s (incl. %.1f s settle)",
      traj_.duration(), p.settle_seconds);

    px_ = create_publisher<Float64>("/rig/cmd/x", 10);
    py_ = create_publisher<Float64>("/rig/cmd/y", 10);
    pz_ = create_publisher<Float64>("/rig/cmd/z", 10);
    pyaw_ = create_publisher<Float64>("/rig/cmd/yaw", 10);
    pcab_ = create_publisher<Float64>("/elevator/cmd_pos", 10);
    pstate_ = create_publisher<std_msgs::msg::String>("/scenario/state", 10);
    pdone_ = create_publisher<std_msgs::msg::Bool>("/scenario/done", rclcpp::QoS(1).transient_local().reliable());

    timer_ = create_timer(std::chrono::duration<double>(1.0 / rate), [this]() {tick();});
    state_div_ = static_cast<int>(std::max(1.0, std::round(rate / 50.0)));
  }

private:
  void tick()
  {
    const auto now = get_clock()->now();
    if (now.nanoseconds() == 0 && get_parameter("use_sim_time").as_bool()) {return;}  // no /clock yet
    if (!started_) {t0_ = now; started_ = true;}
    const double t = (now - t0_).seconds();
    const auto s = traj_.sample(t);
    auto pub = [](auto & pb, double v) {Float64 m; m.data = v; pb->publish(m);};
    pub(px_, s.x); pub(py_, s.y); pub(pz_, s.z); pub(pyaw_, s.yaw); pub(pcab_, s.cab);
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
