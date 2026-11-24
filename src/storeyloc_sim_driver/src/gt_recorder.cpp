#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <vector>

#include <nlohmann/json.hpp>
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

class GtRecorder : public rclcpp::Node
{
public:
  GtRecorder() : Node("gt_recorder")
  {
    out_dir_ = declare_parameter<std::string>("out_dir", "/tmp/storeyloc_out");
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("/rig/odom", 50,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        std::lock_guard<std::mutex> l(mu_);
        const auto & p = m->pose.pose;
        odom_.push_back({rclcpp::Time(m->header.stamp).seconds(), p.position.x, p.position.y,
          p.position.z, p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w});
      });
    state_sub_ = create_subscription<std_msgs::msg::String>("/scenario/state", 50,
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        try {
          const auto j = nlohmann::json::parse(m->data);
          std::lock_guard<std::mutex> l(mu_);
          floors_.push_back({now().seconds(), j.at("true_floor").get<int>(),
            j.at("in_transition").get<bool>(), j.at("type").get<std::string>()});
        } catch (const std::exception & e) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "bad state msg: %s", e.what());
        }
      });
    done_sub_ = create_subscription<std_msgs::msg::Bool>("/scenario/done",
      rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {if (m->data) {write();}});
  }
  void write()
  {
    std::lock_guard<std::mutex> l(mu_);
    std::filesystem::create_directories(out_dir_);
    {
      std::ofstream f(out_dir_ + "/groundtruth.tum");
      f.setf(std::ios::fixed); f.precision(6);
      for (const auto & o : odom_) {
        f << o.t << ' ' << o.x << ' ' << o.y << ' ' << o.z << ' ' << o.qx << ' ' << o.qy << ' '
          << o.qz << ' ' << o.qw << '\n';
      }
    }
    {
      std::ofstream f(out_dir_ + "/floors.csv");
      f.setf(std::ios::fixed); f.precision(6);
      f << "t,true_floor,in_transition,segment_type\n";
      for (const auto & s : floors_) {
        f << s.t << ',' << s.floor << ',' << (s.trans ? 1 : 0) << ',' << s.type << '\n';
      }
    }
    RCLCPP_INFO(get_logger(), "Wrote %zu odom / %zu state rows to %s", odom_.size(),
      floors_.size(), out_dir_.c_str());
  }

private:
  struct Odom {double t, x, y, z, qx, qy, qz, qw;};
  struct St {double t; int floor; bool trans; std::string type;};
  std::string out_dir_;
  std::mutex mu_;
  std::vector<Odom> odom_;
  std::vector<St> floors_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr done_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GtRecorder>();
  rclcpp::spin(node);
  node->write();
  rclcpp::shutdown();
  return 0;
}
