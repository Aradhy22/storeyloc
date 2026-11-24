// Converts /rig/odom into a dynamic TF, a path, a height signal and a floor label marker.
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/msg/marker.hpp"

class OdomToTf : public rclcpp::Node
{
public:
  OdomToTf() : Node("odom_to_tf")
  {
    parent_ = declare_parameter<std::string>("parent_frame", "world");
    child_ = declare_parameter<std::string>("child_frame", "base_link");
    min_spacing_ = declare_parameter<double>("path_min_spacing", 0.05);
    max_len_ = declare_parameter<int>("path_max_length", 20000);
    label_height_ = declare_parameter<double>("label_height", 1.5);

    br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/rig/path", 10);
    height_pub_ = create_publisher<std_msgs::msg::Float32>("/rig/height", 10);
    label_pub_ = create_publisher<visualization_msgs::msg::Marker>("/rig/label", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/rig/odom", rclcpp::QoS(50), std::bind(&OdomToTf::on_odom, this, std::placeholders::_1));
    state_sub_ = create_subscription<std_msgs::msg::String>(
      "/scenario/state", 10, std::bind(&OdomToTf::on_state, this, std::placeholders::_1));
    path_.header.frame_id = parent_;
  }

private:
  // Minimal JSON helpers (flat object, keys known).
  static bool find_value(const std::string & s, const std::string & key, std::string & out)
  {
    auto k = s.find("\"" + key + "\"");
    if (k == std::string::npos) return false;
    auto c = s.find(':', k);
    if (c == std::string::npos) return false;
    ++c;
    while (c < s.size() && (s[c] == ' ' || s[c] == '\t')) ++c;
    if (c >= s.size()) return false;
    if (s[c] == '"') {
      auto e = s.find('"', c + 1);
      if (e == std::string::npos) return false;
      out = s.substr(c + 1, e - c - 1);
    } else {
      auto e = s.find_first_of(",}", c);
      out = s.substr(c, e == std::string::npos ? std::string::npos : e - c);
      while (!out.empty() && out.back() == ' ') out.pop_back();
    }
    return true;
  }

  void on_state(const std_msgs::msg::String::SharedPtr msg)
  {
    std::string v;
    if (find_value(msg->data, "true_floor", v)) {
      try { floor_ = static_cast<int>(std::lround(std::stod(v))); } catch (...) {}
    }
    in_transition_ = find_value(msg->data, "in_transition", v) && (v == "true" || v == "True" || v == "1");
    type_.clear();
    if (in_transition_) find_value(msg->data, "type", type_);
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = msg->header.stamp;
    t.header.frame_id = parent_;
    t.child_frame_id = child_;
    t.transform.translation.x = msg->pose.pose.position.x;
    t.transform.translation.y = msg->pose.pose.position.y;
    t.transform.translation.z = msg->pose.pose.position.z;
    t.transform.rotation = msg->pose.pose.orientation;
    br_->sendTransform(t);

    const auto & p = msg->pose.pose.position;
    std_msgs::msg::Float32 h;
    h.data = static_cast<float>(p.z);
    height_pub_->publish(h);

    bool add = path_.poses.empty();
    if (!add) {
      const auto & q = path_.poses.back().pose.position;
      add = std::hypot(std::hypot(p.x - q.x, p.y - q.y), p.z - q.z) >= min_spacing_;
    }
    if (add) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.stamp = msg->header.stamp;
      ps.header.frame_id = parent_;
      ps.pose = msg->pose.pose;
      path_.poses.push_back(ps);
      if (static_cast<int>(path_.poses.size()) > max_len_) {
        path_.poses.erase(path_.poses.begin(),
          path_.poses.begin() + (path_.poses.size() - static_cast<size_t>(max_len_)));
      }
      path_.header.stamp = msg->header.stamp;
      path_pub_->publish(path_);
    }

    visualization_msgs::msg::Marker m;
    m.header.stamp = msg->header.stamp;
    m.header.frame_id = parent_;
    m.ns = "rig_label";
    m.id = 0;
    m.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = p.x;
    m.pose.position.y = p.y;
    m.pose.position.z = p.z + label_height_;
    m.pose.orientation.w = 1.0;
    m.scale.z = 0.8;
    m.color.r = m.color.g = m.color.b = m.color.a = 1.0;
    std::string text = "floor " + std::to_string(floor_);
    if (in_transition_) {
      if (type_ == "stairs") text += " \xE2\x80\x94 stairs";
      else if (type_ == "elevator") text += " \xE2\x80\x94 elevator";
      else text += " \xE2\x80\x94 " + (type_.empty() ? std::string("transition") : type_);
    }
    m.text = text;
    label_pub_->publish(m);
  }

  std::string parent_, child_, type_;
  double min_spacing_, label_height_;
  int max_len_;
  int floor_{0};
  bool in_transition_{false};
  nav_msgs::msg::Path path_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> br_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr height_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr label_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomToTf>());
  rclcpp::shutdown();
  return 0;
}
