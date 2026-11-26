// vio_node: IMU + RGB-D visual odometry through the ESKF (storeyloc_vio::VioPipeline).
// Subscribes /imu, /rgbd/image, /rgbd/depth_image (approx-sync), /rgbd/camera_info, /tf_static.
// Publishes nav_msgs/Odometry /vio/odom (frame odom, child base_link), optional TF odom->base_link, diagnostics.
// All times are message stamps (works with use_sim_time and bag replay).
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>

#include "storeyloc_vio/vio_pipeline.hpp"
#include "storeyloc_vo/camera_extrinsics.hpp"
#include "vio_ros_utils.hpp"

using namespace storeyloc_vio;  // NOLINT
using std::placeholders::_1;
using std::placeholders::_2;

class VioNode : public rclcpp::Node
{
public:
  VioNode()
  : Node("vio_node")
  {
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    camera_frame_ = declare_parameter<std::string>("camera_frame", "camera_link");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "imu_link");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    exit_on_init_failure_ = declare_parameter<bool>("exit_on_init_failure", true);
    const std::string optical = declare_parameter<std::string>("optical_mode", "auto");
    const double sync_slop = declare_parameter<double>("sync_slop_s", 0.02);
    const std::string imu_topic = declare_parameter<std::string>("imu_topic", "/imu");
    const std::string rgb_topic = declare_parameter<std::string>("rgb_topic", "/rgbd/image");
    const std::string depth_topic = declare_parameter<std::string>("depth_topic", "/rgbd/depth_image");
    const std::string info_topic = declare_parameter<std::string>("camera_info_topic", "/rgbd/camera_info");
    const std::string odom_topic = declare_parameter<std::string>("odom_topic", "/vio/odom");
    optical_mode_ = storeyloc_vo::parseOpticalMode(optical);

    VioConfig cfg;
    const std::string profile = declare_parameter<std::string>("profile", "default");
    if (!cfg.applyProfile(profile)) {throw std::runtime_error("unknown profile '" + profile + "' (default|sim_rig)");}
    for (const auto & kv : cfg.asMap()) {
      const bool is_flag = kv.first == "use_degraded" || kv.first == "freeze_biases" ||
        kv.first == "use_reset_jacobian" || kv.first == "renormalize_gravity";
      double v = kv.second;
      if (is_flag) {v = declare_parameter<bool>(kv.first, kv.second != 0.0) ? 1.0 : 0.0;}
      else {v = declare_parameter<double>(kv.first, kv.second);}
      cfg.set(kv.first, v);
    }
    pipe_ = std::make_unique<VioPipeline>(cfg);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic, 10);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/vio/diagnostics", 10);
    if (publish_tf_) {tf_pub_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);}

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS().keep_last(1000),
        std::bind(&VioNode::onImu, this, _1));
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(info_topic, rclcpp::SensorDataQoS(),
        std::bind(&VioNode::onInfo, this, _1));
    tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>("/tf_static", rclcpp::QoS(100).transient_local().reliable(),
        std::bind(&VioNode::onTfStatic, this, _1));
    const auto qos = rclcpp::SensorDataQoS().keep_last(10).get_rmw_qos_profile();
    rgb_sub_.subscribe(this, rgb_topic, qos);
    depth_sub_.subscribe(this, depth_topic, qos);
    sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), rgb_sub_, depth_sub_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(sync_slop));
    sync_->registerCallback(std::bind(&VioNode::onImages, this, _1, _2));
    diag_timer_ = create_wall_timer(std::chrono::seconds(1), std::bind(&VioNode::publishDiagnostics, this));
    RCLCPP_INFO(get_logger(), "vio_node up: imu=%s rgb=%s depth=%s -> %s (publish_tf=%d, optical_mode=%s)",
      imu_topic.c_str(), rgb_topic.c_str(), depth_topic.c_str(), odom_topic.c_str(), publish_tf_, optical.c_str());
  }

  bool failed() const {return failed_;}

private:
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image>;

  void onTfStatic(const tf2_msgs::msg::TFMessage::SharedPtr msg)
  {
    for (const auto & x : msg->transforms) {
      if (x.header.frame_id != base_frame_) {continue;}
      if (x.child_frame_id == camera_frame_) {T_base_camlink_ = toIso(x.transform); have_cam_tf_ = true;}
      if (x.child_frame_id == imu_frame_) {T_base_imu_ = toIso(x.transform); have_imu_tf_ = true;}
    }
    if (have_cam_tf_ && have_imu_tf_ && !extrinsics_set_) {
      const auto ce = storeyloc_vo::resolveCameraExtrinsic(T_base_camlink_, optical_mode_);
      Extrinsics ex;
      ex.T_base_imu = T_base_imu_;
      ex.T_base_cam = ce.T_base_optical;
      pipe_->setExtrinsics(ex);
      extrinsics_set_ = true;
      RCLCPP_INFO(get_logger(), "tf_static: %s->%s t=(%.3f %.3f %.3f), %s->%s t=(%.3f %.3f %.3f); %s",
        base_frame_.c_str(), imu_frame_.c_str(), T_base_imu_.translation().x(), T_base_imu_.translation().y(),
        T_base_imu_.translation().z(), base_frame_.c_str(), camera_frame_.c_str(), T_base_camlink_.translation().x(),
        T_base_camlink_.translation().y(), T_base_camlink_.translation().z(), ce.reason.c_str());
    }
  }

  void onInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    if (vo_) {return;}
    storeyloc_vo::Intrinsics K;
    K.fx = msg->k[0]; K.fy = msg->k[4]; K.cx = msg->k[2]; K.cy = msg->k[5];
    vo_ = std::make_unique<VoAdapter>(K);
    RCLCPP_INFO(get_logger(), "camera intrinsics fx=%.2f fy=%.2f cx=%.1f cy=%.1f", K.fx, K.fy, K.cx, K.cy);
  }

  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    if (!extrinsics_set_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for /tf_static (%s->%s, %s->%s)",
        base_frame_.c_str(), imu_frame_.c_str(), base_frame_.c_str(), camera_frame_.c_str());
      return;
    }
    ImuSample s;
    s.timestamp_s = stampSec(msg->header.stamp);
    s.gyro = Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
    s.accel = Eigen::Vector3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
    pipe_->addImu(s);
    handle();
  }

  void onImages(const sensor_msgs::msg::Image::ConstSharedPtr & rgb, const sensor_msgs::msg::Image::ConstSharedPtr & depth)
  {
    if (!vo_ || !extrinsics_set_) {return;}
    try {
      const auto t0 = std::chrono::steady_clock::now();
      const VoMeasurement m = vo_->process(toGray(*rgb), toDepthMeters(*depth), stampSec(rgb->header.stamp));
      vo_ms_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      pipe_->addVo(m);
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "VO failed: %s", e.what());
      return;
    }
    handle();
  }

  void handle()
  {
    if (pipe_->state() == PipelineState::kInitFailed && !failed_) {
      failed_ = true;
      RCLCPP_FATAL(get_logger(), "%s", pipe_->failureReason().c_str());
      publishDiagnostics();
      if (exit_on_init_failure_) {rclcpp::shutdown();}
      return;
    }
    if (pipe_->running() && !init_logged_) {
      init_logged_ = true;
      RCLCPP_INFO(get_logger(), "%s", pipe_->initSummary().c_str());
    }
    for (const VioOutput & o : pipe_->takeOutputs()) {publish(o);}
  }

  static rclcpp::Time toTime(double t) {return rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)), RCL_ROS_TIME);}

  void publish(const VioOutput & o)
  {
    nav_msgs::msg::Odometry od;
    od.header.stamp = toTime(o.stamp);
    od.header.frame_id = odom_frame_;
    od.child_frame_id = base_frame_;
    const Eigen::Vector3d p = o.T_odom_base.translation();
    const Eigen::Quaterniond q(o.T_odom_base.linear());
    od.pose.pose.position.x = p.x(); od.pose.pose.position.y = p.y(); od.pose.pose.position.z = p.z();
    od.pose.pose.orientation.x = q.x(); od.pose.pose.orientation.y = q.y();
    od.pose.pose.orientation.z = q.z(); od.pose.pose.orientation.w = q.w();
    for (int r = 0; r < 6; ++r) {
      for (int c = 0; c < 6; ++c) {od.pose.covariance[static_cast<size_t>(r * 6 + c)] = o.cov_pose(r, c);}
    }
    od.twist.twist.linear.x = o.v_base.x(); od.twist.twist.linear.y = o.v_base.y(); od.twist.twist.linear.z = o.v_base.z();
    od.twist.twist.angular.x = o.omega_base.x(); od.twist.twist.angular.y = o.omega_base.y();
    od.twist.twist.angular.z = o.omega_base.z();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {od.twist.covariance[static_cast<size_t>(r * 6 + c)] = o.cov_v_base(r, c);}
      od.twist.covariance[static_cast<size_t>((r + 3) * 6 + r + 3)] = 1e-4;   // gyro noise level, not estimated
    }
    odom_pub_->publish(od);
    if (tf_pub_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = od.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = p.x(); tf.transform.translation.y = p.y(); tf.transform.translation.z = p.z();
      tf.transform.rotation = od.pose.pose.orientation;
      tf_pub_->sendTransform(tf);
    }
    last_ = o;
    have_last_ = true;
    ++n_out_;
  }

  void publishDiagnostics()
  {
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "vio_node";
    st.hardware_id = "storeyloc_vio";
    auto kv = [&st](const std::string & k, const std::string & v) {
        diagnostic_msgs::msg::KeyValue x;
        x.key = k; x.value = v;
        st.values.push_back(x);
      };
    auto num = [](double v) {char b[64]; std::snprintf(b, sizeof b, "%.6g", v); return std::string(b);};
    std::string state;
    switch (pipe_->state()) {
      case PipelineState::kWaitingForInit: state = "WAITING_FOR_STILL_IMU_WINDOW"; break;
      case PipelineState::kRunning: state = "RUNNING"; break;
      case PipelineState::kInitFailed: state = "INIT_FAILED"; break;
    }
    kv("state", state);
    kv("outputs", std::to_string(n_out_));
    kv("filter_updates_accepted", std::to_string(pipe_->filter().acceptedUpdates()));
    kv("filter_updates_rejected", std::to_string(pipe_->filter().rejectedUpdates()));
    kv("imu_gaps", std::to_string(pipe_->filter().imuGaps()));
    kv("vo_ms", num(vo_ms_));
    st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    st.message = state;
    if (pipe_->state() == PipelineState::kInitFailed) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      st.message = pipe_->failureReason();
    } else if (have_last_) {
      kv("vo_status", toString(last_.vo_quality));
      kv("bridging_s", num(last_.bridging_s));
      kv("last_mahalanobis2", num(last_.mahalanobis2));
      kv("bias_gyro", num(last_.bias_gyro.x()) + " " + num(last_.bias_gyro.y()) + " " + num(last_.bias_gyro.z()));
      kv("bias_accel", num(last_.bias_accel.x()) + " " + num(last_.bias_accel.y()) + " " + num(last_.bias_accel.z()));
      kv("sigma_xyz", num(std::sqrt(last_.cov_pose(0, 0))) + " " + num(std::sqrt(last_.cov_pose(1, 1))) + " " +
        num(std::sqrt(last_.cov_pose(2, 2))));
      if (last_.vo_quality != VoQuality::kOk || last_.bridging_s > 0.5) {
        st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        st.message = std::string("RUNNING, VO ") + toString(last_.vo_quality) + ", IMU bridging " + num(last_.bridging_s) + " s";
      }
    }
    arr.status.push_back(st);
    diag_pub_->publish(arr);
  }

  std::string base_frame_, odom_frame_, camera_frame_, imu_frame_;
  bool publish_tf_{true}, exit_on_init_failure_{true};
  storeyloc_vo::OpticalMode optical_mode_{storeyloc_vo::OpticalMode::kAuto};
  std::unique_ptr<VioPipeline> pipe_;
  std::unique_ptr<VoAdapter> vo_;
  Eigen::Isometry3d T_base_imu_ = Eigen::Isometry3d::Identity(), T_base_camlink_ = Eigen::Isometry3d::Identity();
  bool have_imu_tf_{false}, have_cam_tf_{false}, extrinsics_set_{false}, init_logged_{false}, failed_{false};
  VioOutput last_;
  bool have_last_{false};
  std::size_t n_out_{0};
  double vo_ms_{0.0};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  message_filters::Subscriber<sensor_msgs::msg::Image> rgb_sub_, depth_sub_;
  std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<VioNode>();
  rclcpp::spin(node);
  const bool failed = node->failed();
  rclcpp::shutdown();
  return failed ? 2 : 0;
}
