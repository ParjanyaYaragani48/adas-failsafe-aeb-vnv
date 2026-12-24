#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>

#include "adas_interfaces/msg/cipv_target.hpp"
#include "adas_interfaces/msg/safety_state.hpp"
#include "adas_safety_monitor/safety_monitor_engine.hpp"

namespace adas_safety {

namespace {
double computeMeanLuma(const sensor_msgs::msg::Image& msg) {
  if (msg.data.empty() || msg.width == 0 || msg.height == 0 || msg.step == 0) {
    return -1.0;
  }
  size_t channels = 0;
  bool is_rgb = false;
  if (msg.encoding == "bgra8" || msg.encoding == "bgr8") {
    channels = (msg.encoding == "bgra8") ? 4 : 3;
    is_rgb = false;
  } else if (msg.encoding == "rgba8" || msg.encoding == "rgb8") {
    channels = (msg.encoding == "rgba8") ? 4 : 3;
    is_rgb = true;
  } else {
    return -1.0;
  }

  const size_t stride_x = std::max<size_t>(1, msg.width / 80);
  const size_t stride_y = std::max<size_t>(1, msg.height / 60);
  double sum = 0.0;
  size_t count = 0;
  for (size_t y = 0; y < msg.height; y += stride_y) {
    const size_t row_off = y * msg.step;
    for (size_t x = 0; x < msg.width; x += stride_x) {
      const size_t idx = row_off + x * channels;
      if (idx + 2 >= msg.data.size()) break;
      const double b = static_cast<double>(is_rgb ? msg.data[idx + 2] : msg.data[idx]);
      const double g = static_cast<double>(msg.data[idx + 1]);
      const double r = static_cast<double>(is_rgb ? msg.data[idx] : msg.data[idx + 2]);
      sum += 0.114 * b + 0.587 * g + 0.299 * r;
      ++count;
    }
  }
  return (count > 0) ? (sum / static_cast<double>(count)) : -1.0;
}

const char* modeToStr(SafetyMode m) {
  switch (m) {
    case SafetyMode::NOMINAL: return "NOMINAL";
    case SafetyMode::DEGRADED: return "DEGRADED";
    case SafetyMode::AEB_ACTIVE: return "AEB_ACTIVE";
    case SafetyMode::MRM_STOP: return "MRM_STOP";
    case SafetyMode::FAULT_LATCHED: return "FAULT_LATCHED";
    default: return "UNKNOWN";
  }
}
}  // namespace

class AdasSafetyMonitorNode : public rclcpp::Node {
 public:
  AdasSafetyMonitorNode() : Node("adas_safety_monitor_node") {
    MonitorParams p;
    p.nominal_speed_mps = this->declare_parameter<double>("nominal_speed_mps", 10.0);
    p.degraded_speed_mps = this->declare_parameter<double>("degraded_speed_mps", 5.0);
    p.odom_timeout_s = this->declare_parameter<double>("odom_timeout_s", 0.5);
    p.cipv_timeout_s = this->declare_parameter<double>("cipv_timeout_s", 0.4);
    p.cipv_stamp_max_age_s = this->declare_parameter<double>("cipv_stamp_max_age_s", 0.5);
    p.camera_timeout_s = this->declare_parameter<double>("camera_timeout_s", 0.5);
    p.radar_timeout_s = this->declare_parameter<double>("radar_timeout_s", 0.5);
    p.camera_blackout_luma_thr = this->declare_parameter<double>("camera_blackout_luma_thr", 5.0);
    p.min_confidence = this->declare_parameter<double>("min_confidence", 0.30);
    p.aeb_full_ttc_s = this->declare_parameter<double>("aeb_full_ttc_s", 1.4);
    p.max_distance_jump_m = this->declare_parameter<double>("max_distance_jump_m", 20.0);
    p.mrm_latch_duration_s = this->declare_parameter<double>("mrm_latch_duration_s", 1.5);

    const double rate_hz = this->declare_parameter<double>("monitor_rate_hz", 20.0);
    const std::string camera_topic =
        this->declare_parameter<std::string>("camera_topic", "/carla/hero/rgb_front/image");
    const std::string radar_topic =
        this->declare_parameter<std::string>("radar_topic", "/carla/hero/radar_front/point_cloud");

    const std::string default_xml =
        ament_index_cpp::get_package_share_directory("adas_safety_monitor") +
        "/config/safety_tree.xml";
    const std::string bt_xml_path = this->declare_parameter<std::string>("bt_xml_path", default_xml);

    engine_ = std::make_unique<SafetyMonitorEngine>(p, bt_xml_path);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/carla/hero/odometry", rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry::SharedPtr) {
          state_.last_odom_rx_s = this->now().seconds();
        });

    cam_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        camera_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Image::SharedPtr msg) {
          state_.last_camera_rx_s = this->now().seconds();
          state_.camera_mean_luma = computeMeanLuma(*msg);
        });

    radar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        radar_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr) {
          state_.last_radar_rx_s = this->now().seconds();
        });

    cipv_sub_ = this->create_subscription<adas_interfaces::msg::CipvTarget>(
        "/adas/cipv_target", rclcpp::QoS(10).reliable(),
        [this](const adas_interfaces::msg::CipvTarget::SharedPtr msg) {
          state_.last_cipv_rx_s = this->now().seconds();
          state_.last_cipv_stamp_s = rclcpp::Time(msg->header.stamp, RCL_ROS_TIME).seconds();
          state_.cipv_detected = msg->detected;
          state_.cipv_distance_m = static_cast<double>(msg->distance_m);
          state_.cipv_ttc_s = static_cast<double>(msg->ttc_s);
          state_.cipv_confidence = static_cast<double>(msg->confidence);
          state_.cipv_source_mask = msg->source_mask;
        });

    safety_pub_ = this->create_publisher<adas_interfaces::msg::SafetyState>(
        "/adas/safety_state", rclcpp::QoS(10).reliable());

    reset_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/adas/reset_fault_latch",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          engine_->resetFaultLatch();
          res->success = true;
          res->message = "Fault latch cleared; arbiter will re-evaluate on next tick.";
          RCLCPP_WARN(this->get_logger(), "Operator cleared fault latch via /adas/reset_fault_latch");
        });

    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&AdasSafetyMonitorNode::tick, this));

    RCLCPP_INFO(this->get_logger(),
                "adas_safety_monitor_node ready | cam=%s | radar=%s | rate=%.1f Hz",
                camera_topic.c_str(), radar_topic.c_str(), rate_hz);
  }

 private:
  void tick() {
    const rclcpp::Time now = this->now();
    state_.now_s = now.seconds();
    const MonitorOutput out = engine_->step(state_);

    if (!has_published_ || out.mode != prev_mode_ || out.reason != prev_reason_) {
      RCLCPP_INFO(this->get_logger(),
                  "SafetyState transition: %s -> %s | limit=%.1f m/s | mask=0x%X | reason=%s",
                  has_published_ ? modeToStr(prev_mode_) : "INIT",
                  modeToStr(out.mode), out.speed_limit_mps, out.fault_mask, out.reason.c_str());
      has_published_ = true;
      prev_mode_ = out.mode;
      prev_reason_ = out.reason;
    }

    adas_interfaces::msg::SafetyState msg;
    msg.header.stamp = now;
    msg.header.frame_id = "hero";
    msg.mode = static_cast<uint8_t>(out.mode);
    msg.speed_limit_mps = static_cast<float>(out.speed_limit_mps);
    msg.active_fault_mask = out.fault_mask;
    msg.reason = out.reason;
    safety_pub_->publish(msg);
  }

  std::unique_ptr<SafetyMonitorEngine> engine_;
  MonitorInput state_;
  bool has_published_{false};
  SafetyMode prev_mode_{SafetyMode::MRM_STOP};
  std::string prev_reason_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr cam_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr radar_sub_;
  rclcpp::Subscription<adas_interfaces::msg::CipvTarget>::SharedPtr cipv_sub_;
  rclcpp::Publisher<adas_interfaces::msg::SafetyState>::SharedPtr safety_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace adas_safety

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<adas_safety::AdasSafetyMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
