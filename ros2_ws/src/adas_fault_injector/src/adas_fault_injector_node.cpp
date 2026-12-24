#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>

#include "adas_interfaces/msg/cipv_target.hpp"

namespace adas_fault {

class AdasFaultInjectorNode : public rclcpp::Node {
 public:
  AdasFaultInjectorNode() : Node("adas_fault_injector_node") {
    valid_modes_ = {
        "none",
        "camera_drop",
        "camera_blackout",
        "radar_drop",
        "both_drop",
        "cipv_drop",
        "cipv_stale_stamp",
        "cipv_low_conf",
        "cipv_disagree",
    };

    fault_mode_ = this->declare_parameter<std::string>("fault_mode", "none");
    stale_stamp_offset_s_ = this->declare_parameter<double>("stale_stamp_offset_s", 2.0);
    injected_latency_ms_ = this->declare_parameter<int>("injected_latency_ms", 0);

    if (valid_modes_.count(fault_mode_) == 0) {
      RCLCPP_WARN(this->get_logger(), "Unknown initial fault_mode '%s'; defaulting to 'none'.",
                  fault_mode_.c_str());
      fault_mode_ = "none";
    }

    param_cb_handle_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& params) {
          rcl_interfaces::msg::SetParametersResult res;
          res.successful = true;
          for (const auto& p : params) {
            if (p.get_name() == "fault_mode") {
              const std::string next = p.as_string();
              if (valid_modes_.count(next) == 0) {
                res.successful = false;
                res.reason = "Unsupported fault_mode: " + next;
                return res;
              }
              fault_mode_ = next;
              RCLCPP_WARN(this->get_logger(), "Fault mode switched -> '%s'", fault_mode_.c_str());
            } else if (p.get_name() == "stale_stamp_offset_s") {
              stale_stamp_offset_s_ = std::max(0.1, p.as_double());
            } else if (p.get_name() == "injected_latency_ms") {
              injected_latency_ms_ = std::max(0, static_cast<int>(p.as_int()));
            }
          }
          return res;
        });

    cam_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
        "/adas/faulted/rgb_front/image", rclcpp::SensorDataQoS());
    radar_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/adas/faulted/radar_front/point_cloud", rclcpp::SensorDataQoS());
    cipv_pub_ = this->create_publisher<adas_interfaces::msg::CipvTarget>(
        "/adas/cipv_target", rclcpp::QoS(10).reliable());
    marker_pub_ = this->create_publisher<std_msgs::msg::String>(
        "/adas/injected_fault", rclcpp::QoS(10).reliable());

    cam_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/carla/hero/rgb_front/image", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Image::SharedPtr msg) {
          if (fault_mode_ == "camera_drop" || fault_mode_ == "both_drop") {
            return;
          }
          if (fault_mode_ == "camera_blackout") {
            auto out = *msg;
            std::fill(out.data.begin(), out.data.end(), 0);
            cam_pub_->publish(out);
            return;
          }
          cam_pub_->publish(*msg);
        });

    radar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/carla/hero/radar_front/point_cloud", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
          if (fault_mode_ == "radar_drop" || fault_mode_ == "both_drop") {
            return;
          }
          radar_pub_->publish(*msg);
        });

    cipv_sub_ = this->create_subscription<adas_interfaces::msg::CipvTarget>(
        "/adas/cipv_raw", rclcpp::QoS(10).reliable(),
        [this](const adas_interfaces::msg::CipvTarget::SharedPtr msg) {
          if (fault_mode_ == "cipv_drop") {
            return;
          }
          auto out = *msg;

          if (fault_mode_ == "cipv_stale_stamp") {
            const int64_t stamp_ns =
                static_cast<int64_t>(out.header.stamp.sec) * 1000000000LL +
                static_cast<int64_t>(out.header.stamp.nanosec);
            const int64_t offset_ns = static_cast<int64_t>(stale_stamp_offset_s_ * 1e9);
            const int64_t backdated = std::max<int64_t>(0, stamp_ns - offset_ns);
            out.header.stamp.sec = static_cast<int32_t>(backdated / 1000000000LL);
            out.header.stamp.nanosec = static_cast<uint32_t>(backdated % 1000000000LL);
          } else if (fault_mode_ == "cipv_low_conf") {
            out.detected = true;
            out.confidence = 0.20f;
            if (out.distance_m > 100.0f) {
              out.distance_m = 25.0f;
              out.rel_velocity_mps = -2.0f;
              out.ttc_s = 12.5f;
            }
          } else if (fault_mode_ == "cipv_disagree") {
            disagree_toggle_ = !disagree_toggle_;
            out.detected = true;
            out.distance_m = disagree_toggle_ ? 55.0f : 15.0f;
            out.rel_velocity_mps = 0.0f;
            out.ttc_s = 999.0f;
            out.confidence = 0.90f;
            out.source_mask = 3;
          }

          if (injected_latency_ms_ > 0) {
            const auto due = std::chrono::steady_clock::now() +
                             std::chrono::milliseconds(injected_latency_ms_);
            delay_queue_.emplace_back(due, out);
          } else {
            cipv_pub_->publish(out);
          }
        });

    drain_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(10), [this]() {
          const auto now = std::chrono::steady_clock::now();
          while (!delay_queue_.empty() && delay_queue_.front().first <= now) {
            cipv_pub_->publish(delay_queue_.front().second);
            delay_queue_.pop_front();
          }
        });

    marker_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100), [this]() {
          std_msgs::msg::String m;
          m.data = fault_mode_;
          marker_pub_->publish(m);
        });

    RCLCPP_INFO(this->get_logger(), "adas_fault_injector_node ready | fault_mode='%s'",
                fault_mode_.c_str());
  }

 private:
  std::unordered_set<std::string> valid_modes_;
  std::string fault_mode_{"none"};
  double stale_stamp_offset_s_{2.0};
  int injected_latency_ms_{0};
  bool disagree_toggle_{false};

  std::deque<std::pair<std::chrono::steady_clock::time_point, adas_interfaces::msg::CipvTarget>>
      delay_queue_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr cam_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr radar_sub_;
  rclcpp::Subscription<adas_interfaces::msg::CipvTarget>::SharedPtr cipv_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr cam_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr radar_pub_;
  rclcpp::Publisher<adas_interfaces::msg::CipvTarget>::SharedPtr cipv_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr drain_timer_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
};

}  // namespace adas_fault

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<adas_fault::AdasFaultInjectorNode>());
  rclcpp::shutdown();
  return 0;
}
