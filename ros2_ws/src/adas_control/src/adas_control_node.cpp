#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cmath>
#include <memory>

#include "adas_control/longitudinal_controller.hpp"
#include "adas_interfaces/msg/cipv_target.hpp"
#include "adas_interfaces/msg/control_diagnostics.hpp"
#include "adas_interfaces/msg/safety_state.hpp"

namespace adas_control {

class AdasControlNode : public rclcpp::Node {
 public:
  AdasControlNode() : Node("adas_control_node") {
    ControllerParams p;
    p.cruise_speed_mps = this->declare_parameter<double>("cruise_speed_mps", 10.0);
    p.degraded_speed_mps = this->declare_parameter<double>("degraded_speed_mps", 5.0);
    p.max_accel_mps2 = this->declare_parameter<double>("max_accel_mps2", 2.5);
    p.max_comfort_decel_mps2 = this->declare_parameter<double>("max_comfort_decel_mps2", 3.0);
    p.max_jerk_mps3 = this->declare_parameter<double>("max_jerk_mps3", 2.5);
    p.aeb_partial_ttc_s = this->declare_parameter<double>("aeb_partial_ttc_s", 2.2);
    p.aeb_full_ttc_s = this->declare_parameter<double>("aeb_full_ttc_s", 1.4);
    p.aeb_full_decel_mps2 = this->declare_parameter<double>("aeb_full_decel_mps2", 9.0);
    p.mrm_decel_mps2 = this->declare_parameter<double>("mrm_decel_mps2", 3.5);

    control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", 20.0);
    odom_timeout_s_ = this->declare_parameter<double>("odom_timeout_s", 0.5);
    cipv_timeout_s_ = this->declare_parameter<double>("cipv_timeout_s", 0.5);

    controller_ = std::make_unique<LongitudinalController>(p);

    // Subscribe to CARLA native odometry with SensorDataQoS (BEST_EFFORT matches all publishers)
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/carla/hero/odometry", rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          ego_speed_mps_ = std::max(0.0, static_cast<double>(msg->twist.twist.linear.x));
          last_odom_time_ = this->now();
          has_odom_ = true;
        });

    safety_sub_ = this->create_subscription<adas_interfaces::msg::SafetyState>(
        "/adas/safety_state", rclcpp::QoS(10).reliable(),
        [this](const adas_interfaces::msg::SafetyState::SharedPtr msg) {
          safety_mode_ = static_cast<SafetyMode>(msg->mode);
          mode_speed_limit_mps_ =
              (msg->speed_limit_mps > 0.0f) ? static_cast<double>(msg->speed_limit_mps) : 100.0;
        });

    cipv_sub_ = this->create_subscription<adas_interfaces::msg::CipvTarget>(
        "/adas/cipv_target", rclcpp::QoS(10).reliable(),
        [this](const adas_interfaces::msg::CipvTarget::SharedPtr msg) {
          latest_cipv_ = *msg;
          last_cipv_time_ = this->now();
          has_cipv_ = true;
        });

    // RELIABLE publisher matches both RELIABLE and BEST_EFFORT subscribers in CARLA
    ackermann_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
        "/carla/hero/ackermann_control_cmd", rclcpp::QoS(10).reliable());

    diag_pub_ = this->create_publisher<adas_interfaces::msg::ControlDiagnostics>(
        "/adas/control_diagnostics", rclcpp::QoS(10).reliable());

    const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
    timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&AdasControlNode::controlLoop, this));

    RCLCPP_INFO(this->get_logger(),
                "adas_control_node ready | cruise=%.1f m/s | rate=%.1f Hz",
                p.cruise_speed_mps, control_rate_hz_);
  }

 private:
  void controlLoop() {
    const auto wall_start = std::chrono::steady_clock::now();
    const rclcpp::Time now = this->now();

    if (!has_odom_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                           "Waiting for /carla/hero/odometry...");
      return;
    }

    double dt = 1.0 / control_rate_hz_;
    if (last_step_time_.nanoseconds() > 0) {
      const double sim_dt = (now - last_step_time_).seconds();
      if (sim_dt > 1e-4 && sim_dt < 1.0) {
        dt = sim_dt;
      }
    }
    last_step_time_ = now;

    ControllerInput in;
    in.ego_speed_mps = ego_speed_mps_;
    in.safety_mode = safety_mode_;
    in.mode_speed_limit_mps = mode_speed_limit_mps_;

    // Local fail-safe if odometry stream stalls
    const double odom_age = (now - last_odom_time_).seconds();
    if (odom_age > odom_timeout_s_) {
      in.safety_mode = SafetyMode::MRM_STOP;
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                            "Odometry stale (%.2fs) -> forcing MRM_STOP", odom_age);
    }

    // Attach fresh CIPV perception target if available
    if (has_cipv_ && (now - last_cipv_time_).seconds() <= cipv_timeout_s_) {
      in.cipv_detected = latest_cipv_.detected;
      in.cipv_distance_m = latest_cipv_.distance_m;
      in.cipv_rel_velocity_mps = latest_cipv_.rel_velocity_mps;
      in.cipv_ttc_s = latest_cipv_.ttc_s;
    }

    const ControllerOutput out = controller_->step(in, dt);

    // Publish CARLA native Ackermann command
    ackermann_msgs::msg::AckermannDriveStamped cmd;
    cmd.header.stamp = now;
    cmd.header.frame_id = "hero";
    cmd.drive.steering_angle = 0.0f;
    cmd.drive.steering_angle_velocity = 0.0f;
    cmd.drive.speed = static_cast<float>(std::max(0.0, out.target_speed_mps));

    // CARLA AckermannController interprets acceleration as a magnitude limit
    // (0.0 = unbounded for immediate full emergency braking).
    if (out.active_controller == "AEB_FULL") {
      cmd.drive.acceleration = 0.0f;
      cmd.drive.jerk = 0.0f;
    } else {
      cmd.drive.acceleration =
          static_cast<float>(std::max(0.2, std::abs(out.jerk_limited_accel_mps2)));
      cmd.drive.jerk = static_cast<float>(controller_->params().max_jerk_mps3);
    }
    ackermann_pub_->publish(cmd);

    // Publish structured diagnostics for Foxglove & V&V MCAP reports
    const auto wall_end = std::chrono::steady_clock::now();
    const double latency_ms =
        std::chrono::duration<double, std::milli>(wall_end - wall_start).count();

    adas_interfaces::msg::ControlDiagnostics diag;
    diag.header.stamp = now;
    diag.active_mode = static_cast<uint8_t>(in.safety_mode);
    diag.active_controller = out.active_controller;
    diag.current_speed_mps = static_cast<float>(ego_speed_mps_);
    diag.target_speed_mps = static_cast<float>(out.target_speed_mps);
    diag.raw_accel_mps2 = static_cast<float>(out.raw_accel_mps2);
    diag.jerk_limited_accel_mps2 = static_cast<float>(out.jerk_limited_accel_mps2);
    diag.loop_latency_ms = static_cast<float>(latency_ms);
    diag_pub_->publish(diag);
  }

  std::unique_ptr<LongitudinalController> controller_;
  double control_rate_hz_{20.0};
  double odom_timeout_s_{0.5};
  double cipv_timeout_s_{0.5};

  double ego_speed_mps_{0.0};
  bool has_odom_{false};
  rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_step_time_{0, 0, RCL_ROS_TIME};

  SafetyMode safety_mode_{SafetyMode::NOMINAL};
  double mode_speed_limit_mps_{100.0};

  adas_interfaces::msg::CipvTarget latest_cipv_;
  bool has_cipv_{false};
  rclcpp::Time last_cipv_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<adas_interfaces::msg::SafetyState>::SharedPtr safety_sub_;
  rclcpp::Subscription<adas_interfaces::msg::CipvTarget>::SharedPtr cipv_sub_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr ackermann_pub_;
  rclcpp::Publisher<adas_interfaces::msg::ControlDiagnostics>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace adas_control

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<adas_control::AdasControlNode>());
  rclcpp::shutdown();
  return 0;
}
