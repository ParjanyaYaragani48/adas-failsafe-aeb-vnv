#pragma once

#include <behaviortree_cpp/bt_factory.h>

#include <cstdint>
#include <string>

namespace adas_safety {

// Must match adas_interfaces/msg/SafetyState constants
enum class SafetyMode : uint8_t {
  NOMINAL = 0,
  DEGRADED = 1,
  AEB_ACTIVE = 2,
  MRM_STOP = 3,
  FAULT_LATCHED = 4
};

enum FaultFlags : uint32_t {
  FAULT_NONE = 0,
  FAULT_ODOM_STALE = 1u << 0,
  FAULT_CIPV_STALE = 1u << 1,
  FAULT_CAMERA_DROPPED = 1u << 2,
  FAULT_RADAR_DROPPED = 1u << 3,
  FAULT_CAMERA_OCCLUDED = 1u << 4,
  FAULT_LOW_CONFIDENCE = 1u << 5,
  FAULT_SENSOR_DISAGREE = 1u << 6,
  FAULT_AEB_CRITICAL = 1u << 7
};

struct MonitorParams {
  double nominal_speed_mps{10.0};
  double degraded_speed_mps{5.0};
  double odom_timeout_s{0.5};
  double cipv_timeout_s{0.4};
  double cipv_stamp_max_age_s{0.5};
  double camera_timeout_s{0.5};
  double radar_timeout_s{0.5};
  double camera_blackout_luma_thr{5.0};
  double min_confidence{0.30};
  double aeb_full_ttc_s{1.4};
  double max_distance_jump_m{20.0};
  double max_plausible_rel_speed_mps{200.0};
  double mrm_latch_duration_s{1.5};
};

struct MonitorInput {
  double now_s{0.0};
  double last_odom_rx_s{-1.0};
  double last_camera_rx_s{-1.0};
  double camera_mean_luma{-1.0};  // < 0 means unknown/unchecked
  double last_radar_rx_s{-1.0};

  double last_cipv_rx_s{-1.0};
  double last_cipv_stamp_s{-1.0};
  bool cipv_detected{false};
  double cipv_distance_m{999.0};
  double cipv_ttc_s{999.0};
  double cipv_confidence{1.0};
  uint8_t cipv_source_mask{0};
};

struct MonitorOutput {
  SafetyMode mode{SafetyMode::MRM_STOP};
  double speed_limit_mps{0.0};
  uint32_t fault_mask{FAULT_NONE};
  std::string reason{"initializing"};
};

class SafetyMonitorEngine {
 public:
  explicit SafetyMonitorEngine(
      const MonitorParams& params = MonitorParams{},
      const std::string& bt_xml_path = "");

  SafetyMonitorEngine(const SafetyMonitorEngine&) = delete;
  SafetyMonitorEngine& operator=(const SafetyMonitorEngine&) = delete;

  MonitorOutput step(const MonitorInput& in);
  void resetFaultLatch();
  bool isFaultLatched() const { return fault_latched_; }

  static const char* defaultTreeXml();

 private:
  static SafetyMode parseMode(const std::string& mode_str);
  void registerNodes();

  MonitorParams params_;
  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;

  bool ever_entered_nominal_{false};
  bool fault_latched_{false};
  double mrm_active_since_s_{-1.0};

  bool prev_cipv_valid_{false};
  double prev_cipv_distance_m_{0.0};
  double prev_cipv_rx_s_{-1.0};

  // Evaluated flags consumed by BT conditions during each tickOnce()
  bool cond_mrm_{false};
  bool cond_aeb_{false};
  bool cond_degraded_{false};
  MonitorOutput current_output_;
};

}  // namespace adas_safety
