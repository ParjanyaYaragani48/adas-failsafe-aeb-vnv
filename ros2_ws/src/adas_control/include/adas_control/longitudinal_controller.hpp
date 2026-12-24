#pragma once

#include <cstdint>
#include <string>

namespace adas_control {

enum class SafetyMode : uint8_t {
  NOMINAL = 0,
  DEGRADED = 1,
  AEB_ACTIVE = 2,
  MRM_STOP = 3,
  FAULT_LATCHED = 4
};

struct ControllerParams {
  double cruise_speed_mps{10.0};        // Nominal ACC set speed (36 km/h)
  double degraded_speed_mps{5.0};       // Speed cap when sensor suite is degraded
  double kp{1.2};
  double ki{0.25};
  double kd{0.05};
  double integral_limit{4.0};

  double max_accel_mps2{2.5};           // Comfort longitudinal accel
  double max_comfort_decel_mps2{3.0};   // Comfort ACC braking
  double max_jerk_mps3{2.5};            // Comfort jerk limit

  double time_gap_s{1.8};               // ACC headway time gap
  double standstill_gap_m{6.0};         // Minimum standstill bumper distance
  double distance_kp{0.45};

  double aeb_partial_ttc_s{2.2};        // Stage-1 partial brake threshold
  double aeb_full_ttc_s{1.4};           // Stage-2 full emergency brake threshold
  double aeb_partial_decel_mps2{4.5};
  double aeb_full_decel_mps2{9.0};
  double mrm_decel_mps2{3.5};           // Controlled Minimum Risk Maneuver stop
  double mrm_jerk_mps3{6.0};
};

struct ControllerInput {
  double ego_speed_mps{0.0};
  SafetyMode safety_mode{SafetyMode::NOMINAL};
  double mode_speed_limit_mps{100.0};

  bool cipv_detected{false};
  double cipv_distance_m{999.0};
  double cipv_rel_velocity_mps{0.0};    // v_target - v_ego (negative = closing)
  double cipv_ttc_s{999.0};
};

struct ControllerOutput {
  double target_speed_mps{0.0};
  double raw_accel_mps2{0.0};
  double jerk_limited_accel_mps2{0.0};
  bool emergency_override{false};
  std::string active_controller{"ACC_CRUISE"};
};

class LongitudinalController {
 public:
  explicit LongitudinalController(const ControllerParams& params = ControllerParams{});

  void reset();
  ControllerOutput step(const ControllerInput& input, double dt_s);
  const ControllerParams& params() const { return params_; }

 private:
  ControllerParams params_;
  double integral_error_{0.0};
  double prev_speed_error_{0.0};
  double prev_accel_cmd_{0.0};
  bool initialized_{false};
  bool aeb_hold_active_{false};
};

}  // namespace adas_control
