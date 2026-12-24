#include "adas_control/longitudinal_controller.hpp"

#include <algorithm>
#include <cmath>

namespace adas_control {

LongitudinalController::LongitudinalController(const ControllerParams& params)
    : params_(params) {}

void LongitudinalController::reset() {
  integral_error_ = 0.0;
  prev_speed_error_ = 0.0;
  prev_accel_cmd_ = 0.0;
  initialized_ = false;
  aeb_hold_active_ = false;
}

ControllerOutput LongitudinalController::step(const ControllerInput& in, double dt_s) {
  ControllerOutput out;
  const double dt = std::max(dt_s, 1e-3);
  const double ego_v = std::max(0.0, in.ego_speed_mps);

  // 1. Highest priority: Fail-safe Minimum Risk Maneuver (MRM)
  if (in.safety_mode == SafetyMode::MRM_STOP ||
      in.safety_mode == SafetyMode::FAULT_LATCHED) {
    out.active_controller = "MRM_STOP";
    out.target_speed_mps = 0.0;
    out.raw_accel_mps2 = (ego_v > 0.05) ? -params_.mrm_decel_mps2 : -params_.max_comfort_decel_mps2;
    out.emergency_override = true;

    const double max_delta = params_.mrm_jerk_mps3 * dt;
    const double delta = std::clamp(out.raw_accel_mps2 - prev_accel_cmd_, -max_delta, max_delta);
    out.jerk_limited_accel_mps2 = prev_accel_cmd_ + delta;

    integral_error_ = 0.0;
    prev_speed_error_ = 0.0;
    prev_accel_cmd_ = out.jerk_limited_accel_mps2;
    initialized_ = true;
    return out;
  }

  // 2. Stage-2 Full AEB (bypasses comfort jerk limit; latches down to standstill)
  if (!in.cipv_detected || ego_v <= 0.15 || in.cipv_distance_m > params_.standstill_gap_m) {
    aeb_hold_active_ = false;
  }

  const bool close_range_closing =
      in.cipv_detected && ego_v > 0.2 && in.cipv_distance_m <= 3.5 &&
      in.cipv_rel_velocity_mps < -0.15;

  const bool trigger_full_aeb =
      (in.safety_mode == SafetyMode::AEB_ACTIVE) ||
      (in.cipv_detected && ego_v > 0.2 && in.cipv_ttc_s > 0.0 &&
       in.cipv_ttc_s <= params_.aeb_full_ttc_s) ||
      close_range_closing;

  if (trigger_full_aeb && in.cipv_detected) {
    aeb_hold_active_ = true;
  }

  if (trigger_full_aeb || aeb_hold_active_) {
    out.active_controller = "AEB_FULL";
    out.target_speed_mps = 0.0;
    out.raw_accel_mps2 = -params_.aeb_full_decel_mps2;
    out.jerk_limited_accel_mps2 = -params_.aeb_full_decel_mps2;
    out.emergency_override = true;

    integral_error_ = 0.0;
    prev_speed_error_ = 0.0;
    prev_accel_cmd_ = out.jerk_limited_accel_mps2;
    initialized_ = true;
    return out;
  }

  // 3. Stage-1 Partial AEB (pre-braking before critical TTC)
  const bool trigger_partial_aeb =
      in.cipv_detected && ego_v > 0.2 && in.cipv_ttc_s > 0.0 &&
      in.cipv_ttc_s <= params_.aeb_partial_ttc_s;

  if (trigger_partial_aeb) {
    out.active_controller = "AEB_PARTIAL";
    out.target_speed_mps = 0.0;
    out.raw_accel_mps2 = -params_.aeb_partial_decel_mps2;
    out.jerk_limited_accel_mps2 = -params_.aeb_partial_decel_mps2;
    out.emergency_override = true;

    integral_error_ = 0.0;
    prev_speed_error_ = 0.0;
    prev_accel_cmd_ = out.jerk_limited_accel_mps2;
    initialized_ = true;
    return out;
  }

  // 4. Nominal / Degraded ACC Speed & Headway Control
  double speed_cap = params_.cruise_speed_mps;
  if (in.safety_mode == SafetyMode::DEGRADED) {
    speed_cap = std::min(speed_cap, params_.degraded_speed_mps);
  }
  if (in.mode_speed_limit_mps > 0.0) {
    speed_cap = std::min(speed_cap, in.mode_speed_limit_mps);
  }

  double v_ref = speed_cap;
  out.active_controller = "ACC_CRUISE";

  if (in.cipv_detected && in.cipv_distance_m < 60.0) {
    const double desired_gap = params_.standstill_gap_m + ego_v * params_.time_gap_s;
    const double gap_error = in.cipv_distance_m - desired_gap;
    const double lead_speed = std::max(0.0, ego_v + in.cipv_rel_velocity_mps);
    const double follow_speed = std::max(0.0, lead_speed + params_.distance_kp * gap_error);
    if (follow_speed < v_ref) {
      v_ref = follow_speed;
      out.active_controller = "ACC_FOLLOW";
    }
  }

  const double speed_error = v_ref - ego_v;
  const double d_error = initialized_ ? (speed_error - prev_speed_error_) / dt : 0.0;

  // Tentative PID output before anti-windup check
  const double tentative_integral = std::clamp(
      integral_error_ + speed_error * dt, -params_.integral_limit, params_.integral_limit);
  const double raw_unclamped =
      params_.kp * speed_error + params_.ki * tentative_integral + params_.kd * d_error;

  const double raw_clamped =
      std::clamp(raw_unclamped, -params_.max_comfort_decel_mps2, params_.max_accel_mps2);

  // Conditional integration (prevent windup when actuator is saturated)
  const bool saturated_high = (raw_unclamped > params_.max_accel_mps2) && (speed_error > 0.0);
  const bool saturated_low = (raw_unclamped < -params_.max_comfort_decel_mps2) && (speed_error < 0.0);
  if (!saturated_high && !saturated_low) {
    integral_error_ = tentative_integral;
  }

  // Symmetric comfort jerk limiter
  const double max_delta = params_.max_jerk_mps3 * dt;
  const double delta = std::clamp(raw_clamped - prev_accel_cmd_, -max_delta, max_delta);
  const double accel_cmd = prev_accel_cmd_ + delta;

  out.target_speed_mps = v_ref;
  out.raw_accel_mps2 = raw_clamped;
  out.jerk_limited_accel_mps2 = accel_cmd;
  out.emergency_override = false;

  prev_speed_error_ = speed_error;
  prev_accel_cmd_ = accel_cmd;
  initialized_ = true;
  return out;
}

}  // namespace adas_control
