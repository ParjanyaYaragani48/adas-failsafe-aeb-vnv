#include <gtest/gtest.h>

#include <cmath>

#include "adas_control/longitudinal_controller.hpp"

using adas_control::ControllerInput;
using adas_control::ControllerParams;
using adas_control::LongitudinalController;
using adas_control::SafetyMode;

TEST(LongitudinalControllerTest, NominalCruiseRespectsJerkLimit) {
  ControllerParams p;
  p.cruise_speed_mps = 10.0;
  p.max_jerk_mps3 = 2.0;
  LongitudinalController ctrl(p);

  ControllerInput in;
  in.ego_speed_mps = 0.0;
  in.safety_mode = SafetyMode::NOMINAL;

  const double dt = 0.05;
  const auto out = ctrl.step(in, dt);

  EXPECT_EQ(out.active_controller, "ACC_CRUISE");
  EXPECT_DOUBLE_EQ(out.target_speed_mps, 10.0);
  EXPECT_LE(out.jerk_limited_accel_mps2, p.max_jerk_mps3 * dt + 1e-6);
  EXPECT_GT(out.jerk_limited_accel_mps2, 0.0);
}

TEST(LongitudinalControllerTest, DegradedModeCapsCruiseSpeed) {
  ControllerParams p;
  p.cruise_speed_mps = 12.0;
  p.degraded_speed_mps = 5.0;
  LongitudinalController ctrl(p);

  ControllerInput in;
  in.ego_speed_mps = 3.0;
  in.safety_mode = SafetyMode::DEGRADED;

  const auto out = ctrl.step(in, 0.05);
  EXPECT_DOUBLE_EQ(out.target_speed_mps, 5.0);
}

TEST(LongitudinalControllerTest, FullAebBypassesComfortJerkImmediately) {
  ControllerParams p;
  p.aeb_full_ttc_s = 1.4;
  p.aeb_full_decel_mps2 = 9.0;
  LongitudinalController ctrl(p);

  ControllerInput in;
  in.ego_speed_mps = 12.0;
  in.safety_mode = SafetyMode::NOMINAL;
  in.cipv_detected = true;
  in.cipv_distance_m = 12.0;
  in.cipv_rel_velocity_mps = -12.0;
  in.cipv_ttc_s = 1.0;

  const auto out = ctrl.step(in, 0.05);
  EXPECT_EQ(out.active_controller, "AEB_FULL");
  EXPECT_TRUE(out.emergency_override);
  EXPECT_DOUBLE_EQ(out.target_speed_mps, 0.0);
  EXPECT_DOUBLE_EQ(out.jerk_limited_accel_mps2, -9.0);
}

TEST(LongitudinalControllerTest, MrmStopOverridesCruiseDeterministically) {
  ControllerParams p;
  p.mrm_decel_mps2 = 3.5;
  p.mrm_jerk_mps3 = 6.0;
  LongitudinalController ctrl(p);

  ControllerInput in;
  in.ego_speed_mps = 10.0;
  in.safety_mode = SafetyMode::MRM_STOP;

  double last_accel = 0.0;
  for (int i = 0; i < 20; ++i) {
    const auto out = ctrl.step(in, 0.05);
    EXPECT_EQ(out.active_controller, "MRM_STOP");
    EXPECT_DOUBLE_EQ(out.target_speed_mps, 0.0);
    last_accel = out.jerk_limited_accel_mps2;
  }
  EXPECT_NEAR(last_accel, -3.5, 1e-6);
}
