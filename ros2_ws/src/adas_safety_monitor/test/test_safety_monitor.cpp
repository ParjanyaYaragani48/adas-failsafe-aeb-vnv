#include <gtest/gtest.h>

#include "adas_safety_monitor/safety_monitor_engine.hpp"

using adas_safety::FAULT_AEB_CRITICAL;
using adas_safety::FAULT_CAMERA_OCCLUDED;
using adas_safety::FAULT_CIPV_STALE;
using adas_safety::FAULT_LOW_CONFIDENCE;
using adas_safety::FAULT_RADAR_DROPPED;
using adas_safety::FAULT_SENSOR_DISAGREE;
using adas_safety::MonitorInput;
using adas_safety::MonitorParams;
using adas_safety::SafetyMode;
using adas_safety::SafetyMonitorEngine;

namespace {
MonitorInput makeHealthy(double t) {
  MonitorInput in;
  in.now_s = t;
  in.last_odom_rx_s = t;
  in.last_camera_rx_s = t;
  in.camera_mean_luma = 110.0;
  in.last_radar_rx_s = t;
  in.last_cipv_rx_s = t;
  in.last_cipv_stamp_s = t;
  in.cipv_detected = false;
  in.cipv_distance_m = 999.0;
  in.cipv_ttc_s = 999.0;
  in.cipv_confidence = 0.9;
  in.cipv_source_mask = 3;
  return in;
}
}  // namespace

TEST(SafetyMonitorEngineTest, StartupHoldsMrmWithoutSpuriousLatch) {
  MonitorParams p;
  p.mrm_latch_duration_s = 1.0;
  SafetyMonitorEngine eng(p);

  MonitorInput in;
  in.now_s = 5.0;  // Sensors have not connected yet
  auto out = eng.step(in);
  EXPECT_EQ(out.mode, SafetyMode::MRM_STOP);
  EXPECT_FALSE(eng.isFaultLatched());

  in.now_s = 10.0;
  out = eng.step(in);
  EXPECT_EQ(out.mode, SafetyMode::MRM_STOP);
  EXPECT_FALSE(eng.isFaultLatched());
}

TEST(SafetyMonitorEngineTest, HealthyInputsReachNominal) {
  SafetyMonitorEngine eng;
  const auto out = eng.step(makeHealthy(10.0));
  EXPECT_EQ(out.mode, SafetyMode::NOMINAL);
  EXPECT_DOUBLE_EQ(out.speed_limit_mps, 10.0);
  EXPECT_EQ(out.fault_mask, 0u);
}

TEST(SafetyMonitorEngineTest, SingleSensorAndOcclusionTriggerDegraded) {
  SafetyMonitorEngine eng;
  ASSERT_EQ(eng.step(makeHealthy(1.0)).mode, SafetyMode::NOMINAL);

  auto radar_lost = makeHealthy(2.0);
  radar_lost.last_radar_rx_s = 1.0;  // 1.0 s stale
  auto out = eng.step(radar_lost);
  EXPECT_EQ(out.mode, SafetyMode::DEGRADED);
  EXPECT_DOUBLE_EQ(out.speed_limit_mps, 5.0);
  EXPECT_TRUE((out.fault_mask & FAULT_RADAR_DROPPED) != 0);

  auto occluded = makeHealthy(2.1);
  occluded.camera_mean_luma = 0.0;
  out = eng.step(occluded);
  EXPECT_EQ(out.mode, SafetyMode::DEGRADED);
  EXPECT_TRUE((out.fault_mask & FAULT_CAMERA_OCCLUDED) != 0);

  auto low_conf = makeHealthy(2.2);
  low_conf.cipv_detected = true;
  low_conf.cipv_distance_m = 25.0;
  low_conf.cipv_confidence = 0.20;
  out = eng.step(low_conf);
  EXPECT_EQ(out.mode, SafetyMode::DEGRADED);
  EXPECT_TRUE((out.fault_mask & FAULT_LOW_CONFIDENCE) != 0);
}

TEST(SafetyMonitorEngineTest, AebPreemptsDegradedMode) {
  SafetyMonitorEngine eng;
  ASSERT_EQ(eng.step(makeHealthy(1.0)).mode, SafetyMode::NOMINAL);

  auto in = makeHealthy(1.1);
  in.camera_mean_luma = 0.0;  // Occluded camera (would be DEGRADED)
  in.cipv_detected = true;
  in.cipv_distance_m = 10.0;
  in.cipv_ttc_s = 1.1;        // Critical TTC from RADAR-only fallback
  in.cipv_source_mask = 2;
  in.cipv_confidence = 0.45;

  const auto out = eng.step(in);
  EXPECT_EQ(out.mode, SafetyMode::AEB_ACTIVE);
  EXPECT_TRUE((out.fault_mask & FAULT_AEB_CRITICAL) != 0);
  EXPECT_DOUBLE_EQ(out.speed_limit_mps, 0.0);
}

TEST(SafetyMonitorEngineTest, StaleStampLatchesAndRequiresReset) {
  MonitorParams p;
  p.mrm_latch_duration_s = 1.0;
  SafetyMonitorEngine eng(p);
  ASSERT_EQ(eng.step(makeHealthy(1.0)).mode, SafetyMode::NOMINAL);

  auto stale = makeHealthy(2.0);
  stale.last_cipv_stamp_s = 0.2;  // Frozen 1.8 s old
  auto out = eng.step(stale);
  EXPECT_EQ(out.mode, SafetyMode::MRM_STOP);
  EXPECT_TRUE((out.fault_mask & FAULT_CIPV_STALE) != 0);

  stale = makeHealthy(3.2);
  stale.last_cipv_stamp_s = 0.2;
  out = eng.step(stale);
  EXPECT_EQ(out.mode, SafetyMode::FAULT_LATCHED);
  EXPECT_TRUE(eng.isFaultLatched());

  // Remains latched even after sensor recovers
  EXPECT_EQ(eng.step(makeHealthy(4.0)).mode, SafetyMode::FAULT_LATCHED);

  // Recovers once operator resets latch
  eng.resetFaultLatch();
  EXPECT_EQ(eng.step(makeHealthy(4.1)).mode, SafetyMode::NOMINAL);
}

TEST(SafetyMonitorEngineTest, ImplausibleDistanceJumpTriggersMrm) {
  SafetyMonitorEngine eng;
  ASSERT_EQ(eng.step(makeHealthy(1.0)).mode, SafetyMode::NOMINAL);

  auto t1 = makeHealthy(1.05);
  t1.cipv_detected = true;
  t1.cipv_distance_m = 15.0;
  ASSERT_EQ(eng.step(t1).mode, SafetyMode::NOMINAL);

  auto t2 = makeHealthy(1.10);
  t2.cipv_detected = true;
  t2.cipv_distance_m = 55.0;  // +40 m jump in 50 ms
  const auto out = eng.step(t2);
  EXPECT_EQ(out.mode, SafetyMode::MRM_STOP);
  EXPECT_TRUE((out.fault_mask & FAULT_SENSOR_DISAGREE) != 0);
}
