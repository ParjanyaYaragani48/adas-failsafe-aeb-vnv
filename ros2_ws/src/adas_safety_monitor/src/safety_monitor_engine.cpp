#include "adas_safety_monitor/safety_monitor_engine.hpp"

#include <cmath>
#include <stdexcept>

namespace adas_safety {

namespace {
void appendReason(std::string& dst, const std::string& part) {
  if (!dst.empty()) {
    dst += "+";
  }
  dst += part;
}
}  // namespace

const char* SafetyMonitorEngine::defaultTreeXml() {
  return R"(
<root BTCPP_format="4" main_tree_to_execute="SafetyMonitorTree">
  <BehaviorTree ID="SafetyMonitorTree">
    <ReactiveFallback name="SafetyArbiter">
      <Sequence name="LatchedBranch">
        <IsFaultLatched/>
        <SetSafetyMode mode="FAULT_LATCHED" speed_limit="0.0" reason="fault_latched_awaiting_reset"/>
      </Sequence>
      <Sequence name="MrmBranch">
        <IsMrmRequired/>
        <SetSafetyMode mode="MRM_STOP" speed_limit="0.0" reason="{mrm_reason}"/>
      </Sequence>
      <Sequence name="AebBranch">
        <IsAebCritical/>
        <SetSafetyMode mode="AEB_ACTIVE" speed_limit="0.0" reason="critical_ttc"/>
      </Sequence>
      <Sequence name="DegradedBranch">
        <IsDegradedRequired/>
        <SetSafetyMode mode="DEGRADED" speed_limit="{degraded_speed}" reason="{degraded_reason}"/>
      </Sequence>
      <SetSafetyMode mode="NOMINAL" speed_limit="{nominal_speed}" reason="nominal"/>
    </ReactiveFallback>
  </BehaviorTree>
</root>
)";
}

SafetyMode SafetyMonitorEngine::parseMode(const std::string& mode_str) {
  if (mode_str == "NOMINAL") return SafetyMode::NOMINAL;
  if (mode_str == "DEGRADED") return SafetyMode::DEGRADED;
  if (mode_str == "AEB_ACTIVE") return SafetyMode::AEB_ACTIVE;
  if (mode_str == "MRM_STOP") return SafetyMode::MRM_STOP;
  return SafetyMode::FAULT_LATCHED;
}

SafetyMonitorEngine::SafetyMonitorEngine(
    const MonitorParams& params, const std::string& bt_xml_path)
    : params_(params) {
  registerNodes();
  if (!bt_xml_path.empty()) {
    tree_ = factory_.createTreeFromFile(bt_xml_path);
  } else {
    tree_ = factory_.createTreeFromText(defaultTreeXml());
  }
}

void SafetyMonitorEngine::registerNodes() {
  factory_.registerSimpleCondition("IsFaultLatched", [this](BT::TreeNode&) {
    return fault_latched_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });

  factory_.registerSimpleCondition("IsMrmRequired", [this](BT::TreeNode&) {
    return cond_mrm_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });

  factory_.registerSimpleCondition("IsAebCritical", [this](BT::TreeNode&) {
    return cond_aeb_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });

  factory_.registerSimpleCondition("IsDegradedRequired", [this](BT::TreeNode&) {
    return cond_degraded_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });

  const BT::PortsList mode_ports = {
      BT::InputPort<std::string>("mode"),
      BT::InputPort<double>("speed_limit"),
      BT::InputPort<std::string>("reason"),
  };

  factory_.registerSimpleAction(
      "SetSafetyMode",
      [this](BT::TreeNode& self) {
        const auto mode_exp = self.getInput<std::string>("mode");
        const auto limit_exp = self.getInput<double>("speed_limit");
        const auto reason_exp = self.getInput<std::string>("reason");

        current_output_.mode = parseMode(mode_exp ? mode_exp.value() : "MRM_STOP");
        current_output_.speed_limit_mps = limit_exp ? limit_exp.value() : 0.0;
        current_output_.reason = reason_exp ? reason_exp.value() : "unknown";
        return BT::NodeStatus::SUCCESS;
      },
      mode_ports);
}

void SafetyMonitorEngine::resetFaultLatch() {
  fault_latched_ = false;
  mrm_active_since_s_ = -1.0;
  prev_cipv_valid_ = false;
  prev_cipv_rx_s_ = -1.0;
}

MonitorOutput SafetyMonitorEngine::step(const MonitorInput& in) {
  uint32_t mask = FAULT_NONE;
  std::string mrm_reason;
  std::string degraded_reason;

  // 1. Freshness checks
  const bool odom_stale =
      (in.last_odom_rx_s < 0.0) || ((in.now_s - in.last_odom_rx_s) > params_.odom_timeout_s);
  const bool cam_dropped =
      (in.last_camera_rx_s < 0.0) || ((in.now_s - in.last_camera_rx_s) > params_.camera_timeout_s);
  const bool radar_dropped =
      (in.last_radar_rx_s < 0.0) || ((in.now_s - in.last_radar_rx_s) > params_.radar_timeout_s);

  const bool cipv_rx_stale =
      (in.last_cipv_rx_s < 0.0) || ((in.now_s - in.last_cipv_rx_s) > params_.cipv_timeout_s);
  const bool cipv_stamp_stale =
      (in.last_cipv_stamp_s < 0.0) ||
      (in.now_s > 1.0 && in.last_cipv_stamp_s <= 0.0) ||
      ((in.now_s - in.last_cipv_stamp_s) > params_.cipv_stamp_max_age_s);

  if (odom_stale) {
    mask |= FAULT_ODOM_STALE;
    appendReason(mrm_reason, "odom_stale");
  }
  if (cipv_rx_stale || cipv_stamp_stale) {
    mask |= FAULT_CIPV_STALE;
    appendReason(mrm_reason, cipv_stamp_stale && !cipv_rx_stale ? "cipv_frozen_stamp" : "cipv_timeout");
  }
  if (cam_dropped) {
    mask |= FAULT_CAMERA_DROPPED;
  }
  if (radar_dropped) {
    mask |= FAULT_RADAR_DROPPED;
  }
  if (cam_dropped && radar_dropped) {
    appendReason(mrm_reason, "both_sensors_lost");
  } else if (cam_dropped) {
    appendReason(degraded_reason, "camera_dropped");
  } else if (radar_dropped) {
    appendReason(degraded_reason, "radar_dropped");
  }

  // 2. Camera occlusion check (zeroed/darkened frame while stream stays alive)
  if (!cam_dropped && in.camera_mean_luma >= 0.0 &&
      in.camera_mean_luma < params_.camera_blackout_luma_thr) {
    mask |= FAULT_CAMERA_OCCLUDED;
    appendReason(degraded_reason, "camera_occluded");
  }

  // 3. Perception plausibility & confidence checks (when CIPV stream is fresh)
  bool disagree = false;
  if (!cipv_rx_stale && !cipv_stamp_stale && in.cipv_detected) {
    const bool new_sample = (in.last_cipv_rx_s != prev_cipv_rx_s_);
    if (prev_cipv_valid_ && new_sample) {
      const double dt = in.last_cipv_rx_s - prev_cipv_rx_s_;
      if (dt > 1e-3 && dt < 0.5) {
        const double jump = std::abs(in.cipv_distance_m - prev_cipv_distance_m_);
        const double implied_v = jump / dt;
        if (jump > params_.max_distance_jump_m ||
            implied_v > params_.max_plausible_rel_speed_mps) {
          disagree = true;
        }
      }
    }
    prev_cipv_valid_ = true;
    prev_cipv_distance_m_ = in.cipv_distance_m;
    prev_cipv_rx_s_ = in.last_cipv_rx_s;

    if (disagree) {
      mask |= FAULT_SENSOR_DISAGREE;
      appendReason(mrm_reason, "sensor_disagree");
    }

    const bool low_conf = (in.cipv_confidence < params_.min_confidence);
    const bool radar_only = (in.cipv_source_mask == 2);
    if (low_conf || radar_only) {
      mask |= FAULT_LOW_CONFIDENCE;
      appendReason(degraded_reason, radar_only ? "radar_only_fallback" : "low_confidence");
    }

    if (!disagree && in.cipv_ttc_s > 0.0 && in.cipv_ttc_s <= params_.aeb_full_ttc_s) {
      mask |= FAULT_AEB_CRITICAL;
    }
  } else if (!in.cipv_detected || cipv_rx_stale || cipv_stamp_stale) {
    prev_cipv_valid_ = false;
    prev_cipv_rx_s_ = -1.0;
  }

  // 4. MRM persistence latching (only after reaching healthy NOMINAL once so boot never latches)
  cond_mrm_ = !mrm_reason.empty();
  cond_aeb_ = (mask & FAULT_AEB_CRITICAL) != 0;
  cond_degraded_ = !degraded_reason.empty();

  if (ever_entered_nominal_ && cond_mrm_) {
    if (mrm_active_since_s_ < 0.0) {
      mrm_active_since_s_ = in.now_s;
    } else if ((in.now_s - mrm_active_since_s_) >= params_.mrm_latch_duration_s) {
      fault_latched_ = true;
    }
  } else if (!cond_mrm_) {
    mrm_active_since_s_ = -1.0;
  }

  // 5. Evaluate BehaviorTree.CPP v4 arbiter
  auto bb = tree_.rootBlackboard();
  bb->set<std::string>("mrm_reason", mrm_reason.empty() ? "mrm_fault" : mrm_reason);
  bb->set<std::string>(
      "degraded_reason", degraded_reason.empty() ? "sensor_degraded" : degraded_reason);
  bb->set<double>("degraded_speed", params_.degraded_speed_mps);
  bb->set<double>("nominal_speed", params_.nominal_speed_mps);

  current_output_ = MonitorOutput{};
  current_output_.fault_mask = mask;
  tree_.tickOnce();

  if (current_output_.mode == SafetyMode::NOMINAL ||
      current_output_.mode == SafetyMode::DEGRADED ||
      current_output_.mode == SafetyMode::AEB_ACTIVE) {
    ever_entered_nominal_ = true;
  }
  return current_output_;
}

}  // namespace adas_safety
