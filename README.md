# Fail-Safe ADAS ACC/AEB Stack & Headless Euro NCAP / ISO 26262 V&V Suite

[![ROS 2 Jazzy CI](https://github.com/ParjanyaYaragani48/adas-failsafe-aeb-vnv/actions/workflows/ci.yml/badge.svg)](https://github.com/ParjanyaYaragani48/adas-failsafe-aeb-vnv/actions/workflows/ci.yml)

Closed-loop **ROS 2 Jazzy (C++17 + Python)** Adaptive Cruise Control (ACC) and Autonomous Emergency Braking (AEB) stack validated headlessly in **CARLA 1.0 (UE5)** using **ASAM OpenSCENARIO 1.0**, **BehaviorTree.CPP v4** runtime fault monitoring, live **ISO 26262** fault injection, and automated **MCAP** Verification & Validation (V&V) scoring.

---

## Key Highlights

- **Closed-Loop Sensor Fusion & Graceful Degradation:** Real-time YOLO26 + Front RADAR Closest In-Path Vehicle (CIPV) fusion with automatic RADAR-only fallback under camera occlusion and monocular pinhole ground-plane fallback under RADAR loss.
- **Deterministic ISO 26262 Safety Watchdog:** 20 Hz C++17 `BehaviorTree.CPP v4` arbiter enforcing strict mode precedence (`FAULT_LATCHED` > `MRM_STOP` > `AEB_ACTIVE` > `DEGRADED` > `NOMINAL`), header timestamp staleness detection, luminance occlusion checks, kinematic plausibility filtering, and persistent fault latching.
- **Automated Euro NCAP / SOTIF / ISO 26262 V&V Matrix:** Headless batch execution of 8 standardized scenarios (CCRs, CCRm, CCRb, CPNC-50, heavy rain, and 3 live fault injections) with deterministic MCAP recording, ground-truth clearance telemetry, and Fault Handling Time Interval (FHTI) scoring.
- **8/8 Passing Suite with Zero Collisions:** Verified across all nominal, adverse-weather, and fault-injected scenarios with a worst-case minimum bumper-to-bumper clearance of **4.36 m**.

---

## System Architecture

```mermaid
flowchart LR
    subgraph SIM["CARLA 1.0 (UE5) + ScenarioRunner (OpenSCENARIO 1.0)"]
        CAM["RGB Camera<br/>800x600 @ 20 Hz"]
        RAD["Front RADAR<br/>PointCloud2 @ 20 Hz"]
        ODO["Hero Odometry +<br/>GT Clearance & Collision"]
        ACT["Native ROS 2<br/>Ackermann Control"]
    end

    subgraph FI["adas_fault_injector (C++17)"]
        PROXY["Live Fault Proxy<br/>(drop / blackout / stale stamp)"]
    end

    subgraph PERC["adas_perception (Python + CUDA)"]
        FUS["YOLO26 + RADAR CIPV Fusion<br/>(RADAR-only & Pinhole Fallbacks)"]
    end

    subgraph SAFE["adas_safety_monitor (C++17 + BT.CPP v4)"]
        BT["Deterministic Watchdog<br/>NOMINAL / DEGRADED / AEB / MRM / LATCH"]
    end

    subgraph CTRL["adas_control (C++17)"]
        LON["ACC PID + 2-Stage AEB<br/>+ Standstill Latch + Jerk Limiter"]
    end

    CAM --> PROXY
    RAD --> PROXY
    PROXY --> FUS
    PROXY --> BT
    FUS -->|/adas/cipv_raw| PROXY
    PROXY -->|/adas/cipv_target| BT
    PROXY -->|/adas/cipv_target| LON
    ODO --> BT
    ODO --> LON
    BT -->|/adas/safety_state| LON
    LON -->|/carla/hero/ackermann_control_cmd| ACT
```

---

## Core Algorithms & Safety Design

### 1. Multi-Sensor CIPV Fusion & Fallback Modes (`adas_perception`)

- **Nominal Camera + RADAR Fusion (`source_mask = 3`):** Projects filtered corridor RADAR detections into the camera image frame and clusters returns within each YOLO26 2D bounding box around $d_{\min} + 2.5\text{ m}$ to reject background bleed-through.
- **RADAR-Only Fallback (`source_mask = 2`):** Maintains longitudinal target tracking under complete camera lens blackout (`mean_luma < 5.0`) or missed camera detections.
- **Monocular Camera-Only Fallback (`source_mask = 1`):** When RADAR drops, estimates bumper-to-bumper range via ground-plane pinhole geometry and temporal finite-difference closing velocity:

$$z_{\text{cam}} = \frac{f_y \, h_{\text{cam}}}{y_2 - c_y}, \qquad v_{\text{rel}} = \frac{\Delta d}{\Delta t}$$

- **Time-to-Collision (TTC):** Evaluated for closing targets ($v_{\text{rel}} = v_{\text{target}} - v_{\text{ego}} \lt -0.1\text{ m/s}$) after EMA smoothing ($\alpha = 0.6$, $0.25\text{ s}$ hold):

$$\text{TTC} = \frac{d_{\text{CIPV}}}{-v_{\text{rel}}}$$

### 2. ISO 26262 Safety Watchdog (`adas_safety_monitor`, C++17 + BehaviorTree.CPP v4)

A deterministic 20 Hz `<ReactiveFallback>` tree arbitrates safety state transitions in strict priority order:

> `FAULT_LATCHED` $\succ$ `MRM_STOP` $\succ$ `AEB_ACTIVE` $\succ$ `DEGRADED` $\succ$ `NOMINAL`

- **Timestamp Staleness Verification:** Monitors ROS 2 message header timestamps in addition to arrival heartbeats, catching frozen-stamp replay faults even when messages continue arriving at 20 Hz.
- **Inline Occlusion & Plausibility Checks:** Detects camera lens blackout via image mean luminance (`< 5.0`), single-sensor dropouts, perception confidence loss, and non-physical range jumps.
- **Fail-Safe Latching & Reset:** Persistent `MRM_STOP` conditions ($\ge 1.5\text{ s}$) latch into `FAULT_LATCHED` (`0.0 m/s` speed cap) until cleared by an explicit operator call to `/adas/reset_fault_latch` (`std_srvs/srv/Trigger`).

### 3. Longitudinal ACC / 2-Stage AEB Controller (`adas_control`, C++17)

- **ACC Headway Control:** Maintains desired spacing $d_{\text{des}} = d_0 + v_{\text{ego}} \tau_h$ ($d_0 = 6.0\text{ m}$) using conditional-integration anti-windup PID and symmetric comfort jerk limiting.
- **2-Stage AEB with Standstill Latch:** Commands `AEB_PARTIAL` ($\text{TTC} \le 2.2\text{ s}$, $-4.5\text{ m/s}^2$) and `AEB_FULL` ($\text{TTC} \le 1.4\text{ s}$, $-9.0\text{ m/s}^2$), bypassing comfort jerk limits and latching full braking to standstill ($v_{\text{ego}} \le 0.15\text{ m/s}$) to eliminate low-speed creep into stopped targets.

---

## Automated V&V Results (8/8 PASS, Zero Collisions)

Full machine-generated scorecard: [`reports/vnv_scorecard.md`](reports/vnv_scorecard.md) | Machine-readable KPIs: [`reports/vnv_scorecard.json`](reports/vnv_scorecard.json)

| Case ID | Protocol | Condition / Injected Fault | Max Speed (m/s) | Final Speed (m/s) | Min Clearance (m) | FHTI (ms) | Collisions | Status |
|---|---|---|---:|---:|---:|---:|---:|---|
| `ccrs_nominal` | Euro NCAP CCRs (Stationary) | `ClearNoon` | 7.17 | 0.88 | 6.34 | — | 0 | **PASS** |
| `ccrm_nominal` | Euro NCAP CCRm (Moving 5 m/s) | `ClearNoon` | 9.92 | 4.04 | 14.17 | — | 0 | **PASS** |
| `ccrb_nominal` | Euro NCAP CCRb (Braking -4 m/s²) | `ClearNoon` | 8.74 | 0.19 | 6.26 | — | 0 | **PASS** |
| `cpnc50_nominal` | Euro NCAP CPNC-50 (Pedestrian Crossing) | `ClearNoon` | 9.93 | 8.77 | 4.36 | — | 0 | **PASS** |
| `ccrs_hard_rain` | SOTIF Adverse Weather CCRs | `HardRainNoon` | 7.59 | 0.00 | 5.78 | — | 0 | **PASS** |
| `ccrs_fault_radar_drop` | ISO 26262 RADAR Drop | `radar_drop @ 7.0s` | 7.16 | 0.00 | 4.65 | 453 | 0 | **PASS** |
| `ccrs_fault_camera_blackout` | ISO 26262 Camera Occlusion | `camera_blackout @ 7.0s` | 6.95 | 0.00 | 6.00 | 4 | 0 | **PASS** |
| `ccrs_fault_stale_stamp` | ISO 26262 Frozen Perception Stamp | `cipv_stale_stamp @ 7.0s` | 7.37 | 0.00 | 15.51 | 14 | 0 | **PASS** |

### Fault Handling Time Interval (FHTI) Analysis

- **Camera Blackout (`4 ms`):** Caught inline on the first zeroed frame via `mean_luma < 5.0`, transitioning immediately to `DEGRADED` + RADAR-only fallback without waiting for a frame timeout (`6.00 m` final clearance).
- **Frozen CIPV Timestamp (`14 ms`):** Caught on the next 20 Hz watchdog tick via header timestamp staleness, driving `MRM_STOP -> FAULT_LATCHED` (`15.51 m` final clearance).
- **RADAR Stream Drop (`453 ms`):** Bounded by the configured `0.5 s` RADAR heartbeat timeout, degrading speed limit to `5.0 m/s` and stopping cleanly via camera-only `AEB_FULL` (`4.65 m` final clearance).

### Closed-Loop Euro NCAP Kinematics

![Euro NCAP Kinematics](docs/assets/vnv_euro_ncap_kinematics.png)

### ISO 26262 Live Fault Injection & Watchdog Transitions

![Fault Injection Response](docs/assets/vnv_fault_injection_response.png)

### Suite Safety Margin Summary

![Clearance Summary](docs/assets/vnv_clearance_summary.png)

---

## Repository Structure

```text
adas-failsafe-aeb-vnv/
├── .github/workflows/ci.yml           # ROS 2 Jazzy CI (colcon build, GTest, pytest, XOSC schema check)
├── config/
│   ├── ego_sensors.json               # Camera, RADAR, LiDAR, IMU extrinsics & intrinsics
│   └── vnv_matrix.yaml                # 8-case Euro NCAP / SOTIF / ISO 26262 test matrix
├── docs/assets/                       # Generated high-contrast V&V telemetry plots
├── reports/
│   ├── vnv_scorecard.md               # Auto-generated Markdown V&V report
│   └── vnv_scorecard.json             # Machine-readable KPI summary
├── ros2_ws/src/
│   ├── adas_interfaces/               # Custom ROS 2 messages (CipvTarget, SafetyState, ControlDiagnostics)
│   ├── adas_perception/               # YOLO26 + RADAR CIPV fusion & pytest suite
│   ├── adas_safety_monitor/           # BehaviorTree.CPP v4 watchdog, GTest suite & m3_stack.launch.py
│   ├── adas_fault_injector/           # Live C++17 sensor/perception fault proxy
│   └── adas_control/                  # C++17 ACC PID + 2-Stage AEB controller & GTest suite
├── scenarios/openscenario/            # ASAM OpenSCENARIO 1.0 (.xosc) scenario definitions
├── scripts/
│   ├── generate_openscenario_suite.py # Map-accurate OpenSCENARIO 1.0 generator (Town10HD_Opt)
│   ├── run_scenario_runner.py         # 1x real-time pacing & py-trees 2.x compatibility shim
│   ├── attach_hero_bridge.py          # Native ROS 2 sensor attacher & ground-truth V&V bridge
│   ├── run_vnv_suite.py               # Headless batch runner with MCAP recording
│   └── generate_vnv_report.py         # MCAP parser, FHTI calculator & Matplotlib plot generator
└── LICENSE                            # MIT License
```

---

## Quickstart

### Prerequisites

- **OS & Middleware:** Ubuntu 24.04 + ROS 2 Jazzy (`ackermann_msgs`, `behaviortree_cpp`, `rosbag2_storage_mcap`)
- **Python Environment:** Python 3.12 virtualenv (`.venv`) with `ultralytics`, `numpy`, `matplotlib`, `pyyaml`, `pytest`
- **Simulation (for closed-loop V&V):** CARLA 1.0 (UE5) Docker image + ScenarioRunner (`ue58-dev`)

### 1. Build & Run Unit Tests (No CARLA Required)

```bash
source scripts/env.sh
cd ros2_ws
colcon build --symlink-install \
  --packages-select adas_interfaces adas_control adas_safety_monitor adas_fault_injector \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon build --packages-select adas_perception

colcon test --packages-select adas_control adas_safety_monitor --event-handlers console_direct+
colcon test-result --verbose
cd ..

python3 -m pytest ros2_ws/src/adas_perception/test/test_fusion_math.py -v
```

### 2. Run Full Headless Euro NCAP + ISO 26262 V&V Suite

```bash
# Terminal 1: Start CARLA 1.0 headless Docker server
./scripts/start_carla_docker.sh --headless

# Terminal 2: Execute all 8 OpenSCENARIO cases, record MCAPs, and regenerate scorecard + plots
source scripts/env.sh
python3 scripts/run_vnv_suite.py
python3 scripts/generate_vnv_report.py
```

### 3. Run a Single Case

```bash
source scripts/env.sh
python3 scripts/run_vnv_suite.py --cases ccrs_fault_stale_stamp
```

---

## License

This project is licensed under the **MIT License** — see the [LICENSE](LICENSE) file for details.
