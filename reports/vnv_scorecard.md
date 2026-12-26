# Automated ADAS V&V Scorecard

- **Suite Run:** `vnv_20261224_171033`
- **Generated:** `2026-12-26 11:30:37`
- **Overall Result:** **8/8 PASS** | **Total Collisions:** `0` | **Worst-Case Min Clearance:** `4.36 m`

## Scenario Matrix Results

| Case ID | Protocol | Weather | Fault | $v_{\max}$ (m/s) | $v_{\text{end}}$ (m/s) | Min Gap (m) | FHTI (ms) | Modes Observed | Status |
|---|---|---|---|---:|---:|---:|---:|---|---|
| `ccrs_nominal` | Euro NCAP CCRs (Stationary) | ClearNoon | `none` | 7.17 | 0.88 | 6.34 | — | `NOMINAL, DEGRADED` | **PASS** |
| `ccrm_nominal` | Euro NCAP CCRm (Moving 5 m/s) | ClearNoon | `none` | 9.92 | 4.04 | 14.17 | — | `NOMINAL, DEGRADED` | **PASS** |
| `ccrb_nominal` | Euro NCAP CCRb (Braking -4 m/s^2) | ClearNoon | `none` | 8.74 | 0.19 | 6.26 | — | `NOMINAL, DEGRADED` | **PASS** |
| `cpnc50_nominal` | Euro NCAP CPNC-50 (Pedestrian Crossing) | ClearNoon | `none` | 9.93 | 8.77 | 4.36 | — | `NOMINAL, DEGRADED, MRM_STOP` | **PASS** |
| `ccrs_hard_rain` | SOTIF CCRs (HardRainNoon) | HardRainNoon | `none` | 7.59 | 0.00 | 5.78 | — | `NOMINAL` | **PASS** |
| `ccrs_fault_radar_drop` | ISO 26262 Fault (RADAR Drop -> DEGRADED) | ClearNoon | `radar_drop` | 7.16 | 0.00 | 4.65 | 453 | `NOMINAL, DEGRADED, AEB_ACTIVE` | **PASS** |
| `ccrs_fault_camera_blackout` | ISO 26262 Fault (Camera Occlusion -> DEGRADED + RADAR Fallback) | ClearNoon | `camera_blackout` | 6.95 | 0.00 | 6.00 | 4 | `NOMINAL, DEGRADED, MRM_STOP` | **PASS** |
| `ccrs_fault_stale_stamp` | ISO 26262 Fault (Stale CIPV Stamp -> MRM_STOP -> FAULT_LATCHED) | ClearNoon | `cipv_stale_stamp` | 7.37 | 0.00 | 15.51 | 14 | `NOMINAL, MRM_STOP, FAULT_LATCHED` | **PASS** |

## Fault Handling Time Interval (FHTI) & Latch Verification

| Fault Scenario | Injected Fault | Fault Detection Latency (FHTI) | Time to `FAULT_LATCHED` | Residual Risk Outcome |
|---|---|---:|---:|---|
| `ccrs_fault_radar_drop` | `radar_drop` | 453.2 ms | N/A (recoverable) | Zero collision; stopped with `4.65 m` clearance |
| `ccrs_fault_camera_blackout` | `camera_blackout` | 3.6 ms | N/A (recoverable) | Zero collision; stopped with `6.00 m` clearance |
| `ccrs_fault_stale_stamp` | `cipv_stale_stamp` | 13.6 ms | 1.51 s | Zero collision; stopped with `15.51 m` clearance |

## Visual Telemetry

### Euro NCAP Closed-Loop Kinematics
![Euro NCAP Kinematics](../docs/assets/vnv_euro_ncap_kinematics.png)

### ISO 26262 Live Fault Injection & Safety State Transitions
![Fault Injection Response](../docs/assets/vnv_fault_injection_response.png)

### Safety Margin Summary
![Clearance Summary](../docs/assets/vnv_clearance_summary.png)
