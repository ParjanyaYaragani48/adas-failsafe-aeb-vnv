std_msgs/Header header

# Closest-In-Path Vehicle / Vulnerable Road User (VRU) estimate
bool detected
float32 distance_m           # Longitudinal bumper-to-bumper distance [m]
float32 rel_velocity_mps     # v_target - v_ego [m/s] (negative = closing)
float32 ttc_s                # Time-to-Collision [s] (+inf / 999.0 if not closing)
float32 confidence           # Fused perception confidence [0.0, 1.0]
uint8 source_mask            # bit 0 = camera, bit 1 = radar, bit 2 = lidar
string classification        # "vehicle", "pedestrian", "cyclist", "unknown"
