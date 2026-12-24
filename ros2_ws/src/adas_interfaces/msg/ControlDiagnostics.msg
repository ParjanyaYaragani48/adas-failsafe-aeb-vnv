std_msgs/Header header

uint8 active_mode
string active_controller     # "ACC_CRUISE", "ACC_FOLLOW", "AEB_PARTIAL", "AEB_FULL", "MRM_STOP"
float32 current_speed_mps
float32 target_speed_mps
float32 raw_accel_mps2
float32 jerk_limited_accel_mps2
float32 loop_latency_ms
