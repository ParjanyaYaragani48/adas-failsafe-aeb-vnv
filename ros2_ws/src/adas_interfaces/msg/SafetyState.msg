std_msgs/Header header

# Deterministic ISO 26262 / SOTIF operational modes
uint8 MODE_NOMINAL       = 0
uint8 MODE_DEGRADED      = 1
uint8 MODE_AEB_ACTIVE    = 2
uint8 MODE_MRM_STOP      = 3
uint8 MODE_FAULT_LATCHED = 4

uint8 mode
float32 speed_limit_mps      # Active mode speed ceiling (e.g. reduced in DEGRADED)
uint32 active_fault_mask     # Bitmask populated by adas_safety_monitor in Milestone 3
string reason
