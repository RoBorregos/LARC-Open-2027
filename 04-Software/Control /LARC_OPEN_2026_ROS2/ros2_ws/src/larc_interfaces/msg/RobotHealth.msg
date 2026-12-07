std_msgs/Header header
bool link_up
bool estop
uint32 teensy_uptime_ms
string reset_cause      # power_on watchdog lockup software pin brownout ...
string bno_state        # absent ok stalled resetting recovered
uint16 bno_resets
uint16 brownouts
uint8 tof_ok_mask       # bit per ToF in TOF_ORDER (FR FL RL RR)
bool pca_ok
float32 battery_v
uint16 loop_us_max
uint16 rx_bad_crc
string firmware
string elevator         # unknown up down moving_up moving_down fault
bool limit_top
bool limit_bottom
float32[4] wheel_rpm    # measured, UL UR LL LR
int32[4] wheel_ticks
float32 bno_yaw_deg
