std_msgs/Header header
string state            # idle init tracking
bool initialized
bool ambiguous
uint16 shots
float32[3] pose_sd      # x y yaw 1-sigma
float32[2] odom_gains   # estimated wheel odometry gains (x, y)
float32 tilt_pitch_deg  # calibrated ZED pitch residual
float32 tilt_roll_deg
uint32 fixes
uint32 rejected
uint32 tof_fixes
uint32 edge_fixes
string detail_json      # full LocalizationCore.status()
