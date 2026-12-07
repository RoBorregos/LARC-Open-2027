# VL53L1X x4 behind the TCA9548A (TCA ch 0 FR, 2 FL, 3 RL, 4 RR). NaN = no target.
std_msgs/Header header
float32 front_left
float32 front_right
float32 rear_left
float32 rear_right
uint8[4] status        # VL53L1X range status, order FL FR RL RR
