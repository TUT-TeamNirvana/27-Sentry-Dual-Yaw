uint8 SEARCH=1
uint8 TRACKING=2
std_msgs/Header header
uint8 mode
bool valid
uint32 sequence
uint64 token
string id
# SEARCH: base-relative rad, left positive; pitch positive up.
float64 yaw_setpoint
float64 pitch_setpoint
# TRACKING: odom target state; yaw is target model orientation.
auto_aim_interfaces/Target target
