# Check position, heading and odometry validity independently before using an estimate.
std_msgs/Header header
bool position_valid
bool heading_valid
bool odometry_valid
bool dock_pose_valid
bool gnss_enabled
string fault_code
# Latest fresh RTK horizontal standard deviation in meters. -1 indicates unavailable.
float64 position_accuracy -1.0
