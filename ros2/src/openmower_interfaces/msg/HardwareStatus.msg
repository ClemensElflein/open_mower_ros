# session_id changes whenever the command link is re-established.
std_msgs/Header header
string session_id
string profile
bool online
bool emergency_known
bool emergency_active
bool emergency_latched
string emergency_reason
bool drive_ready
bool blade_feedback_valid
float64 blade_rpm
bool dock_contact
bool charging
bool rain
bool battery_low
bool battery_full
bool motor_hot
string fault_code
# Reverse blade operation is supported and configured for this mower.
bool blade_reversible
