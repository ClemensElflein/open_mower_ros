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
# Blade power is configured and the firmware timing for standstill is verified.
bool blade_power_available
# Conservative verified output watchdog and measurement delay.
uint32 blade_rest_hold_ms
# Evidence for the evaluated blade request in this hardware session. Zero ID means no correlated request.
uint64 blade_request_id
uint8 BLADE_REQUEST_NONE=0
uint8 BLADE_DIRECTION_WAIT=1
uint8 BLADE_POWER_SENT=2
uint8 BLADE_REST_CONFIRMED=3
uint8 blade_request_state
# The RPM was acquired after the first power transmission for this request.
bool blade_rpm_after_power
