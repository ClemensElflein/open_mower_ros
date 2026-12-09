std_msgs/Header header
uint64 revision
string state
string substate
string reason_code
string detail
string[] allowed_commands
string[] command_rejections
string request_id
string session_id
string job_id
string plan_id
string area_id
uint32 segment_index
uint32 confirmed_index
bool blade_off_test
# Cumulative plan angle offset, including while idle or recording.
float64 angle_offset_radians
# Current navigation lifecycle readiness, independent of other command guards.
bool navigation_ready
# Zero-based mission area ordinal for the display. -1 indicates no active area.
int16 current_area -1
bool recording_collecting
bool recording_automatic
