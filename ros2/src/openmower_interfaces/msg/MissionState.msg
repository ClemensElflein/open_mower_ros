# The controller publishes snapshots on mission/state and events on mission/transitions.
std_msgs/Header header
uint64 revision
string state
string substate
string reason_code
string detail
# Commands the controller can accept under the current conditions.
string[] allowed_commands
# Unavailable commands paired with a reason code as COMMAND=REASON.
string[] command_rejections
string request_id
# Identifies the mission process. A restored job can span multiple sessions.
string session_id
string job_id
string plan_id
string area_id
uint32 segment_index
# Index of the last confirmed sample in this segment. A resume starts at this sample.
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
# Motion outing within this mission process. Zero denotes no current outing.
uint64 outing_sequence
# Retained through the return even if the finished checkpoint has been cleared.
string outing_job_id
