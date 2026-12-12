# A permit targets one live hardware session. A receiver must expire it on silence.
std_msgs/Header header
string session_id
# Sequence numbers must increase within the active session.
uint64 sequence
bool enable_drive
bool enable_blade
geometry_msgs/Twist twist
# Requests the opposite direction for an otherwise valid blade permit.
bool reverse_blade
# Repeated on all permits for the same uninterrupted blade power or rest request.
uint64 blade_request_id
