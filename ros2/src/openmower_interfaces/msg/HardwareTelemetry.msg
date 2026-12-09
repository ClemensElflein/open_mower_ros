# Firmware observations with expired and unavailable data omitted via validity fields or NaN.
std_msgs/Header header
EscTelemetry left_esc
EscTelemetry right_esc
EscTelemetry mower_esc
ChargerTelemetry charger
BmsTelemetry bms
# Raw emergency flags from the qualified firmware channel.
bool emergency_reason_valid
uint16 emergency_reason_mask
