# Publish fresh samples on sensors/readings. Use a unique MQTT-safe sensor ID.
# Send the value in string_value.
uint8 STRING=1
# Send the value in numeric_value.
uint8 DOUBLE=2
std_msgs/Header header
string sensor_id
string sensor_name
string unit
uint8 value_type
string value_description
float64 numeric_value
string string_value
bool has_min_max
float64 min_value
float64 max_value
bool has_critical_low
float64 lower_critical_value
bool has_critical_high
float64 upper_critical_value
