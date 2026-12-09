# Controller status uses the firmware ESC state codes.
uint8 DISCONNECTED=99
bool status_valid
uint8 status
bool ticks_valid
uint32 ticks
bool running_valid
bool running
bool fault_valid
uint32 fault
# Missing numeric observations are NaN.
float64 rpm
float64 current
float64 temperature_pcb
float64 temperature_motor
