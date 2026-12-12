# CUT identifies a mowing path. TRANSFER connects paths without cutting.
uint8 CUT=0
uint8 TRANSFER=1
# Path classification is independent of CUT/TRANSFER.
uint8 OUTLINE_UNKNOWN=0
uint8 OUTLINE=1
uint8 INFILL=2
# Travel direction relative to the vehicle's forward axis.
int8 FORWARD=1
int8 REVERSE=-1
string id
uint8 kind
uint8 outline_classification
int8 direction
# One stable identifier per path pose, in path order.
string[] sample_ids
nav_msgs/Path path
