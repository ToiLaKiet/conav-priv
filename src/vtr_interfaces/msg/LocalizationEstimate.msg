uint8 INITIALIZING=0
uint8 VALID=1
uint8 LOST=2

std_msgs/Header header
string session_id
string map_id
uint32 map_version
int32 current_node_id
float32 confidence
uint8 status
