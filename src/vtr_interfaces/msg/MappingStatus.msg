uint8 RECORDING=1
uint8 SAVED=2
uint8 FAILED=3

std_msgs/Header header
string session_id
string map_id
uint32 map_version
uint8 status
uint32 node_count
string reason
