uint8 IDLE=0
uint8 TEACH=1
uint8 SAVING=2
uint8 REPEAT=3

std_msgs/Header header
string session_id
uint8 mode
string map_id
uint32 map_version
int32 target_node_id
