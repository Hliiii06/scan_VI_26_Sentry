uint8 REQUIRED=1
uint8 RESUMED=2
uint8 CANCELLED=3
std_msgs/Header header
uint8 state
# Echo the global mission that requested recovery.
uint64 mission_id
uint64 recovery_id
# All coordinates below are in header.frame_id (the SCAN planning frame).
geometry_msgs/Pose current_body_pose
geometry_msgs/Point goal_ground
float64 body_height
string reason
