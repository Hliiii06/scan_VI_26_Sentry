std_msgs/Header header
uint32 task_id
int64 traj_id
uint64 reference_version

uint8 TRACKING=0
uint8 EXPIRED=1
uint8 REACHED=2
uint8 INTERRUPTED=3
uint8 state
# XY errors in m and m/s. Progress is elapsed trajectory time / duration.
float64 tracking_error
float64 velocity_error
float64 goal_distance
float64 actual_speed
float64 trajectory_progress
