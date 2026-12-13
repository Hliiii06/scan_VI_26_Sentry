int32 order
int64 traj_id
builtin_interfaces/Time start_time

float64[] knots
geometry_msgs/Point[] pos_pts

float64[] yaw_pts
float64 yaw_dt

# Match TaskAuthorization even if authorization and curve arrive out of order.
uint32 task_id
uint64 reference_version
bool final_segment
geometry_msgs/Point target
