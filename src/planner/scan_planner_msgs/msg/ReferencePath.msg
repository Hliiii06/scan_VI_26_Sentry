# Path updates within a task are NORMAL. Only a matching RECOVERY can propose releasing a latched stop.
uint8 NORMAL=0
uint8 RECOVERY=1
uint8 type
# NORMAL must use 0. RECOVERY copies the id from RecoveryStatus.REQUIRED.
uint64 recovery_id
# Ground-height waypoints. Frame and source timestamp are carried by path.header.
nav_msgs/Path path
