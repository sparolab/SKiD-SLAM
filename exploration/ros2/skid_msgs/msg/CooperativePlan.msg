# Atomic output of one managed M-TARE planning cycle.
std_msgs/Header header
string robot_id
string map_transform_revision
string planning_session
uint64 observation_generation
uint64 sequence
builtin_interfaces/Time self_pose_stamp
geometry_msgs/Point self_position
bool actionable
bool safe_hold
uint64 assignment_generation
string reason
int32[] ordered_cell_ids
nav_msgs/Path global_path
nav_msgs/Path local_path
geometry_msgs/Point waypoint
# Robot-specific local waypoints currently deferred after actual no-progress.
geometry_msgs/Point[] blocked_local_waypoints
