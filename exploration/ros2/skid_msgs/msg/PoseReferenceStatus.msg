std_msgs/Header header

# header.frame_id is the selected functional navigation frame. robot_id is the
# pose adapter's configured robot namespace (which may differ from a fixed
# communication-topology key such as robot1).
string robot_id
string pose_reference_mode
# Configured robot-specific local frame, even when the selected output frame
# in header.frame_id is the shared global frame.
string local_map_frame
bool global_pose_available

bool origin_initialized
uint64 origin_epoch
builtin_interfaces/Time origin_source_stamp
string initialization_failure_reason
