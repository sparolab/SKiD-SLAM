uint32 secs_from_start

Cell[] cells

Edge[] roadmap_edges

int32[] global_cell_ids

int32[] local_cell_ids

geometry_msgs/Point[] robot_positions

uint32[] robot_update_secs

# Workspace extension: cooperative cell IDs are meaningful only in this
# verified common-frame grid revision. Legacy upstream publishers leave these
# empty and are rejected by managed mode.
std_msgs/Header header
string map_transform_revision
string planning_session
geometry_msgs/Point grid_origin
uint32 grid_size_x
uint32 grid_size_y
uint32 grid_size_z
float64 grid_cell_size
float64 grid_cell_height
geometry_msgs/Point self_position
builtin_interfaces/Time self_position_stamp

# A robot's own graph; it must never be substituted for a peer's graph.
ValidatedRoadmap validated_roadmap
# This robot's temporarily deferred local waypoints, in the common frame.
# They are not covered cells or obstacles and must not affect peer graphs.
geometry_msgs/Point[] blocked_local_waypoints

# Allocation from robot 0. Each robot's task-cell IDs end with -1. A value
# <= -2 encodes a task with a checked intermediate endpoint as (-value - 2).
# It may be a local repositioning or an approach to that frontier cell; neither
# asserts that the remaining route to the frontier is traversable or covered.
uint64 assignment_generation
int32[] assignment_cells
# One point per robot for a negative marker. The recipient must restore that
# exact intermediate endpoint on its own current checked graph.
geometry_msgs/Point[] assignment_recovery_goals
