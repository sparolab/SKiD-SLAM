# MUI-TARE (re-implemented): what one robot's helper tells the team's server about that robot's own TARE, in the
# robot's own frame. Cells every second; the roadmap only in some messages (has_roadmap).
std_msgs/Header header
string robot
geometry_msgs/Point32 position
float32 cell_size
float32 cell_height
int32[] cell_index
uint8[] cell_status                         # 1 exploring, 2 covered, 3 exploring and left to this robot's local planner
geometry_msgs/Point32[] cell_centre
geometry_msgs/Point32[] cell_connection     # the cell's point on the roadmap; x = NaN: none
bool has_roadmap
geometry_msgs/Point32[] roadmap_node
uint32[] roadmap_edge                       # pairs of node numbers
# Not in the paper (safety fix of ours): cells of a route that this robot's own navigation gave up on. Centres of
# their subspaces as the server told them (TeamPlan route_cell_centre), kept by the helper for the rest of the run.
geometry_msgs/Point32[] blocked
