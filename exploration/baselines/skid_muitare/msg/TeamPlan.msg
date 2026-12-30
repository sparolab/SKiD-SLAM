# MUI-TARE (re-implemented): what the team's server tells one robot, in that robot's own frame.
std_msgs/Header header
string robot
bool hold                                   # the sub-map still has cells to explore
geometry_msgs/Point32[] route               # the way to the robot's cells in their order; empty: the robot orders its own
bool[] route_is_cell                        # per point: a cell to visit, or a point on the way
geometry_msgs/Point32[] route_cell_centre   # per cell of the route, in its order: the centre of its subspace
geometry_msgs/Point32[] not_mine            # centres of the robot's own cells that are a teammate's
