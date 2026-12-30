# MUI-TARE (re-implemented): the server's word to one robot while the merge stage drives it (ActiveMerge), about once
# a second. Not heard for team_hold_s: the robot is its exploration planner's again.
std_msgs/Header header
string robot
bool active                         # false: the robot is its exploration planner's again
geometry_msgs/Point32 waypoint      # where to drive now, in the robot's own map frame
string state                        # BACK_TO_OVERLAP | ACTIVE_MERGE
