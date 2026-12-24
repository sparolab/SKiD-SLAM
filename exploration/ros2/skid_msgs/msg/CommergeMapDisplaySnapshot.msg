# Read-only diagnostic publication of the exact manager state and merged cloud.
# The state header retains the manager's original source stamp.  This message
# header and cloud header share the accumulator's actual publication stamp/frame.
# Aligned robots with no received map points can be present in state; only the
# nonempty local map contributions used by cloud appear in contributing_robot_ids.
std_msgs/Header header
string ros_run_id
uint64 snapshot_id
CommergeMapMergeState state
sensor_msgs/PointCloud2 cloud
string[] contributing_robot_ids
