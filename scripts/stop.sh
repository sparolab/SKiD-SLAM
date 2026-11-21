#!/usr/bin/env bash
# Stop the ROS 2 stack and MarsLab. Patterns go through a script on stdin, not a command line,
# so pkill never matches its own shell; SIGKILL follows for nodes blocked in calls.
source "$(dirname "$0")/env.sh"
docker exec -i "$JAZZY_CT" bash -s <<'IN'
P="ros2 launch gbplanner_node pci_general_ros_node height_mapping_node heuristic_travel kiss_icp_node fastlio_mapping solid_node skid_slam_ nodes/imu_reliable.py nodes/marslab_adapter.py nodes/elevation_map.py nodes/follower.py nodes/lidar_rt.py nodes/gsat_cloud.py nodes/cmd_ramp.py nodes/route_drive.py data_collection"
for p in $P; do pkill -f "$p"; done; sleep 3; for p in $P; do pkill -9 -f "$p"; done
IN
docker exec -i "$ISAAC_CT" bash -s <<'IN'
for p in marslab/main.py; do pkill -f "$p"; done; sleep 3; pkill -9 -f marslab/main.py
IN
