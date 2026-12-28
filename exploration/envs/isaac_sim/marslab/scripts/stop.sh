#!/usr/bin/env bash
# Stop the ROS 2 stack and MarsLab. Patterns go through a script on stdin, not a command line,
# so pkill never matches its own shell; SIGKILL follows for nodes blocked in calls.
source "$(dirname "$0")/env.sh"
docker exec -i "$JAZZY_CT" bash -s <<'IN'
# SKiD-SLAM writes its results (runs/skid/) on SIGINT; give it time before the rest goes down.
if pgrep -f "skid_slam_[m]apFusion" >/dev/null; then
    pkill -INT -f "skid_slam_[f]astlioKeyframes"; pkill -INT -f "skid_slam_[m]apFusion"
    for i in $(seq 1 20); do pgrep -f "skid_slam_[m]apFusion" >/dev/null || break; sleep 1; done
fi
P="ros2 launch gbplanner_node pci_general_ros_node height_mapping_node heuristic_travel fastlio_mapping solid_node skid_slam_ nodes/imu_reliable.py nodes/marslab_adapter.py nodes/elevation_map.py nodes/follower.py nodes/lidar_rt.py nodes/gsat_cloud.py nodes/cmd_ramp.py nodes/route_drive.py nodes/gsat_travel.py nodes/travel_fill.py nodes/rock_map.py nodes/rock_alloc.py nodes/goto.py nodes/team_graph.py nodes/drive_route.py tools/stall_record.py data_collection"
for p in $P; do pkill -f "$p"; done; sleep 3; for p in $P; do pkill -9 -f "$p"; done
IN
docker exec -i "$ISAAC_CT" bash -s <<'IN'
P='(marslab/|isaac/(fleet|rover)_)main[.]py'; pkill -f "$P"; sleep 3; pkill -9 -f "$P"
IN
