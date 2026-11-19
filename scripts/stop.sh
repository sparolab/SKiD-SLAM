#!/usr/bin/env bash
# Stop everything started by run.sh (patterns run from a script file, not a command line, so pkill
# never matches its own shell).
source "$(dirname "$0")/env.sh"
docker exec -i "$NOETIC_CT" bash -s <<'IN'
for p in gbplanner_node pci_general_ros_node roslaunch rosbag/record /ws/bridge/ /ws/tools/track.py rosmaster roscore; do pkill -f "$p"; done
IN
docker exec -i "$ISAAC_CT" bash -s <<'IN'
for p in /ws/bridge/ros2_side.py marslab/main.py; do pkill -f "$p"; done
IN
