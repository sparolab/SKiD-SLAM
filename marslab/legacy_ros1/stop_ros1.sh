#!/usr/bin/env bash
# Stop everything started by run.sh. Patterns are passed through a script on stdin, not a command
# line, so pkill never matches its own shell. SIGKILL follows for nodes blocked in socket calls.
source "$(dirname "$0")/../scripts/env.sh"
docker exec -i "$NOETIC_CT" bash -s <<'IN'
P="gbplanner_node pci_general_ros_node roslaunch rosbag/record /ws/marslab/legacy_ros1/bridge/ /ws/marslab/legacy_ros1/tools/track.py rosmaster roscore"
for p in $P; do pkill -f "$p"; done; sleep 3; for p in $P; do pkill -9 -f "$p"; done
IN
docker exec -i "$ISAAC_CT" bash -s <<'IN'
P="/ws/marslab/legacy_ros1/bridge/ros2_side.py marslab/main.py"
for p in $P; do pkill -f "$p"; done; sleep 3; for p in $P; do pkill -9 -f "$p"; done
IN
