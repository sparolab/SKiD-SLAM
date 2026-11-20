#!/usr/bin/env bash
# Open the host RViz for the running MarsLab stack.
set -e
source "$(dirname "$0")/env.sh"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID
exec rviz2 -d "$WS/config/marslab/exploration.rviz" --ros-args -p use_sim_time:=true
