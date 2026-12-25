#!/usr/bin/env bash
# Check a running simulation: topic rates, then drive forward at 0.3 m/s for 20 s and report the odometry.
source "$(dirname "$0")/env.sh"
CT=gnc-moon-simulator-component_rover_leo_raph-1
docker cp "$ENV_DIR/tools/drive_check.py" $CT:/tmp/drive_check.py
docker exec $CT bash -lc "source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_zenoh_cpp; timeout -s INT 60 python3 /tmp/drive_check.py"
