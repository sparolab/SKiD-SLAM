#!/usr/bin/env bash
# Start MarsLab (headless) and the ROS 2 GBPlanner stack (adapter, elevation map, planner, PCI,
# follower), then start exploring.
set -euo pipefail
source "$(dirname "$0")/env.sh"; cd "$WS"; mkdir -p runs; rm -f runs/marslab.log
docker exec -d "$ISAAC_CT" bash -lc "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; cd /ws/thirdparty/MarsLab && ISAAC_SIM_PATH=/isaac-sim marslab/isaac_python.sh marslab/main.py --config configs/config_headless.yaml > /ws/runs/marslab.log 2>&1"
echo "waiting for MarsLab ..."; until grep -q "Wheel parking brake engaged" runs/marslab.log 2>/dev/null; do sleep 5; done
# GBPlanner warns per sample when something is off; cap the log size.
docker exec -d "$JAZZY_CT" bash -lc "$ROS2_ENV; ros2 launch /ws/launch/gbplanner_marslab.launch.py 2>&1 | head -c 200000000 > /ws/runs/gbplanner.log"
sleep 30
docker exec "$JAZZY_CT" bash -lc "$ROS2_ENV; ros2 service call /planner_control_interface/std_srvs/automatic_planning std_srvs/srv/Trigger"
echo "exploring; scripts/stop.sh to stop"
