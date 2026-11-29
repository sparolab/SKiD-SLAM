#!/usr/bin/env bash
# Start MarsLab (headless), the relay, GBPlanner, the elevation map and the follower, then start exploring.
set -euo pipefail
source "$(dirname "$0")/../scripts/env.sh"
docker exec -d "$ISAAC_CT" bash -lc "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; cd /ws/marslab/thirdparty/MarsLab && ISAAC_SIM_PATH=/isaac-sim marslab/isaac_python.sh marslab/main.py --config configs/config_headless.yaml > /ws/marslab/runs/marslab.log 2>&1"
echo "waiting for MarsLab ..."; until grep -q "Wheel parking brake engaged" "$WS/runs/marslab.log" 2>/dev/null; do sleep 5; done
docker exec -d "$NOETIC_CT" bash -lc "$ROS1_ENV; roscore -p $ROS1_PORT > /ws/marslab/runs/roscore.log 2>&1"; sleep 5
docker exec -d "$NOETIC_CT" bash -lc "$ROS1_ENV; rosparam set use_sim_time true; python3 /ws/marslab/legacy_ros1/bridge/ros1_side.py > /ws/marslab/runs/relay1.log 2>&1"; sleep 2
docker exec -d "$ISAAC_CT" bash -c "$(isaac_py_cmd /ws/marslab/legacy_ros1/bridge/ros2_side.py) > /ws/marslab/runs/relay2.log 2>&1"; sleep 20
for n in elevation_map follower; do
  docker exec -d "$NOETIC_CT" bash -lc "$ROS1_ENV; python3 /ws/marslab/legacy_ros1/bridge/$n.py trajectory:=/gbp/trajectory > /ws/marslab/runs/$n.log 2>&1"
done
docker exec -d "$NOETIC_CT" bash -lc "$ROS1_ENV; python3 /ws/marslab/legacy_ros1/tools/track.py > /ws/marslab/runs/track.log 2>&1"
# GBPlanner warns per sample when something is off; cap the log size.
docker exec -d "$NOETIC_CT" bash -lc "$ROS1_ENV; roslaunch /ws/marslab/legacy_ros1/launch/gbplanner_marslab.launch 2>&1 | head -c 200000000 > /ws/marslab/runs/gbplanner.log"
sleep 25
docker exec "$NOETIC_CT" bash -lc "$ROS1_ENV; rosservice call /planner_control_interface/std_srvs/automatic_planning"
echo "exploring; legacy_ros1/capture_ros1.sh for frames, legacy_ros1/stop_ros1.sh to stop"
