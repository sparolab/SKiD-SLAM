#!/usr/bin/env bash
# Start MarsLab (headless) and the ROS 2 planner stack (adapter, elevation map, planner, PCI,
# follower), then start exploring. PLANNER=cute runs CUTE-Planner instead of GBPlanner; ODOMETRY=kiss|fastlio
# replaces ground-truth odometry with LiDAR odometry (default gt).
set -euo pipefail
# Leftover nodes from an earlier run would keep publishing /rover/cmd_vel, so stop everything first.
"$(dirname "$0")/stop.sh" >/dev/null 2>&1 || true
source "$(dirname "$0")/env.sh"; cd "$WS"; mkdir -p runs; rm -f runs/marslab.log
docker exec -d "$ISAAC_CT" bash -lc "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; cd /ws/thirdparty/MarsLab && ISAAC_SIM_PATH=/isaac-sim marslab/isaac_python.sh marslab/main.py --config configs/config_headless.yaml > /ws/runs/marslab.log 2>&1"
echo "waiting for MarsLab ..."; until grep -q "Wheel parking brake engaged" runs/marslab.log 2>/dev/null; do sleep 5; done
# GBPlanner warns per sample when something is off; cap the log size.
docker exec -d "$JAZZY_CT" bash -lc "$ROS2_ENV; ros2 launch $PLANNER_LAUNCH odometry:=${ODOMETRY:-gt} 2>&1 | head -c 200000000 > /ws/runs/$PLANNER.log"
sleep 20
# The PCI service can take a while to come up; retry with a timeout instead of blocking forever.
for i in $(seq 1 12); do
  if timeout 20 docker exec "$JAZZY_CT" bash -lc "$ROS2_ENV; ros2 service call /planner_control_interface/std_srvs/automatic_planning std_srvs/srv/Trigger" 2>/dev/null | grep -q "success=True"; then break; fi
  [ "$i" = 12 ] && { echo "planner trigger failed; see runs/$PLANNER.log"; exit 1; }
  sleep 5
done
echo "exploring; scripts/stop.sh to stop"
