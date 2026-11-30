#!/usr/bin/env bash
# SOLiD's FAST-LIO SLAM (FAST-LIO + solid_node) for one rover on a running benchmark_lunar simulation (scripts/run.sh
# first), then a fixed drive (../../common/tools/odom_check.py) comparing both with ground truth (config/robots/$ROBOT.yaml,
# eval).
#   scripts/odometry.sh [TAG] [PLAN=mixed|outback]   ROVER=rover1 (default) | rover2 | ...
#   -> runs/odom_TAG_{fastlio,solid}.csv, runs/odometry_TAG.log, summary on stdout
set -euo pipefail
source "$(dirname "$0")/env.sh"
TAG=${1:-$(date +%m%d_%H%M)}; PLAN=${2:-mixed}; ROVER=${ROVER:-rover1}
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping|[s]olid_node' || true"
docker exec -d "$JAZZY_CT" bash -c "$ROS2_ENV; ros2 launch $W/launch/odometry.launch.py rover:=$ROVER robot:=$ROBOT > $W/runs/odometry_$TAG.log 2>&1"
docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; python3 $C/tools/odom_check.py --gt /$ROVER/$ROBOT_EVAL_GT_TOPIC --cmd /$ROVER/cmd_vel \
  --est /$ROVER/fastlio/odometry,/$ROVER/solid/odometry --lever ${ROBOT_EVAL_LEVER// /,} --out $W/runs/odom_$TAG --plan $PLAN"
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping|[s]olid_node' || true"
