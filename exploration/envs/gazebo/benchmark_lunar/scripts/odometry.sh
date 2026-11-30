#!/usr/bin/env bash
# SOLiD's FAST-LIO SLAM (FAST-LIO + solid_node) on a running benchmark_lunar simulation (scripts/run.sh first) for
# ROVER (default rover1), then the drive check of both against ground truth.
#   scripts/odometry.sh [TAG] [PLAN=mixed|outback]   -> runs/odom_TAG_{fastlio,solid}.csv, runs/odometry_TAG.log
set -euo pipefail
source "$(dirname "$0")/env.sh"
TAG=${1:-$(date +%m%d_%H%M)}
ROVER=${ROVER:-rover1}
PLAN=${2:-mixed}
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping|[s]olid_node' || true"
docker exec -d "$JAZZY_CT" bash -c "$ROS2_ENV; ros2 launch $W/launch/odometry.launch.py rover:=$ROVER > $W/runs/odometry_$TAG.log 2>&1"
docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; python3 $W/tools/odom_check.py $ROVER fastlio/odometry,solid/odometry $W/runs/odom_$TAG $PLAN"
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping|[s]olid_node' || true"
