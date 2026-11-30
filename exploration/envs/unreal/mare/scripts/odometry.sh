#!/usr/bin/env bash
# SOLiD's FAST-LIO SLAM (FAST-LIO + solid_node) on a running MARE simulation (scripts/run.sh first), then the drive
# check of both against ground truth.
#   scripts/odometry.sh [TAG] [PLAN=mixed|outback]   -> runs/odom_TAG_{fastlio,solid}.csv, runs/odometry_TAG.log
set -euo pipefail
source "$(dirname "$0")/env.sh"
TAG=${1:-$(date +%m%d_%H%M)}
PLAN=${2:-mixed}
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping|[s]olid_node' || true"
docker exec -d "$JAZZY_CT" bash -c "$ROS2_ENV; ros2 launch /ws/exploration/envs/unreal/mare/launch/odometry_mare.launch.py > /ws/exploration/envs/unreal/mare/runs/odometry_$TAG.log 2>&1"
docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; python3 /ws/exploration/envs/unreal/mare/tools/odom_check.py fastlio/odometry,solid/odometry /ws/exploration/envs/unreal/mare/runs/odom_$TAG $PLAN"
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping|[s]olid_node' || true"
