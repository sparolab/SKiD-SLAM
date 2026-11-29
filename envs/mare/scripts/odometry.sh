#!/usr/bin/env bash
# FAST-LIO on a running MARE simulation (scripts/run.sh first), then the drive check against ground truth.
#   scripts/odometry.sh [TAG]   -> runs/odom_TAG.csv, runs/fastlio_TAG.log
set -euo pipefail
source "$(dirname "$0")/env.sh"
TAG=${1:-$(date +%m%d_%H%M)}
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping' || true"
docker exec -d "$JAZZY_CT" bash -c "$ROS2_ENV; ros2 launch /ws/envs/mare/launch/odometry_mare.launch.py > /ws/envs/mare/runs/fastlio_$TAG.log 2>&1"
docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; python3 /ws/envs/mare/tools/odom_check.py fastlio/odometry /ws/envs/mare/runs/odom_$TAG.csv"
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping' || true"
