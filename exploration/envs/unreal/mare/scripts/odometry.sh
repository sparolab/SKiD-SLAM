#!/usr/bin/env bash
# SOLiD's FAST-LIO SLAM (FAST-LIO + solid_node) for one rover on a running MARE simulation (scripts/run.sh first), then
# a fixed drive (../../../sharp/fleet/tools/odom_check.py) comparing both with ground truth (config/robots/$ROBOT.yaml, eval).
#   scripts/odometry.sh [TAG] [PLAN=mixed|outback]   ROVER= (the level's rover, default) | rover2 | ...
#   -> runs/odom_TAG_{fastlio,solid}.csv, runs/odometry_TAG.log, summary on stdout
set -euo pipefail
source "$(dirname "$0")/env.sh"
TAG=${1:-$(date +%m%d_%H%M)}; PLAN=${2:-mixed}; ROVER=${ROVER:-}
M=/ws/exploration/envs/unreal/mare; P=${ROVER:+/$ROVER}
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping|[s]olid_node' || true"
docker exec -d "$JAZZY_CT" bash -c "$ROS2_ENV; ros2 launch $M/launch/odometry_mare.launch.py robot:=${MEMBERS[${ROVER:+${ROVER#rover}-1}]} ${ROVER:+rover:=$ROVER} > $M/runs/odometry_$TAG.log 2>&1"
docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; python3 /ws/exploration/sharp/fleet/tools/odom_check.py --gt $P/$ROBOT_EVAL_GT_TOPIC \
  --cmd $P/cmd_vel --est $P/fastlio/odometry,$P/solid/odometry --lever=${ROBOT_EVAL_LEVER// /,} --out $M/runs/odom_$TAG --plan $PLAN --cmd-hz 20"
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping|[s]olid_node' || true"
