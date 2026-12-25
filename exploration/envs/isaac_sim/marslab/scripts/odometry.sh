#!/usr/bin/env bash
# SOLiD's FAST-LIO SLAM (FAST-LIO + solid_node, with MarsLab's adapter) for one rover on a running MarsLab simulation
# (scripts/run.sh first), then a fixed drive (../../../sharp/fleet/tools/odom_check.py) comparing both with ground truth
# (config/robots/<robot>.yaml, eval).
#   scripts/odometry.sh [TAG] [PLAN=mixed|outback]   ROVER=rover (default) | rover2 | ...
#   -> runs/odom_TAG_{fastlio,solid}.csv, runs/odometry_TAG.log, summary on stdout
set -euo pipefail
source "$(dirname "$0")/env.sh"
cd "$WS"
TAG=${1:-$(date +%m%d_%H%M)}; PLAN=${2:-mixed}; ROVER=${ROVER:-rover}
M=/ws/exploration/envs/isaac_sim/marslab
J=(docker exec --user "$(id -u):$(id -g)" --env "HOME=$M/runs/home-$(id -u)/jazzy" "$JAZZY_CT")
ns=odom_$ROVER
k=${ROVER#rover}; ROBOT=${ROBOTS[$((${k:-1} - 1))]:?no $ROVER in a fleet of $FLEET}   # the robot of this member
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping|[s]olid_node|nodes/[m]arslab_adapter|nodes/[l]idar_rt|nodes/[i]mu_reliable' || true"
docker exec -d --user "$(id -u):$(id -g)" --env "HOME=$M/runs/home-$(id -u)/jazzy" "$JAZZY_CT" bash -c "$ROS2_ENV; \
  ros2 launch $M/launch/odom_marslab.launch.py robot:=$ROBOT rover:=$ROVER ns:=$ns scene:=$SCENE odometry:=fastlio > $M/runs/odometry_$TAG.log 2>&1"
"${J[@]}" bash -c "$ROS2_ENV; python3 /ws/exploration/sharp/fleet/tools/odom_check.py --gt /$ROVER/$ROBOT_EVAL_GT_TOPIC \
  --cmd /$ROVER/cmd_vel --est /$ns/fastlio/odometry,/$ns/solid/odometry --lever ${ROBOT_EVAL_LEVER// /,} --out $M/runs/odom_$TAG --plan $PLAN"
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping|[s]olid_node|nodes/[m]arslab_adapter|nodes/[l]idar_rt|nodes/[i]mu_reliable' || true"
