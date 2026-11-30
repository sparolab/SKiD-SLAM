#!/usr/bin/env bash
# Autonomous exploration on a running MARE simulation (scripts/run.sh first): CUTE-Planner + SOLiD's FAST-LIO SLAM
# (launch/cute_mare.launch.py), PCI's initialization motion, then automatic planning; tools/explore_check.py records
# SIM_S sim seconds (travel, farthest from start, odometry error, tilt) and the stack is stopped.
#   scripts/explore.sh [TAG] [SIM_S=300]        ODOMETRY=fastlio (default) | solid | gt
#   -> runs/explore_TAG.log (stack), runs/explore_TAG.csv, summary on stdout
set -euo pipefail
source "$(dirname "$0")/env.sh"
TAG=${1:-$(date +%m%d_%H%M)}; SIM_S=${2:-300}
LOG=/ws/envs/mare/runs/explore_$TAG.log
stop_stack() { docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[c]ute_mare.launch|[f]astlio_mapping|[s]olid_node|[g]bplanner_node|[p]ci_general_ros|[h]eight_mapping_node|[h]euristic_travel|envs/m[a]re/nodes|marslab/nodes/[e]levation_map|marslab/nodes/[f]ollower|marslab/nodes/[t]ravel_fill' || true"; }
stop_stack; sleep 2
docker exec -d "$JAZZY_CT" bash -c "{ $ROS2_ENV; source /ws/envs/mare/cute_ws/install/setup.bash; ros2 launch /ws/envs/mare/launch/cute_mare.launch.py odometry:=${ODOMETRY:-fastlio} ${GBPLANNER_PREFIX:+gbplanner_prefix:=\"$GBPLANNER_PREFIX\"}; } > $LOG 2>&1"
call() { docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; source /ws/envs/mare/cute_ws/install/setup.bash; timeout 20 ros2 service call $1 $2" 2>/dev/null | grep -qF "success=True"; }
sleep 20
for i in $(seq 12); do call /explore/pci_initialization_trigger planner_msgs/srv/PciInitialization && break; [ "$i" != 12 ] || { echo "init trigger failed: $LOG"; stop_stack; exit 1; }; sleep 5; done
for i in $(seq 90); do grep -Fq 'initMotion() - Done' "$ENV_DIR/runs/explore_$TAG.log" && break; [ "$i" != 90 ] || { echo "init motion timed out: $LOG"; stop_stack; exit 1; }; sleep 2; done
echo "initialized; starting automatic exploration for $SIM_S sim s"
for i in $(seq 12); do call /explore/planner_control_interface/std_srvs/automatic_planning std_srvs/srv/Trigger && break; [ "$i" != 12 ] || { echo "planner trigger failed: $LOG"; stop_stack; exit 1; }; sleep 5; done
docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; python3 /ws/envs/mare/tools/explore_check.py $SIM_S /ws/envs/mare/runs/explore_$TAG.csv"
died=$(grep -c "process has died" "$ENV_DIR/runs/explore_$TAG.log" || true)   # before the stop (SIGINT ends them all)
stop_stack
echo "plans: $(grep -c 'Planning from' "$ENV_DIR/runs/explore_$TAG.log" || true), 'not clear': $(grep -c 'not clear' "$ENV_DIR/runs/explore_$TAG.log" || true), nodes died during the run: $died"
