#!/usr/bin/env bash
# Autonomous exploration on a running MARE simulation (scripts/run.sh first, with the same FLEET): one CUTE-Planner +
# FAST-LIO (+ SOLiD) stack per rover (launch/cute_mare.launch.py; rover 1 in explore, rover k in rover<k>_explore),
# PCI's initialization motion, then automatic planning for all; tools/explore_check.py records SIM_S sim seconds per
# rover (travel, farthest from start, odometry error, tilt) and the stacks are stopped.
#   scripts/explore.sh [TAG] [SIM_S=300]        ODOMETRY=fastlio (default) | solid | gt, FLEET=1..
#   -> runs/explore_TAG[_rover<k>].log (stack), .csv, summary on stdout
set -euo pipefail
source "$(dirname "$0")/env.sh"
TAG=${1:-$(date +%m%d_%H%M)}; SIM_S=${2:-300}
stop_stack() { docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[c]ute_mare.launch|[f]astlio_mapping|[s]olid_node|[g]bplanner_node|[p]ci_general_ros|[h]eight_mapping_node|[h]euristic_travel|envs/m[a]re/nodes|common/nodes/[e]levation_map|common/nodes/[f]ollower|common/nodes/[t]ravel_fill' || true"; }
call() { docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; source /ws/envs/mare/cute_ws/install/setup.bash; timeout 20 ros2 service call $1 $2" 2>/dev/null | grep -qF "success=True"; }
ROVERS=("")                              # rover 1 (the level's rover); rovers 2..FLEET: rover<k>
for k in $(seq 2 "$FLEET"); do ROVERS+=("rover$k"); done
ns_of() { [ -n "$1" ] && echo "$1_explore" || echo explore; }
log_of() { echo "explore_$TAG${1:+_$1}"; }
stop_stack; sleep 2
for r in "${ROVERS[@]}"; do
  docker exec -d "$JAZZY_CT" bash -c "{ $ROS2_ENV; source /ws/envs/mare/cute_ws/install/setup.bash; ros2 launch /ws/envs/mare/launch/cute_mare.launch.py \
    odometry:=${ODOMETRY:-fastlio} ${r:+rover:=$r} ${GBPLANNER_PREFIX:+gbplanner_prefix:=\"$GBPLANNER_PREFIX\"}; } > /ws/envs/mare/runs/$(log_of "$r").log 2>&1"
done
sleep 20
for r in "${ROVERS[@]}"; do
  ns=$(ns_of "$r"); log="$ENV_DIR/runs/$(log_of "$r").log"
  for i in $(seq 12); do call /$ns/pci_initialization_trigger planner_msgs/srv/PciInitialization && break; [ "$i" != 12 ] || { echo "$ns: init trigger failed: $log"; stop_stack; exit 1; }; sleep 5; done
done
for r in "${ROVERS[@]}"; do
  log="$ENV_DIR/runs/$(log_of "$r").log"
  for i in $(seq 90); do grep -Fq 'initMotion() - Done' "$log" && break; [ "$i" != 90 ] || { echo "init motion timed out: $log"; stop_stack; exit 1; }; sleep 2; done
done
echo "initialized ${#ROVERS[@]} rover(s); starting automatic exploration for $SIM_S sim s"
for r in "${ROVERS[@]}"; do
  ns=$(ns_of "$r")
  for i in $(seq 12); do call /$ns/planner_control_interface/std_srvs/automatic_planning std_srvs/srv/Trigger && break; [ "$i" != 12 ] || { echo "$ns: planner trigger failed"; stop_stack; exit 1; }; sleep 5; done
done
pids=()
for r in "${ROVERS[@]}"; do
  docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; python3 /ws/envs/mare/tools/explore_check.py $SIM_S /ws/envs/mare/runs/$(log_of "$r").csv $(ns_of "$r")" &
  pids+=($!)
done
wait "${pids[@]}"
for r in "${ROVERS[@]}"; do   # before the stop (SIGINT ends every node)
  log="$ENV_DIR/runs/$(log_of "$r").log"
  echo "$(ns_of "$r"): 'not clear' $(grep -c 'not clear' "$log" || true), nodes died during the run: $(grep -c 'process has died' "$log" || true)"
done
stop_stack
