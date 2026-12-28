#!/usr/bin/env bash
# Autonomous exploration on a running MARE simulation (scripts/run.sh first, with the same FLEET): one CUTE-Planner +
# FAST-LIO (+ SOLiD) stack per rover (launch/cute_mare.launch.py; rover 1 in explore, rover k in rover<k>_explore),
# PCI's initialization motion, then automatic planning for all; sharp/fleet/tools/explore_check.py records SIM_S sim seconds per
# rover (travel, farthest from start, odometry error, tilt) and the stacks are stopped.
#   scripts/explore.sh [TAG] [SIM_S]   options from config/run.yaml (CONFIG=<file>, or FLEET=3 PLANNER=... ODOMETRY=...):
#   robot, fleet, planner (cute | gbplanner: the same planner with CUTE off), odometry (fastlio | solid | gt), sim_s;
#   skid=1 (fleet > 1): SKiD-SLAM map fusion over the rovers (sharp/fleet/launch/skid_fleet.launch.py, reads each
#   rover's FAST-LIO + SOLiD) -> runs/explore_TAG_skid.log, keyframe poses in runs/skid_TAG/ when the stacks stop
#   mission=rocks (fleet > 1; sets rocks=1 and skid=1): robot 1 explores and registers rocks, the others walk to view points beside them
#   (sharp/fleet/nodes/goto.py, rock_alloc.py) -> runs/rocks_TAG[_rover<k>].json, runs/alloc_TAG_rover<k>.jsonl, runs/team_graph_TAG.jsonl; rocks=1: only the rock map
#   -> runs/explore_TAG[_rover<k>].log (stack), .csv, summary on stdout
set -euo pipefail
source "$(dirname "$0")/env.sh"
TAG=${1:-$(date +%m%d_%H%M)}; SIM_S=${2:-$SIM_S}
case "$MISSION" in
  explore) ;;
  rocks) { [ "$FLEET" -gt 1 ] && [ "$ODOMETRY" != gt ]; } || { echo "mission=rocks needs a fleet and the map fusion (not odometry=gt)" >&2; exit 2; }
         export ROCKS=1 SKID=1 ;;
  *) echo "mission must be explore or rocks" >&2; exit 2 ;;
esac
python3 "$ENV_DIR/../../../sharp/fleet/config.py" dump "$ENV_DIR" "$ENV_DIR/runs/explore_${TAG}_config.yaml"   # the options used
stop_stack() { docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[g]t_record.py|[s]kid_fleet.launch|[c]ute_mare.launch|[f]astlio_mapping|[s]olid_node|[g]bplanner_node|[p]ci_general_ros|[h]eight_mapping_node|[h]euristic_travel|fleet/nodes/[e]levation_map|fleet/nodes/[f]ollower|fleet/nodes/[t]ravel_fill|fleet/nodes/[g]oto|fleet/nodes/[r]ock_|[t]eam_graph.py|fleet/nodes/[d]rive_route' || true"; }
call() { docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; source /ws/exploration/envs/unreal/mare/cute_ws/install/setup.bash; timeout -s INT -k 3 ${3:-20} ros2 service call $1 $2" 2>/dev/null | grep -qF "success=True"; }
ROVERS=("")                              # rover 1 (the level's rover); rovers 2..FLEET: rover<k>
for k in $(seq 2 "$FLEET"); do ROVERS+=("rover$k"); done
ns_of() { [ -n "$1" ] && echo "$1_explore" || echo explore; }
log_of() { echo "explore_$TAG${1:+_$1}"; }
robot_of() { local k=${1#rover}; echo "${MEMBERS[${k:-1}-1]}"; }   # rover -> its robot file
# The fusion takes the odometry the robots drive on. solid_node's own stops for the time of a loop check (2-37 s): with
# fastlio it would only cost CPU in a fleet, so it is not started; SKiD-SLAM closes the loops between the robots.
SKID_ODOM=solid/odometry; SOLID=""; [ "$ODOMETRY" = fastlio ] && [ "$FLEET" -gt 1 ] && { SKID_ODOM=fastlio/odometry; SOLID="solid:=false"; }
inspects() { [ "$MISSION" = rocks ] && [ -n "$1" ]; }     # robot 1 explores, the others inspect
EXPLORERS=(); for r in "${ROVERS[@]}"; do inspects "$r" || EXPLORERS+=("$r"); done
if [ -n "$ROVER_ROUTE" ]; then                            # robot 1 drives a recorded route: no planner to call
  [ "$MISSION" = rocks ] && [ -f "$ENV_DIR/$ROVER_ROUTE" ] || { echo "rover_route needs mission=rocks and a file relative to $ENV_DIR" >&2; exit 2; }
  EXPLORERS=()
fi
rock_args() {   # rover
  local runs=/ws/exploration/envs/unreal/mare/runs m mates=""
  if [ "$ROCKS" = 1 ]; then echo -n "rocks:=$runs/rocks_$TAG${1:+_$1}.json "; fi
  if [ "$MISSION" = rocks ]; then      # the team graph tells the rock maps where the other robots are
    local team="" k; for k in "${!ROVERS[@]}"; do m=${ROVERS[$k]}; team+=",robot$k=${m:+/$m}/$SKID_ODOM"; done; echo -n "team:=${team#,} "
  fi
  [ -n "$1" ] || [ -z "$ROVER_ROUTE" ] || echo -n "role:=route route:=/ws/exploration/envs/unreal/mare/$ROVER_ROUTE "
  inspects "$1" || return 0
  for m in "${ROVERS[@]:1}"; do [ "$m" = "$1" ] || mates+=",/$(ns_of "$m")"; done
  echo -n "role:=inspect alloc_method:=$ALLOC_METHOD mission_s:=$MISSION_S lead:=${MEMBERS[0]} skid_odom:=$SKID_ODOM alloc_log:=$runs/alloc_${TAG}_$1.jsonl ${mates:+mates:=${mates#,}}"
}
LOW=0; [ "$FLEET" -gt 1 ] && LOW=10        # one machine for all stacks: FAST-LIO and the followers first, then maps and planners
launch_stack() {   # rover
  docker exec -d "$JAZZY_CT" bash -c "{ $ROS2_ENV; source /ws/exploration/envs/unreal/mare/cute_ws/install/setup.bash; ros2 launch /ws/exploration/envs/unreal/mare/launch/cute_mare.launch.py \\
    robot:=$(robot_of "$1") odometry:=$ODOMETRY planner:=$PLANNER $SOLID mapping_nice:=$LOW $(rock_args "$1") ${1:+rover:=$1} ${GBPLANNER_PREFIX:+gbplanner_prefix:=\\"$GBPLANNER_PREFIX\\"}; } >> /ws/exploration/envs/unreal/mare/runs/$(log_of "$1").log 2>&1"
}
# Stop one robot's stack and wait for its end. Robot 1's launch is the one without rover:=.
launches() { docker exec "$JAZZY_CT" pgrep -af "[c]ute_mare.launch.py" | { if [ -n "$1" ]; then grep -E "rover:=$1( |\$)"; else grep -v " rover:="; fi; } | cut -d' ' -f1; }
stop_one() {   # rover
  local p
  for i in $(seq 20); do
    p=$(launches "$1") || true; [ -n "$p" ] || return 0
    [ $((i % 10)) != 1 ] || docker exec "$JAZZY_CT" kill -INT $p || true
    sleep 2
  done
  echo "$(ns_of "$1"): the old stack does not stop" >&2; return 1
}
map_ok() { docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; timeout -s INT -k 3 25 ros2 topic echo --once /$(ns_of "$1")/elevation_map --field info.resolution" 2>/dev/null | grep -q "[0-9]"; }
stop_stack; sleep 2
# Stacks start 15 s apart: about 30 nodes at once left an elevation_map node silent in rmw_zenoh's start-up, and that
# rover's planner then never got a map (seen once with three rovers).
for r in "${ROVERS[@]}"; do rm -f "$ENV_DIR/runs/$(log_of "$r").log" "$ENV_DIR/runs/rocks_$TAG${r:+_$r}.json" "$ENV_DIR/runs/alloc_${TAG}_$r.jsonl"; launch_stack "$r"; sleep 15; done
# The first map needs odometry and a few scans: up to ~200 s of wall time (fleets in slow simulators run at a real-time
# factor of ~0.3), checked every <= 25 s.
wait_map() { for _ in $(seq 8); do map_ok "$1" && return 0; done; return 1; }
for r in "${ROVERS[@]}"; do
  [ -n "$r" ] || [ -z "$ROVER_ROUTE" ] || continue
  wait_map "$r" && continue
  echo "$(ns_of "$r"): no elevation map; restarting that stack"
  stop_one "$r" || { stop_stack; exit 1; }
  sleep 5; launch_stack "$r"
  wait_map "$r" || { echo "$(ns_of "$r"): still no elevation map: $ENV_DIR/runs/$(log_of "$r").log"; stop_stack; exit 1; }
done
if [ "${SKID:-0}" = 1 ] && [ "$FLEET" -gt 1 ]; then   # robot0 (rover 1) anchors the fused map; nice: matching takes 2 cores per robot and may lag, the simulator and FAST-LIO not
  odom_ns=$(for r in "${ROVERS[@]}"; do p=${r:+/$r}; echo -n "${p:-.},"; done)
  params=$(for r in "${ROVERS[@]}"; do docker exec "$JAZZY_CT" python3 /ws/exploration/sharp/fleet/config.py file \
    /ws/exploration/envs/unreal/mare "$(robot_of "$r")" skid/mare.yaml; done | paste -sd,)   # one file per robot
  team=""; rm -f "$ENV_DIR/runs/team_graph_$TAG.jsonl"      # mission=rocks: one pose graph over all robots
  [ "$MISSION" != rocks ] || team="team_graph:=/ws/exploration/envs/unreal/mare/runs/team_graph_$TAG.jsonl"
  docker exec -d "$JAZZY_CT" bash -c "{ $ROS2_ENV; source /ws/exploration/envs/unreal/mare/skid_ws/install/setup.bash; nice -n 15 ros2 launch /ws/exploration/sharp/fleet/launch/skid_fleet.launch.py \\
    odom_ns:=${odom_ns%,} odom:=$SKID_ODOM params:=$params save_dir:=/ws/exploration/envs/unreal/mare/runs/skid_$TAG $team; } > /ws/exploration/envs/unreal/mare/runs/explore_${TAG}_skid.log 2>&1"
  gt_topics=$(for r in "${ROVERS[@]}"; do echo -n "${r:+/$r}/$ROBOT_EVAL_GT_TOPIC "; done)   # ground truth for the evaluation at the end
  docker exec -d "$JAZZY_CT" bash -c "$ROS2_ENV; python3 /ws/exploration/sharp/fleet/tools/gt_record.py /ws/exploration/envs/unreal/mare/runs/skid_$TAG $gt_topics > /dev/null 2>&1"
fi
for r in "${EXPLORERS[@]}"; do
  ns=$(ns_of "$r"); log="$ENV_DIR/runs/$(log_of "$r").log"
  for i in $(seq 12); do call /$ns/pci_initialization_trigger planner_msgs/srv/PciInitialization 120 && break; [ "$i" != 12 ] || { echo "$ns: init trigger failed: $log"; stop_stack; exit 1; }; sleep 5; done
done
for r in "${EXPLORERS[@]}"; do
  log="$ENV_DIR/runs/$(log_of "$r").log"
  for i in $(seq 90); do grep -Fq 'initMotion() - Done' "$log" && break; [ "$i" != 90 ] || { echo "init motion timed out: $log"; stop_stack; exit 1; }; sleep 2; done
done
echo "initialized ${#EXPLORERS[@]} rover(s); starting automatic exploration for $SIM_S sim s"
for r in "${EXPLORERS[@]}"; do
  ns=$(ns_of "$r")
  for i in $(seq 12); do call /$ns/planner_control_interface/std_srvs/automatic_planning std_srvs/srv/Trigger && break; [ "$i" != 12 ] || { echo "$ns: planner trigger failed"; stop_stack; exit 1; }; sleep 5; done
done
if [ -n "$ROVER_ROUTE" ]; then
  docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; timeout 60 ros2 topic pub -w 1 -t 3 /explore/route_start std_msgs/msg/Empty > /dev/null"
  # Not from the log: ros2 launch writes it in large blocks, so a line can come a minute late.
  docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; timeout 90 ros2 topic echo --once /explore/route_state std_msgs/msg/String > /dev/null" ||
    { echo "the route did not start: $ENV_DIR/runs/$(log_of "").log"; stop_stack; exit 1; }
fi
pids=()
for r in "${ROVERS[@]}"; do
  docker exec "$JAZZY_CT" bash -c "$ROS2_ENV; python3 /ws/exploration/sharp/fleet/tools/explore_check.py $SIM_S /ws/exploration/envs/unreal/mare/runs/$(log_of "$r").csv $(ns_of "$r")" &
  pids+=($!)
done
wait "${pids[@]}" || echo "a checker ended with an error" >&2     # the stacks still have to stop, and the fusion to be scored
for r in "${ROVERS[@]}"; do   # before the stop (SIGINT ends every node)
  log="$ENV_DIR/runs/$(log_of "$r").log"
  echo "$(ns_of "$r"): 'not clear' $(grep -c 'not clear' "$log" || true), nodes died during the run: $(grep -c 'process has died' "$log" || true)"
done
stop_stack
if [ "${SKID:-0}" = 1 ] && [ "$FLEET" -gt 1 ]; then   # keyframes are written on shutdown; then fused vs ground truth
  docker exec "$JAZZY_CT" bash -c "pkill -INT -f [g]t_record.py" || true; sleep 20
  echo "SKiD-SLAM: $ENV_DIR/runs/skid_$TAG ($(grep -c 'frame transform' "$ENV_DIR/runs/explore_${TAG}_skid.log" || true) fused transforms)"
  # lever: the estimator body in the ground-truth body (config/robots/$ROBOT.yaml, eval)
  docker exec "$JAZZY_CT" bash -c "python3 /ws/exploration/sharp/fleet/tools/eval_fused.py /ws/exploration/envs/unreal/mare/runs/skid_$TAG \
    $(for k in $(seq 0 $((FLEET - 1))); do echo -n "/ws/exploration/envs/unreal/mare/runs/skid_$TAG/gt_$k.txt "; done) --lever=${ROBOT_EVAL_LEVER// /,}" || true
fi
