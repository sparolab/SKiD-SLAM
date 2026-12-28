#!/usr/bin/env bash
# Autonomous exploration on a running MarsLab simulation (scripts/run.sh first, with the same fleet): one planner
# stack per rover (launch/cute_marslab.launch.py; rover in no namespace with fleet 1,
# else <rover>_explore), PCI's initialization motion (CUTE), then automatic planning for all;
# ../../../sharp/fleet/tools/explore_check.py records SIM_S sim seconds per rover (travel, farthest from start, odometry
# error, tilt) and the stacks are stopped (MarsLab keeps running; scripts/stop.sh stops it).
#   scripts/explore.sh [TAG] [SIM_S]   options from config/run.yaml (CONFIG=<file>, or FLEET=3 PLANNER=... ODOMETRY=...):
#   robot, fleet, fleet_robots, planner (cute), travel (heuristic | gsat), odometry
#   (fastlio | solid | gt), sim_s; skid=1 (fleet > 1): SKiD-SLAM map fusion over the rovers
#   (../../../sharp/fleet/launch/skid_fleet.launch.py, reads each rover's FAST-LIO + SOLiD) -> runs/explore_TAG_skid.log,
#   keyframes and ground truth in runs/skid_TAG/, fused keyframes vs ground truth printed at the end
#   mission=rocks (fleet > 1): the first robot explores, the others look at the unseen sides of its rocks
#   (../../../sharp/fleet/nodes/rock_alloc.py) -> runs/alloc_TAG_<rover>.jsonl; sets rocks=1 and skid=1 and optimises all robots'
#   keyframes in one graph (nodes/team_graph.py) -> runs/team_graph_TAG.jsonl
#   rocks=1: runs/rocks_TAG_<rover>.json (../../../sharp/fleet/nodes/rock_map.py)
#   -> runs/explore_TAG_<rover>.log (stack), .csv, runs/explore_TAG_config.yaml (options used), summary on stdout
set -euo pipefail
source "$(dirname "$0")/env.sh"
cd "$WS"
TAG=${1:-$(date +%m%d_%H%M)}; SIM_S=${2:-$SIM_S}
case "$MISSION" in
  explore) ;;
  rocks) [ "$FLEET" -gt 1 ] || { echo "mission=rocks needs a fleet: one robot explores, the others look at its rocks" >&2; exit 2; }
         [ "$ODOMETRY" != gt ] || { echo "mission=rocks needs the map fusion, so not odometry=gt" >&2; exit 2; }
         export ROCKS=1 SKID=1 ;;
  *) echo "mission must be explore or rocks" >&2; exit 2 ;;
esac
python3 "$ENV_DIR/../../../sharp/fleet/config.py" dump "$ENV_DIR" "$ENV_DIR/runs/explore_${TAG}_config.yaml"   # the options used
M=/ws/exploration/envs/isaac_sim/marslab
case "$TRAVEL" in heuristic|gsat) ;; *) echo "travel must be heuristic or gsat" >&2; exit 2 ;; esac
[[ $TRAVEL == heuristic || $PLANNER == cute ]] || { echo "travel=$TRAVEL needs planner=cute" >&2; exit 2; }
docker exec "$JAZZY_CT" test -r "$PLANNER_WS/install/setup.bash" ||
    { echo "The $PLANNER workspace has not been built: ACCEPT_EULA=Y scripts/setup.sh" >&2; exit 1; }
docker exec "$ISAAC_CT" pgrep -f "$SIM_PROCESS" >/dev/null || { echo "MarsLab is not running: scripts/run.sh" >&2; exit 1; }
case "$FLEET" in 1) ROVERS=(rover) ;; 2) ROVERS=(rover rover2) ;; 3) ROVERS=(rover rover2 rover3) ;; *) exit 2 ;; esac
J=(docker exec --user "$(id -u):$(id -g)" --env "HOME=$M/runs/home-$(id -u)/jazzy" "$JAZZY_CT")
JD=(docker exec -d --user "$(id -u):$(id -g)" --env "HOME=$M/runs/home-$(id -u)/jazzy" "$JAZZY_CT")   # detached
ns_of() { [ "$FLEET" = 1 ] && echo "" || echo "$1_explore"; }
log_of() { echo "explore_${TAG}_$1"; }
stop_stack() {   # every stack node (SKiD-SLAM first: it writes its keyframes on SIGINT); MarsLab keeps running
  docker exec -i "$JAZZY_CT" bash -s <<'IN'
if pgrep -f "skid_slam_[m]apFusion" >/dev/null; then
    pkill -INT -f "skid_slam_[f]astlioKeyframes"; pkill -INT -f "skid_slam_[m]apFusion"
    for i in $(seq 1 20); do pgrep -f "skid_slam_[m]apFusion" >/dev/null || break; sleep 1; done
fi
P="ros2 launch gbplanner_node pci_general_ros_node height_mapping_node heuristic_travel fastlio_mapping solid_node skid_slam_ nodes/imu_reliable.py nodes/marslab_adapter.py nodes/elevation_map.py nodes/follower.py nodes/lidar_rt.py nodes/gsat_cloud.py nodes/gsat_travel.py nodes/travel_fill.py nodes/rock_map.py nodes/rock_alloc.py nodes/goto.py nodes/team_graph.py nodes/drive_route.py tools/stall_record.py"
for p in $P; do pkill -f "$p"; done; sleep 3; for p in $P; do pkill -9 -f "$p"; done
IN
}
call() { "${J[@]}" bash -c "$ROS2_ENV && timeout -s INT -k 3 ${3:-20} ros2 service call $1 $2" 2>/dev/null | grep -qF "success=True"; }
EXPLORERS=("${ROVERS[@]}"); [ "$MISSION" != rocks ] || EXPLORERS=("${ROVERS[0]}")   # who has a planner
if [ -n "$ROVER_ROUTE" ]; then
  EXPLORERS=(); [ -f "$ROVER_ROUTE" ] || { echo "no route file $ROVER_ROUTE (relative to this environment's folder)" >&2; exit 2; }
  ROVER_ROUTE=$M/$ROVER_ROUTE
fi
stop_stack >/dev/null 2>&1 || true
for k in "${!ROVERS[@]}"; do
  r=${ROVERS[$k]}; ns=$(ns_of "$r"); rm -f "runs/$(log_of "$r").log" "runs/rocks_${TAG}_$r.json" "runs/alloc_${TAG}_$r.jsonl"
  extra=''; [[ $PLANNER != cute ]] || extra="travel:=$TRAVEL"
  [ "$ROCKS" != 1 ] || extra+=" rocks:=$M/runs/rocks_${TAG}_$r.json"   # rocks found while exploring
  [ "$MISSION" != rocks ] || extra+=" fusion:=robot$k team:=$(for m in "${!ROVERS[@]}"; do [ "$m" = 0 ] || echo -n ,; echo -n "robot$m=/$(ns_of "${ROVERS[$m]}")/$SKID_ODOM"; done)"
  [ -z "$ROVER_ROUTE" ] || [ "$k" -gt 0 ] || extra+=" role:=route route:=$ROVER_ROUTE"
  if [ "$MISSION" = rocks ] && [ "$k" -gt 0 ]; then
    mates=$(for m in "${!ROVERS[@]}"; do [ "$m" = 0 ] || [ "$m" = "$k" ] || echo -n "/$(ns_of "${ROVERS[$m]}"),"; done)
    extra+=" role:=inspect leader:=/$(ns_of "${ROVERS[0]}") skid_odom:=$SKID_ODOM mission_s:=$MISSION_S alloc_method:=$ALLOC_METHOD alloc_log:=$M/runs/alloc_${TAG}_$r.jsonl"
    [ -z "$mates" ] || extra+=" mates:=${mates%,}"
  fi
  "${JD[@]}" bash -c "{ $ROS2_ENV && ros2 launch '$PLANNER_LAUNCH' robot:=${ROBOTS[$k]} odometry:=$ODOMETRY rover:=$r ${ns:+ns:=$ns} \
    scene:=$SCENE $extra; } 2>&1 | head -c 200000000 > $M/runs/$(log_of "$r").log"
  # saves the planner's maps if the rover gets stuck: runs/explore_TAG_<rover>_stall<k>.npz (tools/stall_show.py)
  [[ $extra == *role:=* ]] || "${JD[@]}" bash -c "$ROS2_ENV; python3 $M/tools/stall_record.py $M/runs/$(log_of "$r") ${ns:-.} > $M/runs/$(log_of "$r")_stall.log 2>&1"
done
sleep 20
if [ "$SKID" = 1 ] && [ "$FLEET" -gt 1 ]; then   # robot0 (the first rover) anchors the fused map
  graph=; rm -f "runs/team_graph_$TAG.jsonl"; [ "$MISSION" != rocks ] || graph="team_graph:=$M/runs/team_graph_$TAG.jsonl"
  odom_ns=$(for r in "${ROVERS[@]}"; do echo -n "/$(ns_of "$r"),"; done)
  params=$("${J[@]}" bash -c "for b in ${ROBOTS[*]}; do python3 /ws/exploration/sharp/fleet/config.py file $M \$b skid/marslab.yaml; done" | paste -sd,)
  "${JD[@]}" bash -c "{ $ROS2_ENV; ros2 launch /ws/exploration/sharp/fleet/launch/skid_fleet.launch.py odom_ns:=${odom_ns%,} \
    params:=$params odom:=$SKID_ODOM save_dir:=$M/runs/skid_$TAG $graph; } \
    > $M/runs/explore_${TAG}_skid.log 2>&1"
  gt_topics=$(for r in "${ROVERS[@]}"; do echo -n "/$r/$ROBOT_EVAL_GT_TOPIC "; done)   # ground truth for the evaluation at the end
  "${JD[@]}" bash -c "$ROS2_ENV; python3 /ws/exploration/sharp/fleet/tools/gt_record.py $M/runs/skid_$TAG $gt_topics > /dev/null 2>&1"
fi
# kReal does not run PCI's init_motion automatically; CUTE needs it to observe the ground in the lidar's blind spot.
# The call returns when the motion is done (tens of seconds on a slope, minutes with a slow robot or simulation).
if [[ $PLANNER == cute ]]; then
  for r in "${EXPLORERS[@]}"; do
    ns=$(ns_of "$r"); log="runs/$(log_of "$r").log"
    for i in $(seq 12); do call "${ns:+/$ns}/pci_initialization_trigger" planner_msgs/srv/PciInitialization 400 && break
      [ "$i" != 12 ] || { echo "$r: init trigger failed: $log"; stop_stack; exit 1; }; sleep 5; done
  done
  for r in "${EXPLORERS[@]}"; do
    log="runs/$(log_of "$r").log"
    for i in $(seq 200); do grep -Fq 'initMotion() - Done' "$log" && break; [ "$i" != 200 ] || { echo "init motion timed out: $log"; stop_stack; exit 1; }; sleep 2; done
  done
fi
echo "initialized ${#EXPLORERS[@]} rover(s); starting automatic exploration for $SIM_S sim s"
for r in "${EXPLORERS[@]}"; do
  ns=$(ns_of "$r")
  # the reply can time out under load although PCI switched to auto mode: its log decides then
  for i in $(seq 12); do { call "${ns:+/$ns}/planner_control_interface/std_srvs/automatic_planning" std_srvs/srv/Trigger ||
      grep -q "Switch to auto mode" "runs/$(log_of "$r").log"; } && break
    [ "$i" != 12 ] || { echo "$r: planner trigger failed"; stop_stack; exit 1; }; sleep 5; done
done
if [ -n "$ROVER_ROUTE" ]; then   # robot 1 drives a recorded route
  ns=$(ns_of "${ROVERS[0]}")
  "${J[@]}" bash -c "$ROS2_ENV && timeout 60 ros2 topic pub -w 1 -t 3 ${ns:+/$ns}/route_start std_msgs/msg/Empty > /dev/null"
  "${J[@]}" bash -c "$ROS2_ENV && timeout 120 ros2 topic echo --once ${ns:+/$ns}/route_state std_msgs/msg/String > /dev/null" ||
    { echo "the route did not start: runs/$(log_of "${ROVERS[0]}").log"; stop_stack; exit 1; }
fi
[ "$FLEET" != 1 ] || echo "scripts/rviz.sh shows the stack"
pids=()
for r in "${ROVERS[@]}"; do
  ns=$(ns_of "$r")
  "${J[@]}" bash -c "$ROS2_ENV; python3 /ws/exploration/sharp/fleet/tools/explore_check.py $SIM_S $M/runs/$(log_of "$r").csv ${ns:-.}" \
    | sed -u "s/^rover /$r /" &
  pids+=($!)
done
wait "${pids[@]}"
for r in "${ROVERS[@]}"; do   # before the stop (SIGINT ends every node)
  log="runs/$(log_of "$r").log"
  stalls=$(ls runs/$(log_of "$r")_stall*.npz 2>/dev/null | tr '\n' ' ') && [ -n "$stalls" ] && echo "$r: planner stalled, maps saved: $stalls"
  echo "$r: 'not clear' $(grep -c 'not clear' "$log" || true), nodes died during the run: $(grep -c 'process has died' "$log" || true)"
done
stop_stack >/dev/null 2>&1 || true
if [ "$SKID" = 1 ] && [ "$FLEET" -gt 1 ]; then   # keyframes are written on shutdown; then fused vs ground truth
  docker exec "$JAZZY_CT" bash -c "pkill -INT -f [g]t_record.py" || true; sleep 10
  echo "SKiD-SLAM: $ENV_DIR/runs/skid_$TAG ($(grep -c 'frame transform' "runs/explore_${TAG}_skid.log" || true) fused transforms)"
  # lever: the estimator body in the ground-truth body (config/robots/$ROBOT.yaml, eval)
  "${J[@]}" bash -c "python3 /ws/exploration/sharp/fleet/tools/eval_fused.py $M/runs/skid_$TAG \
    $(for k in $(seq 0 $((FLEET - 1))); do echo -n "$M/runs/skid_$TAG/gt_$k.txt "; done) --lever ${ROBOT_EVAL_LEVER// /,}" || true
fi
