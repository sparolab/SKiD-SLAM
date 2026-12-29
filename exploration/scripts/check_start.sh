#!/usr/bin/env bash
# check_start.sh [--require NAME=VALUE] [RUN FOLDER]   in the container, while a Gazebo run is going (default: the newest run), about 5 minutes after its start.
# Compares what the RUNNING nodes got, and the run's effective settings, with the decided values in start_check/. Reads parameters, /proc and
# the run's files; subscribes to no topic and changes nothing. --require replaces one decided value. Exit 0: START OK.
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); root=$(cd "$here/../.." && pwd); strict=()
while [ "${1:-}" = --require ]; do strict+=("$2"); shift 2; done
R=${1:-$(cat "$(ls -t "${SKID_OUTPUTS:-/skidpp_outputs}"/LAST_RUN* 2>/dev/null | grep -v HERCULES | head -1)" 2>/dev/null)}
[ -s "$R/runtime_env.txt" ] && [ -s "$R/scene_profile_env.txt" ] || { echo "check_start.sh: no run folder '$R' (yet). Usage: check_start.sh [--require NAME=VALUE] [run folder]" >&2; exit 2; }
R=$(readlink -f "$R"); [ -s "$R/exit_reason.txt" ] && { echo "check_start.sh: the run $R is over: $(head -1 "$R/exit_reason.txt")" >&2; exit 2; }
source "${SKID_ROS_SETUP:-/opt/ros/noetic/setup.bash}"; export ROS_IP=127.0.0.1 ROS_MASTER_URI=$(sed -n 's/^ROS_MASTER_URI=//p' "$R/runtime_env.txt")
bad=0; L=$(timeout 20 rosparam list) && N=$(timeout 20 rosnode list) || { echo "check_start.sh: no ROS master at $ROS_MASTER_URI" >&2; exit 2; }
scene=$(sed -n 's/^SKID_SCENE=//p' "$R/scene_profile_env.txt"); case "$scene" in campus|mine|indoor|tunnel) P=$scene ;; *) echo "check_start.sh: no list for the scene '$scene'" >&2; exit 2 ;; esac
W=$(cat "$here/start_check/common.env" "$here/start_check/$P.env" | grep '^SKID'); for x in "${strict[@]}"; do W=$(grep -v "^${x%%=*}=" <<< "$W"; echo "$x"); done
used(){ grep "^$1=" "$R/scene_profile_env.txt" | cut -d= -f2-; }
echo "run $R, compared with scripts/start_check/common.env and $P.env"
opt(){ grep "^$1=" <<< "$W" | tail -1 | cut -d= -f2-; }; tf(){ [ "$(opt $1)" = on ] && echo true || echo false; }
is(){ [ "$2" = "$3" ] && echo "ok   $1 = $2" || { echo "FAIL $1 = '$2' (decided '$3')"; bad=1; }; }
par(){ rosparam get "$1" 2>/dev/null || echo "$2"; }; num(){ python3 -c "print(float('$1'))" 2>/dev/null || echo "$1"; }
flat(){ python3 -c "import sys,yaml; print(yaml.safe_load(sys.stdin))"; }   # a list on one line
run(){ grep -qx "$1" <<< "$N" || { echo "FAIL $1 is not running"; bad=1; }; }
for r in 1 2 3; do C=/robot$r/coop_node; G=/robot$r/gbplanner_node; run $C; run $G; run /robot$r/skid_merge; run /robot$r/skid_intra
  is "robot$r IMU model at work (written by the plugin with its first sample)" "$(par /robot$r/lio_imu_model_in_use velocities)" "$(opt SKID_IMU_MODEL)"
  for kv in no_motion_giveback:SKID_COOP_NO_MOTION_GIVEBACK no_route_giveback:SKID_ROUTE_RECHECK ignore_empty_ok:SKID_COOP_IGNORE_EMPTY_OK release_on_arrival:SKID_COOP_RELEASE_ON_ARRIVAL giveback_zone:SKID_COOP_GIVEBACK_ZONE target_spacing:SKID_COOP_TARGET_SPACING heard_only:SKID_COOP_HEARD_ONLY consumed_seen:SKID_COOP_CONSUMED_SEEN; do
    is "robot$r ${kv%:*}" "$(par $C/${kv%:*} false)" "$(tf ${kv#*:})"; done
  is "robot$r time_budget_limit" "$(num $(par $G/PlanningParams/time_budget_limit none))" "$(num $(opt SKID_GB_TIME_BUDGET_S))"
  is "robot$r planner route_recheck" "$(par $G/PlanningParams/route_recheck false)" "$(tf SKID_ROUTE_RECHECK)"
  is "robot$r planner route_no_way_at_once" "$(par $G/PlanningParams/route_no_way_at_once false)" "$(tf SKID_ROUTE_NO_WAY_AT_ONCE)"
  is "robot$r numbers its map parts and asks for lost ones" "$(par /robot$r/coop_view/ask_missing false)" "$(tf SKID_COOP_ASK_MISSING)"
  is "robot$r coop_keep_homing" "$(par $G/PlanningParams/coop_keep_homing false)" "$(tf SKID_COOP_KEEP_HOMING)"
  is "robot$r planner checks the fence" "$(par $G/PlanningParams/geofence_checking_enable false)" "$([ "$(used SKID_R${r}_NAV)" = art ] && echo true || tf SKID_SCENE_FENCE)"   # with ART always on: it reports impassable ground the same way
  # The fence itself: its node runs only with SKID_SCENE_FENCE=on and holds the polygon of the scene's file (the planner's switch above says nothing for an ART robot).
  F=/robot$r/scene_fence; is "robot$r fence given to its planner" "$(grep -qx "$F" <<< "$N" && echo "$(par $F/keep_in none | flat) by its node" || echo none)" "$([ "$(opt SKID_SCENE_FENCE)" = on ] && echo "$(python3 -c "import yaml; print(yaml.safe_load(open('$here/../envs/gazebo/$P/ros1/config/scene_fence.yaml'))['keep_in'])" 2>/dev/null) by its node" || echo none)"
  p=$(grep -m1 '"region_fence_points"' "$R/coop_cbba_robot$r.jsonl" | grep -oE '"region_fence_points": *[0-9]+' | grep -oE '[0-9]+$'); q=0; [ "$(opt SKID_COOP_REGION_FENCE)" = on ] && q=$(par $C/fence_area '[]' | python3 -c "import sys,yaml; print(len(yaml.safe_load(sys.stdin)))"); [ "$(opt SKID_COOP_REGION_FENCE)" = on ] && [ "$q" = 0 ] && q=missing
  is "robot$r corners of the auction's fence (its own log)" "${p:-0}" "$q"
  f=$(par /robot$r/fastlio/lio_odom_adapter/force_log ''); is "robot$r force log" "$([ -s "$f" ] && echo on || echo off)" "$(opt SKID_LIO_FORCE_LOG)"; done
# all robots and the relay alike: with only some of them set, these share no map, and no node fails
is 'the link relay passes numbered map parts on' "$(par /skid_link_relay/ask_missing false)" "$(tf SKID_COOP_ASK_MISSING)"
H=$(grep -oE '^/robot1/.*node/lidar_topic$' <<< "$L" | head -1); is "robot1 scan of CUTE's height map" "$(par "$H" none)" "$([ "$(opt SKID_MASK_TEAMMATES_HEIGHT)" = on ] && echo /robot1/gbplanner/height_points || echo /robot1/fastlio/points)"
A=/robot3/aerial_navigation; run $A; is 'drone rim escape' "$(par $A/rim_escape_enabled false)" "$(tf SKID_AERIAL_RIM_ESCAPE)"; is 'drone escape depth' "$(par $A/rim_escape_maximum_depth none)" 0.15; is 'drone escape by time' "$(par $A/escape_by_time_enabled false)" "$(tf SKID_AERIAL_ESCAPE_BY_TIME)"; is "the auction hears that the drone is stuck" "$(par /robot3/coop_node/stuck_word false)" "$(tf SKID_AERIAL_ESCAPE_BY_TIME)"; is 'drone planning_clearance_margin' "$(par $A/planning_clearance_margin none)" 0.0
is 'drone counts its height from the ground around it' "$(par $A/nearby_ground false)" "$(tf SKID_DRONE_NEARBY_GROUND)"
is 'drone body radius' "$(par $A/body_radius none)" 0.55; is 'drone return over its own way' "$(par /robot3/gbplanner_aerial_bridge/retreat_own_way false)" "$(tf SKID_AERIAL_RETREAT_OWN_WAY)"
[ -z "$(opt SKID_DRONE_MAX_AGL)" ] || { is 'drone highest flight above the ground' "$(num $(par $A/max_agl none))" "$(num $(opt SKID_DRONE_MAX_AGL))"; is 'drone planner upper limit' "$(num $(rosparam get /robot3/gbplanner_node/BoundedSpaceParams/Global/max_val 2>/dev/null | python3 -c 'import sys,yaml; print(yaml.safe_load(sys.stdin)[2])'))" "$(num $(opt SKID_GB_AERIAL_Z_MAX))"; }
echo "robot2 is the $(used SKID_R2_ROBOT | sed 's/anymal_/ANYmal /' | tr cd CD)"
is 'ANYmal supervisor' "$(for x in /proc/[0-9]*; do tr '\0' ' ' < $x/cmdline 2>/dev/null; echo; done | grep -aoE 'skid_tbai/(scripts/)?tbai_supervisor(_anymal_d)?\.py' | sort -u | sed 's#.*/##' | tr '\n' ' ' | sed 's/ $//')" "$([ "$(used SKID_R2_ROBOT)" = anymal_d ] && echo tbai_supervisor_anymal_d.py || echo tbai_supervisor.py)"
is 'ANYmal odometry' "$(for x in /proc/[0-9]*; do readlink $x/exe 2>/dev/null; done | grep -c bievr_lio_ros1/process_topics)" 1
p=$(for x in /proc/[0-9]*; do case "$(readlink $x/exe)" in */gzserver*) grep -o '/[^ ]*lib\(scout_ros_imu_sensor\|livox_laser_simulation\).so' $x/maps | sort -u ;; esac; done | sort -u | tr '\n' ' '); case "$p" in *livox*scout_ros_imu*) echo "ok   simulator plugins $p" ;; *) echo "FAIL simulator plugins '$p'"; bad=1 ;; esac
is 'ART ground fit' "$(grep -E '^/robot2/.*slope/fit_method$' <<< "$L" | head -1 | xargs -r rosparam get)" "$([ -n "$(grep -E '^/robot2/.*slope/fit_method$' <<< "$L")" ] && opt SKID_ART_SLOPE_FIT)"
python3 -B "$here/start_check/matcher.py" "$(opt SKID_MATCHER)" "$(opt SKID_INTRA_DESCRIPTOR)" "$(opt SKID_INTRA_REGISTRATION)" "$(opt SKID_CROSS_CONTRADICTION)" || bad=1
while IFS= read -r l; do k=${l%%=*}; w=${l#*=}; u=$(used "$k"); case "|$w|" in *"|$u|"*) echo "ok   setting $k=$u" ;; *) [ -z "$u" ] && [[ "$w" =~ ^(off|all)$ ]] && echo "ok   setting $k (not set, the same as $w)" || { echo "FAIL setting $k=$u (decided $w)"; bad=1; } ;; esac; done <<< "$W"
H=$(git -C "$root" rev-parse --short HEAD 2>/dev/null); B=$(cat "${SKID_WS:-/skidpp_ws}/BUILT_FROM" 2>/dev/null); echo "commit ${H:-unknown}${B:+, workspace built from $(cut -c1-9 <<< "$B")}$([ -z "$(git -C "$root" status --porcelain --ignore-submodules=all 2>/dev/null)" ] || echo ', WITH LOCAL CHANGES')"
[ $bad = 0 ] && echo "START OK" || { echo "START NOT AS DECIDED: see the FAIL lines. In the first two minutes some may only be early: the drone comes last"; exit 1; }
