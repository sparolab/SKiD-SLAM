#!/usr/bin/env bash
# check_start.sh [--require NAME=VALUE] [RUN FOLDER]   in the container, while a run is going, about 5 minutes after its start: Gazebo scenes, town and city.
# Without a folder: the newest run whose nodes answer here (town and city have a container of their own, perhaps with the same output folder).
# Compares what the RUNNING nodes got, and the run's effective settings, with the decided values in run/start_check/. Reads parameters, /proc and
# the run's files; subscribes to no topic and changes nothing. --require replaces one decided value. Exit 0: START OK.
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); root=$(cd "$here/../.." && pwd); strict=()
while [ "${1:-}" = --require ]; do [ $# -gt 1 ] || { echo "check_start.sh: --require needs NAME=VALUE behind it" >&2; exit 2; }; strict+=("$2"); shift 2; done
source "${SKID_ROS_SETUP:-/opt/ros/noetic/setup.bash}"; export ROS_IP=127.0.0.1
master(){ sed -n 's/^ROS_MASTER_URI=//p' "$1/runtime_env.txt" 2>/dev/null; }
newest=$(ls -t "${SKID_OUTPUTS:-/skidpp_outputs}"/LAST_RUN* 2>/dev/null); R=${1:-}
[ -n "$R" ] || for f in $newest; do r=$(cat "$f"); [ -s "$r/runtime_env.txt" ] && [ ! -s "$r/exit_reason.txt" ] || continue
  l=$(ROS_MASTER_URI=$(master "$r") timeout 20 rosparam get /robot1/coop_node/log_dir 2>/dev/null); [ -n "$l" ] && [ "$l" -ef "$r" ] && { R=$r; break; }; done
[ -n "$R" ] || R=$(cat "$(head -1 <<< "$newest")" 2>/dev/null)
[ -s "$R/runtime_env.txt" ] && [ -s "$R/scene_profile_env.txt" ] || { echo "check_start.sh: no run folder '$R' (yet). Usage: check_start.sh [--require NAME=VALUE] [run folder]" >&2; exit 2; }
R=$(readlink -f "$R"); [ -s "$R/exit_reason.txt" ] && { echo "check_start.sh: the run $R is over: $(head -1 "$R/exit_reason.txt")" >&2; exit 2; }
export ROS_MASTER_URI=$(master "$R")
bad=0; L=$(timeout 20 rosparam list) && N=$(timeout 20 rosnode list) || { echo "check_start.sh: no ROS master at $ROS_MASTER_URI" >&2; exit 2; }
scene=$(sed -n 's/^SKID_SCENE=//p' "$R/scene_profile_env.txt"); P=${scene#hercules_}; E=$here/../envs
case "$scene" in campus|mine|indoor|tunnel) sim=gazebo ;; hercules_town|hercules_city) sim=hercules ;; *) echo "check_start.sh: no list for the scene '$scene'" >&2; exit 2 ;; esac
# a line of the scene's list replaces the common one
W=$(awk -F= '/^(SKID|HERCULES)_/ { if (!($1 in v)) o[++n] = $1; v[$1] = $0 } END { for (i = 1; i <= n; i++) print v[o[i]] }' "$here/run/start_check/common.env" "$here/run/start_check/$P.env")
# run_scene.sh hands the word off on as 0 for SKID_MEET_DIRECT_RETRY_S, so that is what a run without it has in its settings
for x in "${strict[@]}"; do [ "$x" != SKID_MEET_DIRECT_RETRY_S=off ] || x=SKID_MEET_DIRECT_RETRY_S=0; W=$(grep -v "^${x%%=*}=" <<< "$W"; echo "$x"); done
used(){ grep "^$1=" "$R/scene_profile_env.txt" | cut -d= -f2-; }
echo "run $R, compared with scripts/run/start_check/common.env and $P.env"
opt(){ grep "^$1=" <<< "$W" | tail -1 | cut -d= -f2-; }; tf(){ [ "$(opt $1)" = on ] && echo true || echo false; }
is(){ [ "$2" = "$3" ] && echo "ok   $1 = $2" || { echo "FAIL $1 = '$2' (decided '$3')"; bad=1; }; }
par(){ rosparam get "$1" 2>/dev/null || echo "$2"; }; num(){ python3 -c "print(float('$1'))" 2>/dev/null || echo "$1"; }
flat(){ python3 -c "import sys,yaml; print(yaml.safe_load(sys.stdin))"; }   # a list on one line
run(){ grep -qx "$1" <<< "$N" || { echo "FAIL $1 is not running"; bad=1; }; }; node(){ grep -qx "$1" <<< "$N" && echo on || echo off; }
for r in 1 2 3; do C=/robot$r/coop_node; G=/robot$r/gbplanner_node; run $C; run $G; run /robot$r/skid_merge; run /robot$r/skid_intra
  [ $sim = hercules ] || is "robot$r IMU model at work (written by the plugin with its first sample)" "$(par /robot$r/lio_imu_model_in_use velocities)" "$(opt SKID_IMU_MODEL)"
  for kv in no_motion_giveback:SKID_COOP_NO_MOTION_GIVEBACK no_route_giveback:SKID_ROUTE_RECHECK ignore_empty_ok:SKID_COOP_IGNORE_EMPTY_OK release_on_arrival:SKID_COOP_RELEASE_ON_ARRIVAL giveback_zone:SKID_COOP_GIVEBACK_ZONE target_spacing:SKID_COOP_TARGET_SPACING heard_only:SKID_COOP_HEARD_ONLY consumed_seen:SKID_COOP_CONSUMED_SEEN; do
    is "robot$r ${kv%:*}" "$(par $C/${kv%:*} false)" "$(tf ${kv#*:})"; done
  is "robot$r time_budget_limit" "$(num $(par $G/PlanningParams/time_budget_limit none))" "$(num $(opt SKID_GB_TIME_BUDGET_S))"
  is "robot$r planner route_recheck" "$(par $G/PlanningParams/route_recheck false)" "$(tf SKID_ROUTE_RECHECK)"
  is "robot$r planner route_no_way_at_once" "$(par $G/PlanningParams/route_no_way_at_once false)" "$(tf SKID_ROUTE_NO_WAY_AT_ONCE)"
  is "robot$r numbers its map parts and asks for lost ones" "$(par /robot$r/coop_view/ask_missing false)" "$(tf SKID_COOP_ASK_MISSING)"
  is "robot$r coop_keep_homing" "$(par $G/PlanningParams/coop_keep_homing false)" "$(tf SKID_COOP_KEEP_HOMING)"
  is "robot$r planner checks the fence" "$(par $G/PlanningParams/geofence_checking_enable false)" "$([ "$(used SKID_R${r}_NAV)" = art ] && echo true || tf SKID_SCENE_FENCE)"   # with ART always on: it reports impassable ground the same way
  # The fence itself: its node runs only with SKID_SCENE_FENCE=on and holds the polygon of the scene's file (the planner's switch above says nothing for an ART robot).
  # In HERCULES only the drone has it: the border stops the others.
  F=/robot$r/scene_fence; file=$E/gazebo/ros1/config/scene_fence.yaml; w=none; [ $sim = gazebo ] || file=$E/hercules/ros1/config/fence_$P.yaml
  [ "$(opt SKID_SCENE_FENCE)" != on ] || [ $sim$r = hercules1 ] || [ $sim$r = hercules2 ] || w="$(python3 -c "import yaml; print(yaml.safe_load(open('$file'))['keep_in'])" 2>/dev/null) by its node"
  is "robot$r fence given to its planner" "$([ "$(node $F)" = on ] && echo "$(par $F/keep_in none | flat) by its node" || echo none)" "$w"
  p=$(grep -m1 '"region_fence_points"' "$R/coop_cbba_robot$r.jsonl" | grep -oE '"region_fence_points": *[0-9]+' | grep -oE '[0-9]+$'); q=0; [ "$(opt SKID_COOP_REGION_FENCE)" = on ] && q=$(par $C/fence_area '[]' | python3 -c "import sys,yaml; print(len(yaml.safe_load(sys.stdin)))"); [ "$(opt SKID_COOP_REGION_FENCE)" = on ] && [ "$q" = 0 ] && q=missing
  is "robot$r corners of the auction's fence (its own log)" "${p:-0}" "$q"
  f=$(par /robot$r/fastlio/lio_odom_adapter/force_log ''); is "robot$r force log" "$([ -s "$f" ] && echo on || echo off)" "$(opt SKID_LIO_FORCE_LOG)"; done
# all robots and the relay alike: with only some of them set, these share no map, and no node fails
is 'the link relay passes numbered map parts on' "$(par /skid_link_relay/ask_missing false)" "$(tf SKID_COOP_ASK_MISSING)"
H=$(grep -oE '^/robot1/.*node/lidar_topic$' <<< "$L" | head -1); is "robot1 scan of CUTE's height map" "$(par "$H" none)" "$([ "$(opt SKID_MASK_TEAMMATES_HEIGHT)" = on ] && echo /robot1/gbplanner/height_points || echo /robot1/fastlio/points)"
# The functions that every scene has, each on the robot it is for: the body options on the one the local planner drives (robot2 drives with ART), looking first
# and the start turn only behind a LiDAR that looks forward only (the ANYmal's Avia; the Go2 sees all round)
body(){ local v; v=$(opt $1); case "$v" in ''|off) echo -1.0 ;; *) num "$v" ;; esac; }; [ "$(used SKID_R2_LIDAR)" = avia ] && ahead=on || ahead=off
for kv in bodyCheckMargin:SKID_SCOUT_BODY_CHECK_M bodyCheckRoom:SKID_SCOUT_BODY_ROOM_M bodyCheckMateAhead:SKID_SCOUT_MATE_AHEAD_S; do
  is "robot1 local planner ${kv%:*} (-1: off)" "$(num $(par /robot1/localPlanner/${kv%:*} none))" "$(body ${kv#*:})"; done
for r in 1 2; do is "robot$r planner edge ends on the map" "$(par /robot$r/gbplanner_node/PlanningParams/edge_ends_on_map false)" "$(tf SKID_GB_EDGE_ENDS_ON_MAP)"
  is "robot$r planner goes along the global path itself" "$(par /robot$r/gbplanner_node/PlanningParams/local_nav_follow_path false)" "$(case ",$(opt SKID_LOCAL_NAV_FOLLOW_PATH)," in *,on,*|*,robot$r,*) echo true ;; *) echo false ;; esac)"; done
X=/robot2/art_nav_adapter; is 'robot2 live obstacles' "$(par $X/live_obstacles false)" "$(tf SKID_ART_LIVE_OBSTACLES)"
is 'robot2 keeps its way while it is good' "$(par $X/keep_way false)" "$(tf SKID_ART_KEEP_WAY)"
is 'robot2 looks along a path before it walks' "$([ "$(par $X/look_first false) $(par $X/look_at_goal false)" = 'true true' ] && echo on || echo off)" "$([ $ahead$(opt SKID_ART_LOOK_FIRST) = onon ] && echo on || echo off)"
is 'robot2 turns once before the planners start' "$(node /robot2/start_look_around)" "$([ $ahead$(opt SKID_ANYMAL_START_LOOK_AROUND) = onon ] && echo on || echo off)"
A=/robot3/aerial_navigation; run $A; is 'drone rim escape' "$(par $A/rim_escape_enabled false)" "$(tf SKID_AERIAL_RIM_ESCAPE)"; is 'drone escape depth' "$(par $A/rim_escape_maximum_depth none)" 0.15; is 'drone escape by time' "$(par $A/escape_by_time_enabled false)" "$(tf SKID_AERIAL_ESCAPE_BY_TIME)"; is "the auction hears that the drone is stuck" "$(par /robot3/coop_node/stuck_word false)" "$(tf SKID_AERIAL_ESCAPE_BY_TIME)"; is 'drone planning_clearance_margin' "$(par $A/planning_clearance_margin none)" 0.0
is 'drone counts its height from the ground around it' "$(par $A/nearby_ground false)" "$(tf SKID_DRONE_NEARBY_GROUND)"
is 'drone slows only the sharp part of a flight' "$(par $A/local_timing false)" "$(tf SKID_DRONE_LOCAL_TIMING)"
x=$(opt SKID_AERIAL_BODY_RADIUS_M); is 'drone body radius' "$(num $(par $A/body_radius none))" "$(num ${x:-0.55})"; x=$(opt SKID_DRONE_MIN_AGL); is 'drone lowest flight above the ground' "$(num $(par $A/min_agl none))" "$(num ${x:-0.8})"
is 'drone set-points and commands recorded' "$(node /robot3/aerial_command_log)" "$([ "$(opt SKID_AERIAL_COMMAND_LOG)" = on ] && echo on || echo off)"; is 'drone return over its own way' "$(par /robot3/gbplanner_aerial_bridge/retreat_own_way false)" "$(tf SKID_AERIAL_RETREAT_OWN_WAY)"
[ -z "$(opt SKID_DRONE_MAX_AGL)" ] || { is 'drone highest flight above the ground' "$(num $(par $A/max_agl none))" "$(num $(opt SKID_DRONE_MAX_AGL))"; is 'drone planner upper limit' "$(num $(rosparam get /robot3/gbplanner_node/BoundedSpaceParams/Global/max_val 2>/dev/null | python3 -c 'import sys,yaml; print(yaml.safe_load(sys.stdin)[2])'))" "$(num $(opt SKID_GB_AERIAL_Z_MAX))"; }
if [ $sim = gazebo ]; then echo "robot2 is the $(used SKID_R2_ROBOT | sed 's/anymal_/ANYmal /' | tr cd CD)"
is 'ANYmal supervisor' "$(for x in /proc/[0-9]*; do tr '\0' ' ' < $x/cmdline 2>/dev/null; echo; done | grep -aoE 'skid_tbai/(scripts/)?tbai_supervisor(_anymal_d)?\.py' | sort -u | sed 's#.*/##' | tr '\n' ' ' | sed 's/ $//')" "$([ "$(used SKID_R2_ROBOT)" = anymal_d ] && echo tbai_supervisor_anymal_d.py || echo tbai_supervisor.py)"
p=$(for x in /proc/[0-9]*; do case "$(readlink $x/exe)" in */gzserver*) grep -o '/[^ ]*lib\(scout_ros_imu_sensor\|livox_laser_simulation\).so' $x/maps | sort -u ;; esac; done | sort -u | tr '\n' ' '); case "$p" in *livox*scout_ros_imu*) echo "ok   simulator plugins $p" ;; *) echo "FAIL simulator plugins '$p'"; bad=1 ;; esac
else echo 'robot1 is the Husky, robot2 the Go2 (HERCULES)'; for x in /hercules_bridge /start_signal /robot3/drone_command; do run $x; done
is "drone command leads by the drone's lag" "$(par /robot3/drone_command/early_braking false)" "$(tf SKID_AERIAL_EARLY_BRAKING)"
is 'drone registers with all its rings' "$(node /robot3/registration_view)" "$([ "$(opt HERCULES_DRONE_REGISTRATION_FULL_VIEW)" = on ] && echo on || echo off)"
fi
is "robot2's odometry processes (BIEVR-LIO)" "$(for x in /proc/[0-9]*; do readlink $x/exe 2>/dev/null; done | grep -c bievr_lio_ros1/process_topics)" 1
x=$(opt SKID_R2_ART_SLOPE_FIT); is 'ART ground fit' "$(grep -E '^/robot2/.*slope/fit_method$' <<< "$L" | head -1 | xargs -r rosparam get)" "$([ -n "$(grep -E '^/robot2/.*slope/fit_method$' <<< "$L")" ] && echo "${x:-$(opt SKID_ART_SLOPE_FIT)}")"
x=$(opt SKID_ART_SLOPE_CROSS_DEG); y=$(opt SKID_ART_SLOPE_ALONG_DEG); S=/robot2/art_planner/planner/slope; is 'robot2 slope limits, across and along (deg)' "$(num $(par $S/max_cross_deg none)) $(num $(par $S/max_along_deg none))" "$(num ${x:-10}) $(num ${y:-12})"
python3 -B "$here/run/start_check/matcher.py" "$(opt SKID_MATCHER)" "$(opt SKID_INTRA_DESCRIPTOR)" "$(opt SKID_INTRA_REGISTRATION)" "$(opt SKID_CROSS_CONTRADICTION)" || bad=1
while IFS= read -r l; do k=${l%%=*}; w=${l#*=}; u=$(used "$k"); case "|$w|" in *"|$u|"*) echo "ok   setting $k=$u" ;; *) [ -z "$u" ] && [[ "$w" =~ ^(off|all)$ ]] && echo "ok   setting $k (not set, the same as $w)" || { echo "FAIL setting $k=$u (decided $w)"; bad=1; } ;; esac; done <<< "$W"
H=$(git -C "$root" rev-parse --short HEAD 2>/dev/null); B=$(cat "${SKID_WS:-/skidpp_ws}/BUILT_FROM" 2>/dev/null); echo "commit ${H:-unknown}${B:+, workspace built from $(cut -c1-9 <<< "$B")}$([ -z "$(git -C "$root" status --porcelain --ignore-submodules=all 2>/dev/null)" ] || echo ', WITH LOCAL CHANGES')"
[ $bad = 0 ] && echo "START OK" || { echo "START NOT AS DECIDED: see the FAIL lines. In the first two minutes some may only be early: the drone comes last"; exit 1; }
