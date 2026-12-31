#!/usr/bin/env bash
# check_start.sh [--require NAME=VALUE] [RUN FOLDER]
# Checks a running simulation (Gazebo scenes, town and city): do the running nodes and the run's settings have the expected values of
# run/start_check/?  Run it in the container of the run, about 5 minutes after the start. Without a folder it takes the newest
# run whose nodes answer here (town and city have a container of their own, which may share the output folder).
# It reads parameters, /proc and the run's files, subscribes to no topic and changes nothing. --require replaces one expected value.
# Exit 0: START OK.
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); root=$(cd "$here/../../.." && pwd); strict=()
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
scene=$(sed -n 's/^SKID_SCENE=//p' "$R/scene_profile_env.txt"); P=${scene#hercules_}; E=$here/../../envs
case "$scene" in campus|mine|indoor|tunnel) sim=gazebo ;; hercules_town|hercules_city) sim=hercules ;; *) echo "check_start.sh: no list for the scene '$scene'" >&2; exit 2 ;; esac
# a line of the scene's list replaces the common one
W=$(awk -F= '/^(SKID|HERCULES)_/ { if (!($1 in v)) o[++n] = $1; v[$1] = $0 } END { for (i = 1; i <= n; i++) print v[o[i]] }' "$here/start_check/common.env" "$here/start_check/$P.env")
# run_scene.sh turns SKID_MEET_DIRECT_RETRY_S=off into 0, so a run without the retry has 0 in its settings
for x in "${strict[@]}"; do [ "$x" != SKID_MEET_DIRECT_RETRY_S=off ] || x=SKID_MEET_DIRECT_RETRY_S=0; W=$(grep -v "^${x%%=*}=" <<< "$W"; echo "$x"); done
used(){ grep "^$1=" "$R/scene_profile_env.txt" | cut -d= -f2-; }
echo "run $R, compared with scripts/run/start_check/common.env and $P.env"
opt(){ grep "^$1=" <<< "$W" | tail -1 | cut -d= -f2-; }; tf(){ [ "$(opt $1)" = on ] && echo true || echo false; }
is(){ [ "$2" = "$3" ] && echo "ok   $1 = $2" || { echo "FAIL $1 = '$2' (decided '$3')"; bad=1; }; }
# SKID_TARE_EXTEND_WAYPOINT: what TARE's kExtendWayPoint must be for robot $1 when its file says $2 (true: upstream's)
ext(){ case "$(used SKID_TARE_EXTEND_WAYPOINT)" in true|false) used SKID_TARE_EXTEND_WAYPOINT ;; auto) [ "$(used SKID_R${1}_NAV)" = art ] && echo false || echo "$2" ;; *) echo "$2" ;; esac; }
# the file of upstream's config that the planner reads: the one the run names (run_scene.sh names tunnel in the mine), else the scene's name
tfile(){ local f; f=$(used SKID_TARE_ENVIRONMENT); echo "${f:-$P}"; }
# TARE's kUseTerrainHeight: the run's setting, else what upstream's file of that name says
terrain(){ local v; v=$(used SKID_TARE_TERRAIN_HEIGHT); [ -z "$v" ] || { echo "$v"; return; }; case "$(tfile)" in campus|garage|hercules_*) echo true ;; *) echo false ;; esac; }
# start_ground ROBOT: the ground under its start point in M-TARE's shared frame (0.0: a scene without heights, taken as level)
start_ground(){ python3 -c "
import sys, yaml
scene = (yaml.safe_load(open(sys.argv[1])).get('start_ground') or {}).get(sys.argv[2])
print(0.0 if scene is None else float(scene[sys.argv[3]][2]))" "$here/../../baselines/skid_mtare/config/places.yaml" "$scene" "$1" 2>/dev/null || echo "no height in places.yaml"; }
# lidar_h ROBOT / lidar_z ROBOT: the LiDAR of a HERCULES robot above the ground / above its body origin (envs/hercules/ros1/README.md)
lidar_h(){ case "$(used SKID_R${1}_PLATFORM)" in hercules_husky) echo 0.574 ;; hercules_go2) echo 0.467 ;; *) echo '?' ;; esac; }
lidar_z(){ case "$(used SKID_R${1}_PLATFORM)" in hercules_husky) echo 0.45 ;; hercules_go2|drone) echo 0.15 ;; *) echo '?' ;; esac; }
# SKID_TARE_END: the planner's skid_exploration_end (no parameter = upstream's own rule)
endr(){ case "$(used SKID_TARE_END)" in guard|never) used SKID_TARE_END ;; *) echo upstream ;; esac; }
par(){ rosparam get "$1" 2>/dev/null || echo "$2"; }; num(){ python3 -c "print(float('$1'))" 2>/dev/null || echo "$1"; }
flat(){ python3 -c "import sys,yaml; print(yaml.safe_load(sys.stdin))"; }   # a list on one line
# gfence ROBOT: does this robot have a fence node? In HERCULES only the drone has one: the border of the map stops the other robots
gfence(){ [ "$(opt SKID_SCENE_FENCE)" = on ] && [ $sim$1 != hercules1 ] && [ $sim$1 != hercules2 ] && echo on || echo off; }
run(){ grep -qx "$1" <<< "$N" || { echo "FAIL $1 is not running"; bad=1; }; }; node(){ grep -qx "$1" <<< "$N" && echo on || echo off; }
# end_flag ROBOT TOPIC PLANNER: the planner's own end-of-exploration flag reaches that robot's log (exploration_end_log.py)
end_flag(){ local i; i=$(timeout 20 rostopic info "$2" 2>/dev/null); is "robot$1 end-of-exploration flag: from the planner / to the log" "$(sed -n '/^Publishers/,/^Subscribers/p' <<< "$i" | grep -c " $3 ")/$(sed -n '/^Subscribers/,$p' <<< "$i" | grep -c " /robot$1/exploration_end ")" 1/1; }
# A robot whose planner is a baseline (exploration/baselines/): its own nodes must run in the planner's place, and the lines
# about our planner and auction do not apply to it. bl_nodes: the baseline's nodes of one robot ("" = our planner).
bl_nodes(){ case "$(used SKID_R$1_PLANNER)" in mgg) echo "mggplanner_node pci_general_ros_node gbplanner_robot_bridge mgg_graph_relay$([ "$(used SKID_MGG_FRAMES)" = offsets ] || echo ' mgg_frames_bridge')" ;; heha) echo heha_robot_bridge ;; tare) case "$(used SKID_BASELINE_TEAM)" in muitare) echo "sensor_coverage_planner/tare_planner_node muitare_agent exploration_end$([ "robot$1" != "$(used SKID_BASELINE_TEAM_SERVER)" ] || echo ' muitare_server muitare_merge')" ;; mtare) echo 'mtare/sensor_coverage_planner/tare_planner_node mtare/frame exploration_end' ;; *) echo 'sensor_coverage_planner/tare_planner_node exploration_end' ;; esac ;; esac; }
# A baseline run (any robot on a baseline planner) has no cooperative stage on any robot, the drone on our planner included: no
# coop_node, the switches the profiles turn off with it are decided off, our planners take no RSSI cue, and the run is in the fleet
# mode, where the RSSI node of a robot only passes its planner's waypoint on.
BL=; for r in 1 2 3; do [ -z "$(bl_nodes $r)" ] || BL=1; done
if [ -n "$BL" ]; then for k in SKID_COOP_RELEASE_ON_ARRIVAL SKID_COOP_GIVEBACK_ZONE SKID_COOP_MEETING_JOIN SKID_COOP_TARGET_SPACING SKID_COOP_HEARD_ONLY SKID_COOP_CONSUMED_SEEN SKID_COOP_REGION_FENCE SKID_RSSI_ADAPTIVE; do W=$(grep -v "^$k=" <<< "$W"; echo "$k=off"); done
  is 'baseline run: our cooperative stage' "$(used SKID_GB_COOP)" off; is 'baseline run: RSSI cues for our planners' "$(used SKID_RSSI_GBPLANNER)" false; is 'baseline run: fleet mode, not the independent one' "$(used SKID_INDEPENDENT_RSSI)" false; fi
for r in 1 2 3; do C=/robot$r/coop_node; G=/robot$r/gbplanner_node; B=$(bl_nodes $r); K=$(used SKID_R${r}_PLANNER); run /robot$r/skid_merge; run /robot$r/skid_intra
  if [ -n "$B" ]; then for n in $B; do run /robot$r/$n; done
    for n in coop_node gbplanner_node; do grep -qx "/robot$r/$n" <<< "$N" && { echo "FAIL /robot$r/$n runs beside the baseline planner"; bad=1; }; done
    # The planner's waypoint enters the robot's waypoint chain at the environment's frame relay, which drops a waypoint whose frame
    # name is not the one its line takes: the robot then stands for the whole run while every node runs. The relay says so in the
    # run's launch.log (C++, written at once), one line per 2 s.
    is "robot$r waypoints the frame relay refused (launch.log)" "$(cat "$R/launch.log" 2>/dev/null | grep -c "Rejected PointStamped on /robot$r/way_point_raw_frame_raw")" 0
    # TARE family: its end log also writes the first waypoint AFTER the relay. Not there yet is a warning only (a planner may be
    # late); scripts/check_moved.py says at the end whether each robot moved.
    [ "$K" != tare ] || { grep -q '"event": "waypoint"' "$R/robot${r}_exploration_end.jsonl" 2>/dev/null && echo "ok   robot$r: a waypoint has arrived after the frame relay" || echo "WARN robot$r: no waypoint after the frame relay yet (robot${r}_exploration_end.jsonl)"; }
    if [ "$K" = mgg ]; then G=/robot$r/mggplanner_node
    is "robot$r baseline team" "$(par /robot$r/mgg_graph_relay/teammates none)" "$(used SKID_MGG_ROBOTS)"
    [ $sim = gazebo ] || [ "$(used SKID_MGG_FRAMES)" = offsets ] || is "robot$r MGG: LiDAR above the body origin / above the ground" "$(num "$(par /robot$r/mgg_frames_bridge/sensor_offset_z none)") $(num "$(par $G/PlanningParams/robot_height none)")" "$(lidar_z $r) $(lidar_h $r)"
    is "robot$r baseline graphs travel by" "$(par /robot$r/mgg_graph_relay/mode none)" "$(used SKID_MGG_LINK)"
    case ",$(used SKID_MGG_FILL_START_ONLY)," in *",robot$r,"*) FS=2.0 ;; ,scout,) case "$(used SKID_R${r}_PLATFORM)" in scout|hercules_husky) FS=2.0 ;; *) FS=0 ;; esac ;; *) FS=0 ;; esac
    is "robot$r baseline fills never-seen ground only in the first (m; 0: all run long)" "$(par $G/PlanningParams/footprint_ground_start_m 0)" "$FS"
    [ "$(used SKID_MGG_LINK)" != relay ] || is "the link relay carries robot$r's graphs" "$(par /skid_link_relay/extra_broadcast '[]' | flat)" "['mgg_graph']"
    elif [ "$K" = tare ] && [ "$(used SKID_BASELINE_TEAM)" = mtare ]; then TN=/robot$r/mtare/sensor_coverage_planner/tare_planner_node   # M-TARE: one planner per robot of the team
    TR=$(used SKID_BASELINE_TEAM_ROBOTS); TC=$(tr ',' '\n' <<< "$TR" | grep -c .); TL=$(used SKID_BASELINE_TEAM_LINK)
    TM=$([ "$TL" = relay ] && used SKID_BASELINE_TEAM_RANGE_M || echo 999); TI=$(printf '10%02d%03d' "$TC" "$TM")
    is "robot$r M-TARE number in the team $TR" "$(par $TN/robot_id none)" "$(tr ',' '\n' <<< "$TR" | grep -nx "robot$r" | cut -d: -f1 | awk '{print $1 - 1}')"
    is "robot$r M-TARE team size" "$(par $TN/kRobotNum none)" "$TC"
    is "robot$r M-TARE kTestID (method 1 = pursuit, robots, range m)" "$(par $TN/kTestID none | tr -d "'\"")" "$TI"
    is "robot$r M-TARE pursuit (kRelayComms) / rendezvous / time budget in the file" "$(par $TN/kRelayComms none) $(par $TN/kRendezvous none) $(par $TN/kUseTimeBudget none)" "true false false"
    is "robot$r M-TARE environment file" "$(par $TN/config_environment none)" "$(tfile)"
    is "robot$r M-TARE cell grid middle" "$(par $TN/kGridWorldCenterX none),$(par $TN/kGridWorldCenterY none),$(par $TN/kGridWorldCenterZ none)" "$(python3 -c "print(','.join(str(float(v)) for v in '$(used SKID_BASELINE_TEAM_GRID_CENTER)'.split(',')))")"
    is "robot$r M-TARE's odometry, scan and boundary come from the shared frame" "$(par $TN/sub_state_estimation_topic_ none) $(par $TN/sub_registered_scan_topic_ none) $(par $TN/sub_viewpoint_boundary_topic_ none)" "/robot$r/mtare/frame/odometry /robot$r/mtare/frame/scan /robot$r/mtare/frame/viewpoint_boundary"
    is "robot$r M-TARE link" "$(par /robot$r/mtare/frame/link none) $(par /robot$r/mtare/frame/range_m none)" "$TL $TM"
    end_flag $r /robot$r/mtare/exploration_finish $TN
    is "robot$r M-TARE: the waypoint is pushed out to 8 m (kExtendWayPoint; SKID_TARE_EXTEND_WAYPOINT=$(used SKID_TARE_EXTEND_WAYPOINT), navigation $(used SKID_R${r}_NAV))" "$(par $TN/kExtendWayPoint none)" "$(ext $r true)"
    is "robot$r M-TARE: viewpoints follow the height of the ground (kUseTerrainHeight; SKID_TARE_TERRAIN_HEIGHT=$(used SKID_TARE_TERRAIN_HEIGHT), file $(tfile))" "$(par $TN/kUseTerrainHeight none)" "$(terrain)"
    is "robot$r shared frame: LiDAR above the model origin = what its odometry starts with" "$(num "$(par /robot$r/mtare/frame/sensor_above_origin none)")" "$(num "$(par /robot$r/sensor_above_base none)")"
    [ "$(used SKID_R${r}_PLATFORM)" != anymal_c ] || [ "$(used SKID_ANYMAL_CONTROLLER)" != tbai ] || is "robot$r shared frame: LiDAR above the ground = ART's sensor_height_m" "$(num "$(par /robot$r/mtare/frame/sensor_above_ground none)")" "$(num "$(par /robot$r/art_nav_adapter/sensor_height_m none)")"
    [ $sim = gazebo ] || is "robot$r shared frame: LiDAR above the ground (body of this robot)" "$(num "$(par /robot$r/mtare/frame/sensor_above_ground none)")" "$(lidar_h $r)"
    is "robot$r shared frame: height of the ground under its start point = the scene's (skid_mtare/config/places.yaml)" "$(num "$(par /robot$r/mtare/frame/ground_under_start none)")" "$(start_ground robot$r)"
    [ "$TL" != relay ] || is "the link relay carries robot$r's M-TARE messages" "$(par /skid_link_relay/extra_broadcast '[]' | flat)" "['mtare_exploration_info', 'mtare_position']"
    cr=; [ "$(used SKID_BASELINE_MASK_TEAMMATES)" != on ] || [ "$(used SKID_MASK_TEAMMATES)" != on ] || cr=_crop
    [ -z "$cr" ] || { run /robot$r/tare_inputs; run /robot$r/teammate_crop; }
    # an ANYmal under tbai: the planner's viewpoint height is the height ART has for the same LiDAR (SKID_TARE_VIEWPOINT_HEIGHT=auto)
    [ $sim = gazebo ] || [ "$(used SKID_TARE_VIEWPOINT_HEIGHT)" != auto ] || is "robot$r viewpoint height = the LiDAR's height above the ground" "$(num "$(par $TN/kViewPointHeightFromTerrain none)")" "$(lidar_h $r)"
    [ "$(used SKID_TARE_VIEWPOINT_HEIGHT)" != auto ] || [ "$(used SKID_R${r}_PLATFORM)" != anymal_c ] || [ "$(used SKID_ANYMAL_CONTROLLER)" != tbai ] || is "robot$r viewpoint height = the LiDAR's height above the ground (ART's sensor_height_m)" "$(num "$(par $TN/kViewPointHeightFromTerrain none)")" "$(num "$(par /robot$r/art_nav_adapter/sensor_height_m none)")"
    grep -qx "/robot$r/sensor_coverage_planner/tare_planner_node" <<< "$N" && { echo "FAIL /robot$r/sensor_coverage_planner/tare_planner_node (TARE alone) runs beside M-TARE"; bad=1; }
    # what the planners printed when they read kTestID (the run's launch.log): one line per planner of the team
    if [ "$r" = "$(tr ',' '\n' <<< "$TR" | head -1 | tr -d robot)" ]; then
      is "M-TARE planners that printed 'Comms config: relay comms'" "$(grep -c 'Comms config: relay comms' "$R/launch.log")" "$TC"
      is "M-TARE planners that printed 'Comms Range: $TM'" "$(grep -c "Comms Range: $TM\b" "$R/launch.log")" "$TC"
      is "M-TARE planners whose team manager printed 'kCommsRange: $TM' (the range its communication flags use)" "$(grep -c "multirobot manager: kCommsRange: $TM\b" "$R/launch.log")" "$TC"
      is "M-TARE planners that printed 'Grid world centre given'" "$(grep -c 'Grid world centre given' "$R/launch.log")" "$TC"
    fi
    elif [ "$K" = tare ] && [ "$(used SKID_BASELINE_TEAM)" = muitare ]; then TN=/robot$r/sensor_coverage_planner/tare_planner_node   # MUI-TARE (re-implemented): TARE with the team interface per robot, the server on one
    TR=$(used SKID_BASELINE_TEAM_ROBOTS); TL=$(used SKID_BASELINE_TEAM_LINK); TS=$(used SKID_BASELINE_TEAM_SERVER)
    is "robot$r MUI-TARE planner: source, environment file, package" "$(par $TN/config_source none) $(par $TN/config_environment none) $(par $TN/config_environment_file none | grep -c '/tare_team/')" "upstream $(tfile) 1"
    is "robot$r MUI-TARE: seconds without the server after which the robot plans alone" "$(num "$(par $TN/team_hold_s none)")" "$(num 10.0)"
    is "robot$r MUI-TARE: TARE's waypoint goes through the helper (ActiveMerge's can take its place)" "$(par $TN/pub_waypoint_topic_ none)" "/robot$r/muitare/explore_way_point"
    is "robot$r MUI-TARE helper: a cell the navigation gives up on is blocked for this robot (not in the paper; SKID_BASELINE_TEAM_CELL_BLOCK)" "$(par /robot$r/muitare_agent/block_cells none | tr 'A-Z' 'a-z')" "$([ "$(used SKID_BASELINE_TEAM_CELL_BLOCK)" = off ] && echo false || echo true)"
    is "robot$r MUI-TARE planner has no parameter of this stack's patch" "$(par $TN/skid_ground_shared_graph none) $(par $TN/kNoCandidateRecovery none) $(par $TN/disable_exploration_completion none) $(par $TN/rssi_viewpoint_guidance_enabled none) $(par $TN/navigation_sensor_offset_x none)" "none none none none none"
    is "robot$r MUI-TARE's viewpoint boundary" "$(par $TN/sub_viewpoint_boundary_topic_ none)" "/robot$r/$([ "$(gfence $r)" = on ] && echo tare/viewpoint_boundary || echo navigation_boundary)"
    cr=; [ "$(used SKID_BASELINE_MASK_TEAMMATES)" != on ] || [ "$(used SKID_MASK_TEAMMATES)" != on ] || cr=_crop
    is "robot$r MUI-TARE's scan" "$(par $TN/sub_registered_scan_topic_ none)" "/robot$r/registered_scan_tare$cr"
    [ "$(gfence $r)" != on ] && [ -z "$cr" ] || run /robot$r/tare_inputs
    end_flag $r /robot$r/sensor_coverage_planner/exploration_finish $TN
    is "robot$r MUI-TARE: when its exploration is over (skid_exploration_end; SKID_TARE_END=$(used SKID_TARE_END))" "$(par $TN/skid_exploration_end upstream)" "$(endr)"
    is "robot$r MUI-TARE: the waypoint is pushed out to 8 m (kExtendWayPoint; SKID_TARE_EXTEND_WAYPOINT=$(used SKID_TARE_EXTEND_WAYPOINT), navigation $(used SKID_R${r}_NAV))" "$(par $TN/kExtendWayPoint none)" "$(ext $r true)"
    is "robot$r MUI-TARE: viewpoints follow the height of the ground (kUseTerrainHeight; SKID_TARE_TERRAIN_HEIGHT=$(used SKID_TARE_TERRAIN_HEIGHT), file $(tfile))" "$(par $TN/kUseTerrainHeight none)" "$(terrain)"
    [ $sim = gazebo ] || [ "$(used SKID_TARE_VIEWPOINT_HEIGHT)" != auto ] || is "robot$r viewpoint height = the LiDAR's height above the ground" "$(num "$(par $TN/kViewPointHeightFromTerrain none)")" "$(lidar_h $r)"
    [ "$(used SKID_TARE_VIEWPOINT_HEIGHT)" != auto ] || [ "$(used SKID_R${r}_PLATFORM)" != anymal_c ] || [ "$(used SKID_ANYMAL_CONTROLLER)" != tbai ] || is "robot$r viewpoint height = the LiDAR's height above the ground (ART's sensor_height_m)" "$(num "$(par $TN/kViewPointHeightFromTerrain none)")" "$(num "$(par /robot$r/art_nav_adapter/sensor_height_m none)")"
    [ "$(used SKID_R${r}_NAV)" != art ] || is "robot$r ART does not ask TARE for another waypoint (SKID_ART_TARE_RESET off)" "$(par /robot$r/art_nav_adapter/tare_reset_topic none | tr -d "'\"")" ""
    if [ "robot$r" = "$TS" ]; then
      is "MUI-TARE server on robot$r: team and link" "$(par /robot$r/muitare_server/team none) $(par /robot$r/muitare_server/link none)" "$TR $TL"
      is "MUI-TARE merge stage on robot$r: team, server and link" "$(par /robot$r/muitare_merge/team none) $(par /robot$r/muitare_merge/server none) $(par /robot$r/muitare_merge/link none)" "$TR $TS $TL"
      is "MUI-TARE: the matcher whose keyframes carry the place descriptor" "$(used SKID_MATCHER)" solid
      # read from the node's own log file (written line by line): a Python node's lines reach launch.log only when its output
      # buffer fills or the node ends, so launch.log does not have this line during a run
      is "MUI-TARE merge stage printed its start line (the registration program was found)" "$(cat "$R"/ros_logs/*/robot$r-muitare_merge-*.log "$R/launch.log" 2>/dev/null | grep -c 'muitare_merge: team' | sed 's/^[2-9]$/1/')" 1
      [ "$TL" != relay ] || is "the link relay carries MUI-TARE's messages" "$(par /skid_link_relay/extra_directed '[]' | flat)" "['muitare_state_to_', 'muitare_plan_to_', 'muitare_active_to_']"
    else for n in muitare_server muitare_merge; do grep -qx "/robot$r/$n" <<< "$N" && { echo "FAIL /robot$r/$n runs on a robot that does not carry the server"; bad=1; }; done
    fi
    grep -qx "/robot$r/mtare/sensor_coverage_planner/tare_planner_node" <<< "$N" && { echo "FAIL M-TARE's planner runs beside MUI-TARE on robot$r"; bad=1; }
    else HB=/robot$r/heha_robot_bridge   # HEHA: one central planner; the robot's side is its bridge
    [ $sim = gazebo ] || is "robot$r HEHA: LiDAR above the body origin" "$(num "$(par $HB/sensor_offset_z none)")" "$(lidar_z $r)"
    is "robot$r HEHA role" "$(par $HB/role none)" member
    is "robot$r HEHA team" "$(par $HB/team_robots none)" "$(used SKID_HEHA_TEAM)"
    is "robot$r HEHA server" "$(par $HB/server_robot none)" "$(used SKID_HEHA_SERVER)"
    is "robot$r HEHA team frame from" "$(par $HB/frame_source none)" "$(used SKID_HEHA_FRAMES)"
    is "robot$r teammate poses for HEHA's mask come" "$(par $HB/mate_poses none)" "$([ "$(used SKID_HEHA_LINK)" = relay ] && echo link || echo direct)"
    fi
  elif [ -n "$BL" ]; then run $G; grep -qx "$C" <<< "$N" && { echo "FAIL $C runs in a baseline run (our cooperative stage)"; bad=1; }
  else run $C; run $G; fi
  [ -z "$BL" ] || is "robot$r RSSI node issues no route of its own" "$(par /robot$r/rssi_gradient_exploration/gradient_guidance_enabled none)" false
  # The environment's teammate crop in a baseline run (SKID_BASELINE_MASK_TEAMMATES, decided on): every robot sends and takes
  # poses (teammate_pose_link, not coop_view); the crop runs for an MGG robot and for a robot on our planner (the drone), and
  # not for a HEHA robot, which has its own mask.
  if [ -n "$BL" ]; then M=$(used SKID_BASELINE_MASK_TEAMMATES); [ "$r" != 1 ] || is 'baseline run: the teammate crop of the environment' "$M" on
    grep -qx "/robot$r/coop_view" <<< "$N" && { echo "FAIL /robot$r/coop_view runs in a baseline run (our cooperative stage)"; bad=1; }
    if [ "$M" = on ]; then run /robot$r/teammate_pose_link
      is "robot$r teammates it sends its pose to and takes poses from" "$(par /robot$r/teammate_pose_link/mates none)" "$(for m in 1 2 3; do [ $m = $r ] || printf 'robot%s,' $m; done | sed 's/,$//')"
      # Who is connected to the teammate pose (the ROS master's record; nothing is subscribed): the pose node gives it, the crop
      # takes it, and with SKID_SCOUT_MATE_AHEAD_S a Scout's localPlanner takes it (a teammate that walks is not cut off).
      T=$(timeout 20 rostopic info /robot$r/gbplanner/coop/mate 2>/dev/null); TP=$(sed -n '/^Publishers/,/^Subscribers/p' <<< "$T"); TS=$(sed -n '/^Subscribers/,$p' <<< "$T")
      gives(){ grep -q " $1 " <<< "$TP " && echo "ok   robot$r teammate pose comes from $1" || { echo "FAIL robot$r teammate pose (gbplanner/coop/mate) does not come from $1"; bad=1; }; }
      takes(){ grep -q " $1 " <<< "$TS " && echo "ok   robot$r teammate pose is taken by $1" || { echo "FAIL robot$r teammate pose (gbplanner/coop/mate) is not taken by $1"; bad=1; }; }
      gives /robot$r/teammate_pose_link
      if [ "$K" = heha ]; then grep -qx "/robot$r/teammate_crop" <<< "$N" && { echo "FAIL /robot$r/teammate_crop runs beside HEHA's own teammate mask"; bad=1; }
      elif [ "$(used SKID_MASK_TEAMMATES)" = on ]; then run /robot$r/teammate_crop; takes /robot$r/teammate_crop; fi
      a=$(used SKID_SCOUT_MATE_AHEAD_S); p=$(used SKID_R${r}_PLATFORM); [ -z "$a" ] || [ "${p:-scout}" != scout ] || takes /robot$r/localPlanner
    fi
  fi
  [ $sim = hercules ] || is "robot$r IMU model at work (written by the plugin with its first sample)" "$(par /robot$r/lio_imu_model_in_use velocities)" "$(opt SKID_IMU_MODEL)"
  if [ -z "$B" ]; then
  [ -n "$BL" ] || for kv in no_motion_giveback:SKID_COOP_NO_MOTION_GIVEBACK no_route_giveback:SKID_ROUTE_RECHECK ignore_empty_ok:SKID_COOP_IGNORE_EMPTY_OK release_on_arrival:SKID_COOP_RELEASE_ON_ARRIVAL giveback_zone:SKID_COOP_GIVEBACK_ZONE target_spacing:SKID_COOP_TARGET_SPACING heard_only:SKID_COOP_HEARD_ONLY consumed_seen:SKID_COOP_CONSUMED_SEEN; do
    is "robot$r ${kv%:*}" "$(par $C/${kv%:*} false)" "$(tf ${kv#*:})"; done
  is "robot$r time_budget_limit" "$(num $(par $G/PlanningParams/time_budget_limit none))" "$(num $(opt SKID_GB_TIME_BUDGET_S))"
  is "robot$r planner route_recheck" "$(par $G/PlanningParams/route_recheck false)" "$(tf SKID_ROUTE_RECHECK)"
  is "robot$r planner route_no_way_at_once" "$(par $G/PlanningParams/route_no_way_at_once false)" "$(tf SKID_ROUTE_NO_WAY_AT_ONCE)"
  [ -n "$BL" ] || is "robot$r numbers its map parts and asks for lost ones" "$(par /robot$r/coop_view/ask_missing false)" "$(tf SKID_COOP_ASK_MISSING)"
  is "robot$r coop_keep_homing" "$(par $G/PlanningParams/coop_keep_homing false)" "$(tf SKID_COOP_KEEP_HOMING)"
  fi
  [ "$K" = heha ] || [ "$K" = tare ] || is "robot$r planner checks the fence" "$(par $G/PlanningParams/geofence_checking_enable false)" "$([ -z "$B" ] && [ "$(used SKID_R${r}_NAV)" = art ] && echo true || { [ -n "$B" ] && [ "$(gfence $r)" = off ] && echo false || tf SKID_SCENE_FENCE; })"   # with ART always on: it reports impassable ground the same way (our planner; a baseline gets the fence only)
  # The fence node runs only with SKID_SCENE_FENCE=on and holds the polygon of the scene's file (gfence).
  F=/robot$r/scene_fence; file=$E/gazebo/ros1/config/scene_fence.yaml; w=none; [ $sim = gazebo ] || file=$E/hercules/ros1/config/fence_$P.yaml
  [ "$(gfence $r)" != on ] || w="$(python3 -c "import yaml; print(yaml.safe_load(open('$file'))['keep_in'])" 2>/dev/null) by its node"
  is "robot$r fence given to its planner" "$([ "$(node $F)" = on ] && echo "$(par $F/keep_in none | flat) by its node" || echo none)" "$w"
  if [ -z "$B" ] && [ -z "$BL" ]; then
  p=$(grep -m1 '"region_fence_points"' "$R/coop_cbba_robot$r.jsonl" | grep -oE '"region_fence_points": *[0-9]+' | grep -oE '[0-9]+$'); q=0; [ "$(opt SKID_COOP_REGION_FENCE)" = on ] && q=$(par $C/fence_area '[]' | python3 -c "import sys,yaml; print(len(yaml.safe_load(sys.stdin)))"); [ "$(opt SKID_COOP_REGION_FENCE)" = on ] && [ "$q" = 0 ] && q=missing
  is "robot$r corners of the auction's fence (its own log)" "${p:-0}" "$q"
  fi
  f=$(par /robot$r/fastlio/lio_odom_adapter/force_log ''); is "robot$r force log" "$([ -s "$f" ] && echo on || echo off)" "$(opt SKID_LIO_FORCE_LOG)"; done
# Baseline HEHA: the team planner's nodes run once, its link is the one the run names, and with the relay the relay has
# HEHA's names; before the merge every HEHA robot but the server has a HEHA of its own; a beacon only sends its pose.
T=$(used SKID_HEHA_TEAM)
if [ -n "$T" ]; then for n in /heha/mapping_node /heha/planner_node /heha/waypoint_converter /heha_team_link; do run $n; done
  f=$(used SKID_SCENE); [ "$(used SKID_HEHA_BOX)" = fence ] && f=${f}_fence; f=$f.yaml; [ -z "$(used SKID_HEHA_CONFIG)" ] || f=$(basename "$(used SKID_HEHA_CONFIG)")
  is "HEHA's parameter file" "$(basename "$(par /heha/mapping_node/params_file none)")" "$f"
  is "HEHA's link" "$(par /heha_team_link/link none)" "$(used SKID_HEHA_LINK)"; is "HEHA's server" "$(par /heha_team_link/server_robot none)" "$(used SKID_HEHA_SERVER)"
  is "the link relay carries HEHA's messages" "$(par /skid_link_relay/extra_directed '[]' | flat)" "$([ "$(used SKID_HEHA_LINK)" = relay ] && echo "['heha_odom_to_', 'heha_scan_to_', 'heha_wp_to_']" || echo '[]')"
  if [ "$(used SKID_HEHA_FRAMES)" = merge ]; then for x in ${T//,/ }; do [ "$x" = "$(used SKID_HEHA_SERVER)" ] || run /heha_solo/$x/planner_node; done; fi
  for x in $(used SKID_HEHA_BEACONS | tr , ' '); do run /$x/heha_robot_bridge; is "$x sends its pose to the HEHA robots only" "$(par /$x/heha_robot_bridge/role none)" beacon; [ $sim = gazebo ] || is "$x HEHA: LiDAR above the body origin" "$(num "$(par /$x/heha_robot_bridge/sensor_offset_z none)")" "$(lidar_z ${x#robot})"; done
else for n in /heha/planner_node /heha_team_link; do grep -qx "$n" <<< "$N" && { echo "FAIL $n runs without a HEHA robot"; bad=1; }; done; fi
# The robots and the relay must be set alike: otherwise they share no map, and no node reports an error
is 'the link relay passes numbered map parts on' "$(par /skid_link_relay/ask_missing false)" "$(tf SKID_COOP_ASK_MISSING)"
[ -n "$(bl_nodes 1)" ] || { H=$(grep -oE '^/robot1/.*node/lidar_topic$' <<< "$L" | head -1); is "robot1 scan of CUTE's height map" "$(par "$H" none)" "$([ "$(opt SKID_MASK_TEAMMATES_HEIGHT)" = on ] && echo /robot1/gbplanner/height_points || echo /robot1/fastlio/points)"; }
# Functions of single robots. The body options are for robot1, which the local planner drives (robot2 drives with ART). Looking first and
# the start turn are for a LiDAR that sees only forward (the ANYmal's Avia; the Go2's sees all round).
body(){ local v; v=$(opt $1); case "$v" in ''|off) echo -1.0 ;; *) num "$v" ;; esac; }; [ "$(used SKID_R2_LIDAR)" = avia ] && ahead=on || ahead=off
for kv in bodyCheckMargin:SKID_SCOUT_BODY_CHECK_M bodyCheckRoom:SKID_SCOUT_BODY_ROOM_M bodyCheckMateAhead:SKID_SCOUT_MATE_AHEAD_S; do
  is "robot1 local planner ${kv%:*} (-1: off)" "$(num $(par /robot1/localPlanner/${kv%:*} none))" "$(body ${kv#*:})"; done
for r in 1 2; do [ -z "$(bl_nodes $r)" ] || continue   # our planner's own parameters: not on a robot whose planner is a baseline
  is "robot$r planner edge ends on the map" "$(par /robot$r/gbplanner_node/PlanningParams/edge_ends_on_map false)" "$(tf SKID_GB_EDGE_ENDS_ON_MAP)"
  is "robot$r planner goes along the global path itself" "$(par /robot$r/gbplanner_node/PlanningParams/local_nav_follow_path false)" "$(case ",$(opt SKID_LOCAL_NAV_FOLLOW_PATH)," in *,on,*|*,robot$r,*) echo true ;; *) echo false ;; esac)"; done
X=/robot2/art_nav_adapter; is 'robot2 live obstacles' "$(par $X/live_obstacles false)" "$(tf SKID_ART_LIVE_OBSTACLES)"
is 'robot2 keeps its way while it is good' "$(par $X/keep_way false)" "$(tf SKID_ART_KEEP_WAY)"
is 'robot2 looks along a path before it walks' "$([ "$(par $X/look_first false) $(par $X/look_at_goal false)" = 'true true' ] && echo on || echo off)" "$([ $ahead$(opt SKID_ART_LOOK_FIRST) = onon ] && echo on || echo off)"
is 'robot2 turns once before the planners start' "$(node /robot2/start_look_around)" "$([ $ahead$(opt SKID_ANYMAL_START_LOOK_AROUND) = onon ] && echo on || echo off)"
A=/robot3/aerial_navigation; run $A; is 'drone rim escape' "$(par $A/rim_escape_enabled false)" "$(tf SKID_AERIAL_RIM_ESCAPE)"; is 'drone escape depth' "$(par $A/rim_escape_maximum_depth none)" 0.15; is 'drone escape by time' "$(par $A/escape_by_time_enabled false)" "$(tf SKID_AERIAL_ESCAPE_BY_TIME)"; is 'drone planning_clearance_margin' "$(par $A/planning_clearance_margin none)" 0.0
if [ -n "$BL" ]; then   # a baseline run has no auction, so nobody may be told that the drone is stuck
  is "baseline run: no auction, and no word to it that the drone is stuck (coop_node / stuck_word)" "$(for r in 1 2 3; do echo "$(node /robot$r/coop_node)/$(par /robot$r/coop_node/stuck_word none)"; done | sort -u | tr '\n' ' ' | sed 's/ $//')" off/none
else is "the auction hears that the drone is stuck" "$(par /robot3/coop_node/stuck_word false)" "$(tf SKID_AERIAL_ESCAPE_BY_TIME)"; fi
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
python3 -B "$here/start_check/matcher.py" "$(opt SKID_MATCHER)" "$(opt SKID_INTRA_DESCRIPTOR)" "$(opt SKID_INTRA_REGISTRATION)" "$(opt SKID_CROSS_CONTRADICTION)" || bad=1
while IFS= read -r l; do k=${l%%=*}; w=${l#*=}; u=$(used "$k"); case "|$w|" in *"|$u|"*) echo "ok   setting $k=$u" ;; *) [ -z "$u" ] && [[ "$w" =~ ^(off|all)$ ]] && echo "ok   setting $k (not set, the same as $w)" || { echo "FAIL setting $k=$u (decided $w)"; bad=1; } ;; esac; done <<< "$W"
H=$(git -C "$root" rev-parse --short HEAD 2>/dev/null); B=$(cat "${SKID_WS:-/skidpp_ws}/BUILT_FROM" 2>/dev/null); echo "commit ${H:-unknown}${B:+, workspace built from $(cut -c1-9 <<< "$B")}$([ -z "$(git -C "$root" status --porcelain --ignore-submodules=all 2>/dev/null)" ] || echo ', WITH LOCAL CHANGES')"
[ $bad = 0 ] && echo "START OK" || { echo "START NOT AS DECIDED: see the FAIL lines. In the first two minutes some may only be early: the drone comes last"; exit 1; }
