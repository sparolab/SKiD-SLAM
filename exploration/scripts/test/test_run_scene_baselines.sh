#!/bin/bash
# Runs run_scene.sh's baseline-planner block alone (no ROS, no ports): without a baseline planner it exports nothing,
# so a run of our own method gets the same environment as before; with MGGPlanner robots it derives the team and puts
# their graph messages on the link relay; with HEHA robots it derives the team, the server and the beacons, asks for the
# link by name and puts HEHA's directed names on the relay.
H=$(cd "$(dirname "$0")/.." && pwd)
bash -n "$H/run_scene.sh" || { echo "FAIL: run_scene.sh syntax"; exit 1; }
BLOCK=$(sed -n '/^# >>> baseline planners/,/^# <<< baseline planners/p' "$H/run_scene.sh")
[ -n "$BLOCK" ] || { echo "FAIL: block not found"; exit 1; }
fail=0
out() { env -i "$@" bash -c "$BLOCK"$'\nenv | grep -E "^SKID_(MGG|HEHA|RELAY_EXTRA)" | LC_ALL=C sort | tr "\\n" " "' 2>/dev/null; }
crop() { env -i "$@" bash -c "$BLOCK"$'\necho "${SKID_BASELINE_MASK_TEAMMATES-unset}"; export -p | grep -c "SKID_BASELINE_MASK_TEAMMATES"' 2>/dev/null | tr "\n" " "; }
rc() { env -i "$@" bash -c "$BLOCK" 2>/dev/null; echo $?; }
is() { if [ "$2" = "$3" ]; then echo "ok: $1"; else echo "FAIL: $1: '$2', want '$3'"; fail=1; fi; }
OURS="SKID_R1_PLANNER=cute SKID_R2_PLANNER=gbplanner SKID_R3_PLANNER=gbplanner SKID_MERGE_SERVER=skid"
ALONE="SKID_GB_COOP=off SKID_RSSI_GBPLANNER=false SKID_INDEPENDENT_RSSI=false"
MGG="SKID_R1_PLANNER=mgg SKID_R2_PLANNER=mgg SKID_R3_PLANNER=gbplanner SKID_MERGE_SERVER=skid $ALONE"
is "nothing set: nothing exported" "$(out)" ""
is "our planners: nothing exported" "$(out $OURS)" ""
is "our planners, MGG variables in the environment: not exported, not checked" "$(rc $OURS SKID_MGG_LINK=bad)" 0
is "two MGG robots" "$(out $MGG)" "SKID_MGG_FILL_START_ONLY=scout SKID_MGG_FRAMES=merge SKID_MGG_LINK=relay SKID_MGG_LINK_MIN_DBM=-70.0 SKID_MGG_PLANNER_STATUS=off SKID_MGG_ROBOTS=robot1,robot2 SKID_MGG_SEED=run SKID_RELAY_EXTRA_BROADCAST=mgg_graph "
is "one MGG robot" "$(out SKID_R1_PLANNER=cute SKID_R2_PLANNER=mgg SKID_R3_PLANNER=gbplanner SKID_MERGE_SERVER=skid $ALONE | grep -o 'SKID_MGG_ROBOTS=[^ ]*')" "SKID_MGG_ROBOTS=robot2"
is "SKID_PLANNER=mgg, two robots" "$(out SKID_PLANNER=mgg SKID_ROBOT_COUNT=2 SKID_MERGE_SERVER=skid $ALONE | grep -o 'SKID_MGG_ROBOTS=[^ ]*')" "SKID_MGG_ROBOTS=robot1,robot2"
is "the ground filling of robot1 only at its start: handed on" "$(out $MGG SKID_MGG_FILL_START_ONLY=robot1 | grep -o 'SKID_MGG_FILL_START_ONLY=[^ ]*')" "SKID_MGG_FILL_START_ONLY=robot1"
is "the ground filling, the old rule: handed on" "$(out $MGG SKID_MGG_FILL_START_ONLY=off | grep -o 'SKID_MGG_FILL_START_ONLY=[^ ]*')" "SKID_MGG_FILL_START_ONLY=off"
is "the ground filling: both MGG robots" "$(rc $MGG SKID_MGG_FILL_START_ONLY=robot1,robot2)" 0
for bad in robot3 on robot1,robot3 robot1,off "robot1, robot2"; do is "the ground filling, $bad: refused" "$(rc $MGG "SKID_MGG_FILL_START_ONLY=$bad")" 2; done
is "ideal link: no relay name" "$(out $MGG SKID_MGG_LINK=ideal | grep -c RELAY_EXTRA)" 0
is "rssi gate: no relay name" "$(out $MGG SKID_MGG_LINK=rssi | grep -c RELAY_EXTRA)" 0
is "the derived relay name given from outside is accepted, not doubled" "$(out $MGG SKID_RELAY_EXTRA_BROADCAST=mgg_graph | grep -o 'SKID_RELAY_EXTRA_BROADCAST=[^ ]*')" "SKID_RELAY_EXTRA_BROADCAST=mgg_graph"
# Derived names left in the shell by an earlier run: without a baseline robot every one of them is refused, and
# nothing of them reaches the launch files; with a baseline a value other than the derived one is refused.
for left in SKID_MGG_ROBOTS=robot1,robot2 SKID_HEHA_TEAM=robot1,robot2 SKID_HEHA_BEACONS=robot3 SKID_RELAY_EXTRA_BROADCAST=mgg_graph SKID_RELAY_EXTRA_DIRECTED=heha_scan_to_; do
  is "our planners, $left left over: refused" "$(rc $OURS $left)" 2
  is "nothing set but $left: refused" "$(rc $left)" 2
done
is "MGG, another team given from outside: refused" "$(rc $MGG SKID_MGG_ROBOTS=robot1)" 2
is "MGG, a relay name it does not use: refused" "$(rc $MGG SKID_RELAY_EXTRA_BROADCAST=mgg_graph,other)" 2
is "MGG ideal, the relay name left over: refused" "$(rc $MGG SKID_MGG_LINK=ideal SKID_RELAY_EXTRA_BROADCAST=mgg_graph)" 2
is "MGG, a HEHA team left over: refused" "$(rc $MGG SKID_HEHA_TEAM=robot1,robot2)" 2
is "MGG, its own derived team given from outside: accepted" "$(rc $MGG SKID_MGG_ROBOTS=robot1,robot2)" 0
is "gt frames without the per-robot merge" "$(rc SKID_R1_PLANNER=mgg SKID_R2_PLANNER=mgg SKID_MGG_FRAMES=gt $ALONE)" 0
is "merge frames need SKID_MERGE_SERVER=skid" "$(rc SKID_R1_PLANNER=mgg SKID_R2_PLANNER=mgg $ALONE)" 2
for bad in SKID_MGG_FRAMES=world SKID_MGG_LINK=mesh SKID_MGG_SEED=-1 SKID_MGG_SEED=x SKID_MGG_PLANNER_STATUS=true; do
  is "$bad is refused" "$(rc $MGG $bad)" 2
done
is "our cooperative stage beside a baseline is refused" "$(rc $MGG SKID_GB_COOP=on)" 2
is "our RSSI guidance beside a baseline is refused" "$(rc $MGG SKID_RSSI_GBPLANNER=true)" 2
is "the independent mode (rssi_gradient_exploration does not start in it) is refused" "$(rc $MGG SKID_INDEPENDENT_RSSI=true)" 2
is "nothing said about the two: the fleet mode without guidance" "$(rc SKID_R1_PLANNER=mgg SKID_R2_PLANNER=mgg SKID_R3_PLANNER=gbplanner SKID_MERGE_SERVER=skid SKID_GB_COOP=off)" 0
is "a numeric seed" "$(out $MGG SKID_MGG_SEED=7 | grep -o 'SKID_MGG_SEED=[^ ]*')" "SKID_MGG_SEED=7"
HEHA="SKID_R1_PLANNER=heha SKID_R2_PLANNER=heha SKID_R3_PLANNER=gbplanner SKID_MERGE_SERVER=skid ROOT=$H/.. $ALONE"
is "HEHA: the link must be named" "$(rc $HEHA)" 2
is "HEHA through the relay" "$(out $HEHA SKID_HEHA_LINK=relay)" "SKID_HEHA_BEACONS=robot3 SKID_HEHA_BOX=file SKID_HEHA_FRAMES=merge SKID_HEHA_LINK=relay SKID_HEHA_LOCAL_PERIOD=10.0 SKID_HEHA_SERVER=robot1 SKID_HEHA_SPEED=env SKID_HEHA_TBAI_SENSOR_HEIGHT=auto SKID_HEHA_TEAM=robot1,robot2 SKID_HEHA_TIMERS=sim SKID_RELAY_EXTRA_DIRECTED=heha_odom_to_,heha_scan_to_,heha_wp_to_ "
is "HEHA, ideal link: nothing on the relay, no beacon" "$(out $HEHA SKID_HEHA_LINK=ideal | grep -c 'RELAY_EXTRA\|BEACONS')" 0
is "HEHA, relay, mask off: no beacon" "$(out $HEHA SKID_HEHA_LINK=relay SKID_HEHA_MASK_TEAMMATES=off | grep -c 'SKID_HEHA_BEACONS')" 0
is "HEHA: another server" "$(out $HEHA SKID_HEHA_LINK=relay SKID_HEHA_SERVER=robot2 | grep -o 'SKID_HEHA_SERVER=[^ ]*')" "SKID_HEHA_SERVER=robot2"
is "HEHA: a server HEHA does not plan is refused" "$(rc $HEHA SKID_HEHA_LINK=relay SKID_HEHA_SERVER=robot3)" 2
is "HEHA: relay names other than the derived ones are refused" "$(rc $HEHA SKID_HEHA_LINK=relay SKID_RELAY_EXTRA_DIRECTED=heha_scan_to_)" 2
is "HEHA: the derived relay names given from outside are accepted" "$(out $HEHA SKID_HEHA_LINK=relay SKID_RELAY_EXTRA_DIRECTED=heha_odom_to_,heha_scan_to_,heha_wp_to_ | grep -o 'SKID_RELAY_EXTRA_DIRECTED=[^ ]*')" "SKID_RELAY_EXTRA_DIRECTED=heha_odom_to_,heha_scan_to_,heha_wp_to_"
is "HEHA: another team given from outside is refused" "$(rc $HEHA SKID_HEHA_LINK=relay SKID_HEHA_TEAM=robot2)" 2
is "HEHA: a beacon given from outside with the ideal link is refused" "$(rc $HEHA SKID_HEHA_LINK=ideal SKID_HEHA_BEACONS=robot3)" 2
is "HEHA ideal: relay names left over are refused" "$(rc $HEHA SKID_HEHA_LINK=ideal SKID_RELAY_EXTRA_DIRECTED=heha_odom_to_,heha_scan_to_,heha_wp_to_)" 2
is "HEHA: the box is the scene file's by default" "$(out $HEHA SKID_HEHA_LINK=relay | grep -o 'SKID_HEHA_BOX=[^ ]*')" "SKID_HEHA_BOX=file"
is "HEHA: the fenced ground's box on campus" "$(rc $HEHA SKID_HEHA_LINK=relay SKID_HEHA_BOX=fence)" 0
is "HEHA: no such box in a scene without a fence" "$(rc $HEHA SKID_HEHA_LINK=relay SKID_HEHA_BOX=fence SKID_SCENE=indoor)" 2
is "HEHA: another word for the box is refused" "$(rc $HEHA SKID_HEHA_LINK=relay SKID_HEHA_BOX=on)" 2
is "HEHA: a box and a file together are refused" "$(rc $HEHA SKID_HEHA_LINK=relay SKID_HEHA_BOX=fence SKID_HEHA_CONFIG=$H/../baselines/skid_heha/config/campus.yaml)" 2
big=$(mktemp --suffix=.yaml); sed 's/max: \[130.0, 160.0, 15.0\]/max: [130.0, 160.0, 25.0]/' "$H/../baselines/skid_heha/config/campus.yaml" > "$big"
is "HEHA: a box over the message's limit is refused" "$(rc $HEHA SKID_HEHA_LINK=relay SKID_HEHA_CONFIG=$big)" 2
is "HEHA: the same box turned by 45 degrees in a robot's frame is refused" "$(rc $HEHA SKID_HEHA_LINK=relay SKID_R2_YAW=0.785)" 2
is "HEHA: with gt frames the box is not turned" "$(rc SKID_R1_PLANNER=heha SKID_R2_PLANNER=heha SKID_R2_YAW=0.785 SKID_HEHA_FRAMES=gt SKID_HEHA_LINK=ideal ROOT=$H/.. $ALONE)" 0
rm -f "$big"
is "HEHA: gt frames without the per-robot merge" "$(rc SKID_R1_PLANNER=heha SKID_R2_PLANNER=heha SKID_HEHA_FRAMES=gt SKID_HEHA_LINK=ideal ROOT=$H/.. $ALONE)" 0
is "HEHA: merge frames need SKID_MERGE_SERVER=skid" "$(rc SKID_R1_PLANNER=heha SKID_R2_PLANNER=heha SKID_HEHA_LINK=ideal ROOT=$H/.. $ALONE)" 2
for bad in SKID_HEHA_LINK=rssi SKID_HEHA_FRAMES=commerge SKID_HEHA_PREMERGE=rssi SKID_HEHA_TIMERS=fast SKID_HEHA_LOCAL_PERIOD=x SKID_HEHA_TBAI_SENSOR_HEIGHT=tall SKID_HEHA_SPEED=fast SKID_SCENE=forest; do
  is "HEHA: $bad is refused" "$(rc $HEHA SKID_HEHA_LINK=relay $bad)" 2
done
is "HEHA: our cooperative stage beside it is refused" "$(rc $HEHA SKID_HEHA_LINK=relay SKID_GB_COOP=on)" 2
is "HEHA: our RSSI guidance beside it is refused" "$(rc $HEHA SKID_HEHA_LINK=relay SKID_RSSI_GBPLANNER=true)" 2
is "HEHA: the independent mode is refused" "$(rc $HEHA SKID_HEHA_LINK=relay SKID_INDEPENDENT_RSSI=true)" 2
is "HEHA and MGG in one run are refused" "$(rc SKID_R1_PLANNER=heha SKID_R2_PLANNER=mgg SKID_HEHA_LINK=relay SKID_MERGE_SERVER=skid ROOT=$H/.. $ALONE)" 2
is "our planners, HEHA variables in the environment: not exported, not checked" "$(rc $OURS SKID_HEHA_LINK=bad SKID_HEHA_FRAMES=bad)" 0
is "our planners: no HEHA team, no relay name" "$(out $OURS SKID_HEHA_LINK=relay | grep -c 'SKID_HEHA_TEAM\|RELAY_EXTRA\|BEACONS')" 0
# The environment's teammate crop in a baseline run
is "our planners: the crop switch of baseline runs is not set, not exported" "$(crop $OURS)" "unset 0 "
is "MGG: the crop is on and exported" "$(crop $MGG)" "on 1 "
is "MGG: off stays selectable" "$(crop $MGG SKID_BASELINE_MASK_TEAMMATES=off)" "off 1 "
is "MGG: another value is refused" "$(rc $MGG SKID_BASELINE_MASK_TEAMMATES=yes)" 2
is "HEHA: the crop is on and exported" "$(crop SKID_R1_PLANNER=heha SKID_R2_PLANNER=heha SKID_R3_PLANNER=gbplanner SKID_MERGE_SERVER=skid $ALONE SKID_HEHA_LINK=relay ROOT=$H/..)" "on 1 "
# TARE as a baseline: named by the robot's own variable only; it derives nothing and puts nothing on the relay
TARE="SKID_R1_PLANNER=tare SKID_R2_PLANNER=tare SKID_R3_PLANNER=gbplanner SKID_MERGE_SERVER=skid $ALONE"
MUI="$TARE SKID_BASELINE_TEAM=muitare SKID_MATCHER=solid SKID_RELAY_LINK_MODE=rssi SKID_BASELINE_TEAM_LINK=relay"
is "MUI-TARE: its names are on the relay" "$(out $MUI)" "SKID_RELAY_EXTRA_DIRECTED=muitare_state_to_,muitare_plan_to_,muitare_active_to_ "
is "MUI-TARE: accepted" "$(rc $MUI)" 0
is "MUI-TARE: the crop is on and exported" "$(crop $MUI)" "on 1 "
is "MUI-TARE: off stays selectable" "$(crop $MUI SKID_BASELINE_MASK_TEAMMATES=off)" "off 1 "
is "planners unset (which reads tare): not a baseline, the crop switch is not set" "$(crop SKID_MERGE_SERVER=skid)" "unset 0 "
is "SKID_PLANNER=tare is not the baseline" "$(crop SKID_PLANNER=tare)" "unset 0 "
is "MUI-TARE: our cooperative stage beside it is refused" "$(rc $MUI SKID_GB_COOP=on)" 2
is "MUI-TARE: our RSSI guidance beside it is refused" "$(rc $MUI SKID_RSSI_GBPLANNER=true)" 2
is "MUI-TARE: the independent mode is refused" "$(rc $MUI SKID_INDEPENDENT_RSSI=true)" 2
for bad in SKID_MTARE_COOPERATIVE=true SKID_MTARE_PREPARE=true SKID_TEAM_PLANNER=heha SKID_ACTIVE_MERGE=on SKID_SCENE=town; do
  is "TARE: $bad is refused" "$(rc $TARE $bad)" 2
done
is "TARE and MGG in one run are refused" "$(rc SKID_R1_PLANNER=tare SKID_R2_PLANNER=mgg SKID_R3_PLANNER=gbplanner SKID_MERGE_SERVER=skid $ALONE)" 2
is "TARE and HEHA in one run are refused" "$(rc SKID_R1_PLANNER=tare SKID_R2_PLANNER=heha SKID_R3_PLANNER=gbplanner SKID_HEHA_LINK=relay SKID_MERGE_SERVER=skid ROOT=$H/.. $ALONE)" 2
is "TARE, an MGG team left over: refused" "$(rc $TARE SKID_MGG_ROBOTS=robot1,robot2)" 2
# M-TARE: the robots with tare as a team (SKID_BASELINE_TEAM=mtare). The team, the link and the relay names are derived
team() { env -i "$@" bash -c "$BLOCK"$'\nenv | grep -E "^SKID_(BASELINE_TEAM|RELAY_EXTRA|TARE_VIEWPOINT)" | LC_ALL=C sort | tr "\\n" " "' 2>/dev/null; }
MTARE="$TARE SKID_BASELINE_TEAM=mtare SKID_SCENE_FENCE=on SKID_RELAY_LINK_MODE=rssi"
is "TARE without a team is refused" "$(rc $TARE)" 2
push() { env -i "$@" bash -c "$BLOCK"$'\necho "${SKID_TARE_EXTEND_WAYPOINT-unset}"; export -p | grep -c "SKID_TARE_EXTEND_WAYPOINT"' 2>/dev/null | tr "\n" " "; }
is "MUI-TARE: the waypoint's push-out is the planner's file when nothing is said" "$(push $MUI)" "unset 0 "
for v in auto true false; do is "MUI-TARE: the push-out $v is taken and exported" "$(push $MUI SKID_TARE_EXTEND_WAYPOINT=$v)" "$v 1 "; done
is "MUI-TARE: another word for the push-out is refused" "$(rc $MUI SKID_TARE_EXTEND_WAYPOINT=off)" 2
is "M-TARE: the push-out auto is taken" "$(rc $MTARE SKID_BASELINE_TEAM_LINK=relay SKID_TARE_EXTEND_WAYPOINT=auto)" 0
tend() { env -i "$@" bash -c "$BLOCK"$'\necho "${SKID_TARE_END-unset}"; export -p | grep -c "SKID_TARE_END"' 2>/dev/null | tr "\n" " "; }
is "MUI-TARE: the end of the exploration is upstream's own rule when nothing is said" "$(tend $MUI)" "unset 0 "
for v in upstream guard never; do is "MUI-TARE: the end rule $v is taken and exported" "$(tend $MUI SKID_TARE_END=$v)" "$v 1 "; done
is "MUI-TARE: another word for the end rule is refused" "$(rc $MUI SKID_TARE_END=off)" 2
is "M-TARE: the end rule never is refused (its own rule)" "$(rc $MTARE SKID_BASELINE_TEAM_LINK=relay SKID_TARE_END=never)" 2
is "M-TARE: the word upstream is taken" "$(rc $MTARE SKID_BASELINE_TEAM_LINK=relay SKID_TARE_END=upstream)" 0
is "MUI-TARE: ART's reset is refused" "$(rc $MUI SKID_ART_TARE_RESET=on)" 2
# the planner's environment file: upstream's file of the scene's name, and in the mine, for which upstream has none, tunnel
tenv() { env -i "$@" bash -c "$BLOCK"$'\necho "${SKID_TARE_ENVIRONMENT-unset}"; export -p | grep -c "SKID_TARE_ENVIRONMENT"' 2>/dev/null | tr "\n" " "; }
for scene in campus indoor tunnel; do is "MUI-TARE in $scene: no environment name, the launch file reads the scene's" "$(tenv $MUI SKID_SCENE=$scene)" "unset 0 "; done
is "MUI-TARE, no scene given: no environment name" "$(tenv $MUI)" "unset 0 "
is "MUI-TARE in the mine: upstream's tunnel file, exported" "$(tenv $MUI SKID_SCENE=mine)" "tunnel 1 "
is "MUI-TARE in the mine: upstream's tunnel file, exported" "$(tenv $TARE SKID_BASELINE_TEAM=muitare SKID_MATCHER=solid SKID_RELAY_LINK_MODE=rssi SKID_BASELINE_TEAM_LINK=relay SKID_SCENE=mine)" "tunnel 1 "
is "MUI-TARE: another of upstream's files can be named" "$(tenv $MUI SKID_TARE_ENVIRONMENT=forest)" "forest 1 "
is "MUI-TARE in the mine: a named file stands" "$(tenv $MUI SKID_SCENE=mine SKID_TARE_ENVIRONMENT=indoor)" "indoor 1 "
for bad in large_mine mine bridge campus.yaml ../campus; do is "MUI-TARE: the environment name $bad is refused" "$(rc $MUI SKID_TARE_ENVIRONMENT=$bad)" 2; done
is "our planners: no environment name is derived in the mine" "$(tenv $OURS SKID_SCENE=mine)" "unset 0 "
# whether the viewpoints follow the ground: the file's value, and true in the mine while no file is named
tth() { env -i "$@" bash -c "$BLOCK"$'\necho "${SKID_TARE_TERRAIN_HEIGHT-unset}"; export -p | grep -c "SKID_TARE_TERRAIN_HEIGHT"' 2>/dev/null | tr "\n" " "; }
MT="$MTARE SKID_BASELINE_TEAM_LINK=relay"; MINE="SKID_SCENE=mine SKID_R1_X=6.0 SKID_R1_Y=1.0 SKID_R1_YAW=0.0 SKID_R2_X=140.0 SKID_R2_Y=3.0 SKID_R2_YAW=3.14"
for scene in campus indoor tunnel hercules_town hercules_city; do is "MUI-TARE in $scene: the file's terrain height" "$(tth $MUI SKID_SCENE=$scene)" "unset 0 "; done
is "MUI-TARE in the mine: viewpoints follow the ground" "$(tth $MUI SKID_SCENE=mine)" "true 1 "
is "M-TARE in the mine: viewpoints follow the ground" "$(tth $MT $MINE)" "true 1 "
is "M-TARE on campus: the file's terrain height" "$(tth $MT SKID_SCENE=campus)" "unset 0 "
is "M-TARE in the mine: false is taken, upstream's file as it is" "$(tth $MT $MINE SKID_TARE_TERRAIN_HEIGHT=false)" "false 1 "
is "MUI-TARE in the mine with a named file: that file's value" "$(tth $MUI SKID_SCENE=mine SKID_TARE_ENVIRONMENT=garage)" "unset 0 "
is "MUI-TARE: another word for the terrain height is refused" "$(rc $MUI SKID_TARE_TERRAIN_HEIGHT=on)" 2
is "our planners in the mine: no terrain height" "$(tth $OURS SKID_SCENE=mine)" "unset 0 "
is "M-TARE: the campus as before" "$(rc $MTARE SKID_BASELINE_TEAM_LINK=relay SKID_SCENE=campus)" 0
is "MUI-TARE: SKID_TARE_VIEWPOINT_HEIGHT=config stays selectable" "$(team $MUI SKID_TARE_VIEWPOINT_HEIGHT=config | grep -o 'SKID_TARE_VIEWPOINT_HEIGHT=[^ ]*')" "SKID_TARE_VIEWPOINT_HEIGHT=config"
is "MUI-TARE: a number as the viewpoint height is refused" "$(rc $MUI SKID_TARE_VIEWPOINT_HEIGHT=1.04)" 2
is "M-TARE over the relay" "$(team $MTARE SKID_BASELINE_TEAM_LINK=relay)" "SKID_BASELINE_TEAM=mtare SKID_BASELINE_TEAM_GRID_CENTER=0,0,0 SKID_BASELINE_TEAM_LINK=relay SKID_BASELINE_TEAM_RANGE_M=124 SKID_BASELINE_TEAM_ROBOTS=robot1,robot2 SKID_RELAY_EXTRA_BROADCAST=mtare_exploration_info,mtare_position SKID_TARE_VIEWPOINT_HEIGHT=auto "
is "M-TARE, ideal link: no relay name" "$(team $MTARE SKID_BASELINE_TEAM_LINK=ideal | grep -c RELAY_EXTRA)" 0
is "M-TARE, ideal link: accepted with a relay that delivers everything" "$(rc $TARE SKID_BASELINE_TEAM=mtare SKID_SCENE_FENCE=on SKID_BASELINE_TEAM_LINK=ideal)" 0
is "M-TARE: the link must be named" "$(rc $MTARE)" 2
is "M-TARE over the relay needs a relay that cuts by RSSI" "$(rc $TARE SKID_BASELINE_TEAM=mtare SKID_SCENE_FENCE=on SKID_BASELINE_TEAM_LINK=relay)" 2
is "M-TARE on campus needs the scene fence (frame and boundary)" "$(rc $TARE SKID_BASELINE_TEAM=mtare SKID_SCENE_FENCE=off SKID_RELAY_LINK_MODE=rssi SKID_BASELINE_TEAM_LINK=relay)" 2
# a scene without a fence (indoor, tunnel): the frame from the run's start poses, no boundary
NOFENCE="$TARE SKID_BASELINE_TEAM=mtare SKID_SCENE_FENCE=off SKID_BASELINE_TEAM_LINK=ideal"
POSES="SKID_R1_X=6.0 SKID_R1_Y=43.0 SKID_R1_YAW=0.0 SKID_R2_X=74.0 SKID_R2_Y=-6.8 SKID_R2_YAW=3.141592653589793"
for scene in indoor tunnel mine; do
  is "M-TARE in $scene without a fence: accepted with the start poses" "$(rc $NOFENCE SKID_SCENE=$scene $POSES)" 0
done
is "M-TARE without a fence: a start pose not given is refused" "$(rc $NOFENCE SKID_SCENE=indoor ${POSES/SKID_R2_YAW=3.141592653589793/})" 2
is "M-TARE without a fence: a start pose that is no number is refused" "$(rc $NOFENCE SKID_SCENE=indoor ${POSES/SKID_R1_X=6.0/SKID_R1_X=left})" 2
is "M-TARE without a fence: the drone's start pose is not asked for" "$(rc $NOFENCE SKID_SCENE=tunnel $POSES SKID_R3_X=)" 0
is "M-TARE in the mine: upstream's tunnel file, exported" "$(tenv $NOFENCE SKID_SCENE=mine $POSES)" "tunnel 1 "
is "M-TARE in the tunnel: no environment name" "$(tenv $NOFENCE SKID_SCENE=tunnel $POSES)" "unset 0 "
is "M-TARE without a fence in a scene whose place is not known: refused" "$(rc $NOFENCE SKID_SCENE=forest $POSES)" 2
is "M-TARE needs two robots with tare" "$(rc SKID_R1_PLANNER=tare SKID_R2_PLANNER=gbplanner SKID_R3_PLANNER=gbplanner SKID_MERGE_SERVER=skid $ALONE SKID_BASELINE_TEAM=mtare SKID_SCENE_FENCE=on SKID_BASELINE_TEAM_LINK=ideal)" 2
for bad in SKID_BASELINE_TEAM=team SKID_BASELINE_TEAM_LINK=rssi SKID_BASELINE_TEAM_RANGE_M=124.5 SKID_BASELINE_TEAM_RANGE_M=0 SKID_BASELINE_TEAM_RANGE_M=1000 SKID_BASELINE_TEAM_GRID_CENTER=0,0 SKID_BASELINE_TEAM_ROBOTS=robot1,robot3 SKID_GB_COOP=on SKID_MTARE_COOPERATIVE=true SKID_ART_TARE_RESET=on; do
  is "M-TARE: $bad is refused" "$(rc $MTARE SKID_BASELINE_TEAM_LINK=relay $bad)" 2
done
is "M-TARE: the derived team given from outside is accepted" "$(rc $MTARE SKID_BASELINE_TEAM_LINK=relay SKID_BASELINE_TEAM_ROBOTS=robot1,robot2)" 0
is "our planners: SKID_BASELINE_TEAM=mtare is refused" "$(rc $OURS SKID_BASELINE_TEAM=mtare)" 2
is "MGG: SKID_BASELINE_TEAM=mtare is refused" "$(rc $MGG SKID_BASELINE_TEAM=mtare)" 2
is "our planners: no team variable, no viewpoint height exported" "$(team $OURS)" ""
# MUI-TARE, re-implemented (SKID_BASELINE_TEAM=muitare): the robots with tare, the server on the first of them unless named,
# the link and the relay's directed names derived; needs the matcher whose keyframes carry the place descriptor
is "MUI-TARE: the end rule guard is taken" "$(rc $MUI SKID_BASELINE_TEAM_LINK=relay SKID_TARE_END=guard)" 0
is "MUI-TARE over the relay" "$(team $MUI SKID_BASELINE_TEAM_LINK=relay)" "SKID_BASELINE_TEAM=muitare SKID_BASELINE_TEAM_CELL_BLOCK=on SKID_BASELINE_TEAM_LINK=relay SKID_BASELINE_TEAM_ROBOTS=robot1,robot2 SKID_BASELINE_TEAM_SERVER=robot1 SKID_RELAY_EXTRA_DIRECTED=muitare_state_to_,muitare_plan_to_,muitare_active_to_ SKID_TARE_VIEWPOINT_HEIGHT=auto "
is "MUI-TARE: the server on another robot of the team" "$(team $MUI SKID_BASELINE_TEAM_LINK=relay SKID_BASELINE_TEAM_SERVER=robot2 | grep -o 'SKID_BASELINE_TEAM_SERVER=[^ ]*')" "SKID_BASELINE_TEAM_SERVER=robot2"
is "MUI-TARE: a cell the navigation gives up on can be left on the route" "$(team $MUI SKID_BASELINE_TEAM_LINK=relay SKID_BASELINE_TEAM_CELL_BLOCK=off | grep -o 'SKID_BASELINE_TEAM_CELL_BLOCK=[^ ]*')" "SKID_BASELINE_TEAM_CELL_BLOCK=off"
is "MUI-TARE: another word for that switch is refused" "$(rc $MUI SKID_BASELINE_TEAM_LINK=relay SKID_BASELINE_TEAM_CELL_BLOCK=maybe)" 2
is "MUI-TARE, ideal link: no relay name" "$(team $MUI SKID_BASELINE_TEAM_LINK=ideal | grep -c RELAY_EXTRA)" 0
is "MUI-TARE, ideal link: accepted with a relay that delivers everything" "$(rc $TARE SKID_BASELINE_TEAM=muitare SKID_MATCHER=solid SKID_BASELINE_TEAM_LINK=ideal)" 0
is "MUI-TARE: the link must be named" "$(rc $MUI SKID_BASELINE_TEAM_LINK=)" 2
is "MUI-TARE over the relay needs a relay that cuts by RSSI" "$(rc $TARE SKID_BASELINE_TEAM=muitare SKID_MATCHER=solid SKID_BASELINE_TEAM_LINK=relay)" 2
is "MUI-TARE needs the matcher whose keyframes carry the place descriptor" "$(rc $TARE SKID_BASELINE_TEAM=muitare SKID_RELAY_LINK_MODE=rssi SKID_BASELINE_TEAM_LINK=relay)" 2
is "MUI-TARE needs two robots with tare" "$(rc SKID_R1_PLANNER=tare SKID_R2_PLANNER=gbplanner SKID_R3_PLANNER=gbplanner SKID_MERGE_SERVER=skid $ALONE SKID_BASELINE_TEAM=muitare SKID_MATCHER=solid SKID_BASELINE_TEAM_LINK=ideal)" 2
for bad in SKID_MATCHER=inlier SKID_BASELINE_TEAM_LINK=rssi SKID_BASELINE_TEAM_SERVER=robot3 SKID_BASELINE_TEAM_SERVER=server SKID_ART_TARE_RESET=on SKID_BASELINE_TEAM_ROBOTS=robot1,robot3 SKID_RELAY_EXTRA_DIRECTED=x_to_ SKID_GB_COOP=on SKID_ACTIVE_MERGE=on; do
  is "MUI-TARE: $bad is refused" "$(rc $MUI SKID_BASELINE_TEAM_LINK=relay $bad)" 2
done
is "our planners: SKID_BASELINE_TEAM=muitare is refused" "$(rc $OURS SKID_BASELINE_TEAM=muitare)" 2
is "MGG: SKID_BASELINE_TEAM=muitare is refused" "$(rc $MGG SKID_BASELINE_TEAM=muitare)" 2
is "our planners, a team left over: refused" "$(rc $OURS SKID_BASELINE_TEAM_ROBOTS=robot1,robot2)" 2
# The team profiles themselves, read as a run reads them: the link is the relay when the run line gives none, and a link
# given on the run line arrives (a "=" line in a profile would stand whatever the caller holds).
link() { env -i ${2:+"$2"} bash -c "source '$H/run/load_profile.sh' && load_profile '$H/../configs/$1.env' && echo \"\$SKID_BASELINE_TEAM_LINK\"" 2>&1; }
for p in campus_mtare campus_muitare; do
  is "$p: the relay when the run line gives no link" "$(link $p)" relay
  is "$p: ideal on the run line arrives" "$(link $p SKID_BASELINE_TEAM_LINK=ideal)" ideal
done
# ... and through this block: with the relay the team's names are put on the link relay, with ideal none is
through() { env -i ${2:+"$2"} bash -c "source '$H/run/load_profile.sh' && load_profile '$H/../configs/$1.env' || exit 9"$'\n'"$BLOCK"$'\nenv | grep -E "^SKID_(BASELINE_TEAM_LINK|RELAY_EXTRA)" | LC_ALL=C sort | tr "\\n" " "' 2>/dev/null; }
is "campus_mtare as written" "$(through campus_mtare)" "SKID_BASELINE_TEAM_LINK=relay SKID_RELAY_EXTRA_BROADCAST=mtare_exploration_info,mtare_position "
is "campus_mtare, ideal on the run line" "$(through campus_mtare SKID_BASELINE_TEAM_LINK=ideal)" "SKID_BASELINE_TEAM_LINK=ideal "
is "campus_muitare as written" "$(through campus_muitare)" "SKID_BASELINE_TEAM_LINK=relay SKID_RELAY_EXTRA_DIRECTED=muitare_state_to_,muitare_plan_to_,muitare_active_to_ "
is "campus_muitare, ideal on the run line" "$(through campus_muitare SKID_BASELINE_TEAM_LINK=ideal)" "SKID_BASELINE_TEAM_LINK=ideal "
[ "$fail" = 0 ] && echo "PASS" || { echo "FAILED"; exit 1; }
