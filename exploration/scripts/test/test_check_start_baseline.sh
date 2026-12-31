#!/usr/bin/env bash
# check_start.sh for a robot on a baseline planner (SKID_R<n>_PLANNER=mgg), with stand-ins for rosparam and rosnode (no ROS,
# nothing is started): the baseline's nodes are asked for in our planner's place, the lines about our planner and auction
# are not printed for that robot, and a robot on our planner is checked as before.
set -uo pipefail
# Seven parts that do not depend on each other, at the same time
part=${1:-}
if [ -z "$part" ]; then
  o=$(mktemp -d); trap 'rm -r "$o"' EXIT; fail=0; pids=()
  for part in 1 2 3 4 5 6 7; do bash "$0" "$part" > "$o/$part" 2>&1 & pids+=($!); done
  for p in "${pids[@]}"; do wait "$p" || fail=1; done
  cat "$o"/?; [ "$fail" = 0 ] && echo PASSED || { grep -h '^FAIL:' "$o"/?; echo FAILED; }; exit "$fail"
fi
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); t=$(mktemp -d); trap 'rm -r "$t"' EXIT; fail=0
printf '#!/bin/bash\n[ "$1" = list ] && exec cat "%s/ros/params"; f="%s/ros/${2//\\//\\~}"; [ -f "$f" ] && cat "$f"\n' "$t" "$t" > "$t/rosparam"
printf '#!/bin/bash\ncat "%s/ros/nodes"\n' "$t" > "$t/rosnode"
printf '#!/bin/bash\nf="%s/ros/topic${2//\\//\\~}"; [ -f "$f" ] && cat "$f"\n' "$t" > "$t/rostopic"; chmod +x "$t"/ros*
MGG="mggplanner_node pci_general_ros_node gbplanner_robot_bridge mgg_graph_relay mgg_frames_bridge"
# state PLANNERS(3 words) LINK CHANGE: a start with these planners; CHANGE is python on N (nodes) and P (parameters)
state() {
  python3 - "$t" "$MGG" "$@" <<'P'
import os,shutil,sys,yaml
t,mgg,planners,link,change=sys.argv[1:]; planners=planners.split(); N=[]; P={}; T={}; extra=[]; scene='campus'   # T: topic -> [publishers, subscribers]
team=','.join('robot%d'%(i+1) for i,p in enumerate(planners) if p=='mgg')
tare='tare' in planners
heha=','.join('robot%d'%(i+1) for i,p in enumerate(planners) if p=='heha'); others=','.join('robot%d'%(i+1) for i,p in enumerate(planners) if p!='heha')
for r,p in enumerate(planners,1):
    N+=['/robot%d/skid_merge'%r,'/robot%d/skid_intra'%r]
    if p=='mgg':
        N+=['/robot%d/%s'%(r,n) for n in mgg.split()]
        P['/robot%d/mgg_graph_relay/teammates'%r]=team; P['/robot%d/mgg_graph_relay/mode'%r]=link
        P['/robot%d/mggplanner_node/PlanningParams/geofence_checking_enable'%r]=True
    elif p=='heha':
        N+=['/robot%d/heha_robot_bridge'%r]; b='/robot%d/heha_robot_bridge/'%r
        P[b+'role']='member'; P[b+'team_robots']=heha; P[b+'server_robot']='robot1'; P[b+'frame_source']='merge'; P[b+'mate_poses']='link' if link=='relay' else 'direct'
    elif p=='tare':
        b='/robot%d/sensor_coverage_planner/tare_planner_node'%r; N+=[b,'/robot%d/tare_inputs'%r,'/robot%d/exploration_end'%r]; T['/robot%d/sensor_coverage_planner/exploration_finish'%r]=[[b],['/robot%d/exploration_end'%r]]
        P[b+'/config_environment']='campus'; P[b+'/rssi_viewpoint_guidance_enabled']=False; P[b+'/rf_arrival_hold_dbm']=''
        P[b+'/sub_viewpoint_boundary_topic_']='/robot%d/tare/viewpoint_boundary'%r; P[b+'/sub_registered_scan_topic_']='/robot%d/registered_scan_tare_crop'%r
    else:
        N+=['/robot%d/gbplanner_node'%r]+([] if team or heha or tare else ['/robot%d/coop_node'%r])
        P['/robot%d/gbplanner_node/PlanningParams/geofence_checking_enable'%r]=True
        if heha and link=='relay': N+=['/robot%d/heha_robot_bridge'%r]; P['/robot%d/heha_robot_bridge/role'%r]='beacon'
if link=='relay' and team: P['/skid_link_relay/extra_broadcast']=['mgg_graph']
if heha:
    N+=['/heha/mapping_node','/heha/planner_node','/heha/waypoint_converter','/heha_team_link']+['/heha_solo/%s/planner_node'%x for x in heha.split(',')[1:]]
    P['/heha/mapping_node/params_file']='/x/config/campus.yaml'; P['/heha_team_link/link']=link; P['/heha_team_link/server_robot']='robot1'
    if link=='relay': P['/skid_link_relay/extra_directed']=['heha_odom_to_','heha_scan_to_','heha_wp_to_']
if team or heha or tare:
    for r in (1,2,3):
        P['/robot%d/rssi_gradient_exploration/gradient_guidance_enabled'%r]=False
        P['/robot%d/teammate_pose_link/mates'%r]=','.join('robot%d'%m for m in (1,2,3) if m!=r); N.append('/robot%d/teammate_pose_link'%r)
        T['/robot%d/gbplanner/coop/mate'%r]=[['/robot%d/teammate_pose_link'%r],['/robot%d/localPlanner'%r]]
        if planners[r-1]!='heha': N.append('/robot%d/teammate_crop'%r); T['/robot%d/gbplanner/coop/mate'%r][1].append('/robot%d/teammate_crop'%r)
exec(change)
shutil.rmtree(t+'/ros',ignore_errors=True); os.mkdir(t+'/ros'); open(t+'/ros/nodes','w').write('\n'.join(N)+'\n'); open(t+'/ros/params','w').write('\n'.join(P)+'\n')
for k,v in P.items(): open(t+'/ros/'+k.replace('/','~'),'w').write(yaml.safe_dump(v).replace('\n...',''))
for k,(pub,sub) in T.items(): open(t+'/ros/topic'+k.replace('/','~'),'w').write('Type: nav_msgs/Odometry\n\nPublishers: \n'+''.join(' * %s (http://x:1/)\n'%n for n in pub)+'\nSubscribers: \n'+''.join(' * %s (http://x:1/)\n'%n for n in sub)+'\n')
env=['SKID_SCENE='+scene,'SKID_R2_NAV=art','SKID_R2_ROBOT=anymal_d']+['SKID_R%d_PLANNER=%s'%(r,p) for r,p in enumerate(planners,1)]
env+=extra
if team or heha or tare: env+=['SKID_BASELINE_MASK_TEAMMATES=on','SKID_MASK_TEAMMATES=on','SKID_GB_COOP=off','SKID_RSSI_GBPLANNER=false','SKID_INDEPENDENT_RSSI=false']+['SKID_COOP_%s=off'%k for k in 'RELEASE_ON_ARRIVAL GIVEBACK_ZONE MEETING_JOIN TARGET_SPACING HEARD_ONLY CONSUMED_SEEN REGION_FENCE'.split()]
if team: env+=['SKID_MGG_ROBOTS='+team,'SKID_MGG_LINK='+link,'SKID_MGG_FRAMES=merge']
if heha: env+=['SKID_HEHA_TEAM='+heha,'SKID_HEHA_LINK='+link,'SKID_HEHA_FRAMES=merge','SKID_HEHA_SERVER=robot1']+(['SKID_HEHA_BEACONS='+others] if link=='relay' else [])
open(t+'/scene_profile_env.txt','w').write('\n'.join(env)+'\n'); open(t+'/runtime_env.txt','w').write('ROS_MASTER_URI=http://127.0.0.1:1\n')
P
}
out() { SKID_ROS_SETUP=/dev/null PATH="$t:$PATH" bash "$here/run/check_start.sh" "$t" 2>/dev/null; }
has() { if grep -q -- "$2" <<< "$o"; then echo "ok: $1"; else echo "FAIL: $1: no line '$2'"; fail=1; fi; }
hasnot() { if grep -q -- "$2" <<< "$o"; then echo "FAIL: $1: line '$2'"; fail=1; else echo "ok: $1"; fi; }
log() { printf '%s\n' "$@" > "$t/launch.log"; }   # what the planners printed
both() { for r in 1 2; do echo 'Comms config: relay comms'; echo "Comms Range: $1"; echo "multirobot manager: kCommsRange: $1"; echo 'Grid world centre given: 0 0 0'; done; }
started() { log 'muitare_merge: team robot1,robot2 on robot1, selection every 5.0 s, registration /skidpp_ws/devel/lib/skid_slam/skid_kiss_register'; }
# no_auction NAME PLANNERS CHANGE: the drone's word that it is stuck goes to our auction; a baseline run must have neither
no_auction() {
  local w="no auction, and no word to it that the drone is stuck"
  state "$2" relay "$3"; o=$(out); has "$1: no auction that could hear the drone's word" "^ok   baseline run: $w"; hasnot "$1: the auction is not asked for the word" "the auction hears that the drone is stuck"
  state "$2" relay "$3
N.append('/robot3/coop_node')"; o=$(out); has "$1: an auction on the drone is named" "^FAIL baseline run: $w"
  state "$2" relay "$3
P['/robot2/coop_node/stuck_word']=True"; o=$(out); has "$1: a word set for robot2 is named" "^FAIL baseline run: $w"
}
AUTO="P['/robot2/%ssensor_coverage_planner/tare_planner_node/kExtendWayPoint']=False; extra.append('SKID_TARE_EXTEND_WAYPOINT=auto')"
# the planners, helper, server and merge stage of MUI-TARE, for parts 4 and 6
MU="
for r in (1,2):
    b='/robot%d/sensor_coverage_planner/tare_planner_node/'%r
    for k in ('rssi_viewpoint_guidance_enabled','rf_arrival_hold_dbm'): del P[b+k]
    P[b+'config_source']='upstream'; P[b+'config_environment_file']='/baseline_ws/src/baselines/skid_muitare/thirdparty/tare_team/config/campus.yaml'
    P[b+'team_hold_s']=10.0; P[b+'pub_waypoint_topic_']='/robot%d/muitare/explore_way_point'%r; P[b+'kExtendWayPoint']=True; P[b+'kUseTerrainHeight']=True
    N.append('/robot%d/muitare_agent'%r); P['/robot%d/muitare_agent/block_cells'%r]=True
N+=['/robot1/muitare_server','/robot1/muitare_merge']
for n in ('muitare_server','muitare_merge'): P['/robot1/%s/team'%n]='robot1,robot2'; P['/robot1/%s/link'%n]='relay'
P['/robot1/muitare_merge/server']='robot1'
P['/robot2/sensor_coverage_planner/tare_planner_node/kViewPointHeightFromTerrain']=1.04; P['/robot2/art_nav_adapter/sensor_height_m']=1.04; P['/robot2/art_nav_adapter/tare_reset_topic']=''
P['/skid_link_relay/extra_directed']=['muitare_state_to_','muitare_plan_to_','muitare_active_to_']
extra+=['SKID_BASELINE_TEAM=muitare','SKID_BASELINE_TEAM_ROBOTS=robot1,robot2','SKID_BASELINE_TEAM_LINK=relay','SKID_BASELINE_TEAM_SERVER=robot1','SKID_MATCHER=solid','SKID_TARE_VIEWPOINT_HEIGHT=auto','SKID_ANYMAL_CONTROLLER=tbai','SKID_R2_PLATFORM=anymal_c']
"
# town and city: the Husky and the Go2, each with its own LiDAR heights, and a fence node for the drone alone
if [ "$part" = 7 ]; then
H="
scene='hercules_city'; extra+=['SKID_R1_PLATFORM=hercules_husky','SKID_R2_PLATFORM=hercules_go2','SKID_R3_PLATFORM=drone']
for k in list(P):
    if k.endswith('geofence_checking_enable') and 'robot3' not in k: P[k]=False
N.append('/robot3/scene_fence')
"
MG="$H
extra.append('SKID_MGG_FILL_START_ONLY=scout'); P['/robot1/mggplanner_node/PlanningParams/footprint_ground_start_m']=2.0
for r,z,h in ((1,0.45,0.574),(2,0.15,0.467)): P['/robot%d/mgg_frames_bridge/sensor_offset_z'%r]=z; P['/robot%d/mggplanner_node/PlanningParams/robot_height'%r]=h"
state "mgg mgg gbplanner" relay "$MG"; o=$(out); L="MGG: LiDAR above the body origin / above the ground"
has "city, MGG: the Husky's LiDAR heights" "^ok   robot1 $L = 0.45 0.574"; has "city, MGG: the Go2's LiDAR heights" "^ok   robot2 $L = 0.15 0.467"
for r in 1 2; do has "city, MGG: robot$r has no fence" "^ok   robot$r planner checks the fence = false"; has "city, MGG: no fence node for robot$r" "^ok   robot$r fence given to its planner = none"; done
has "city, MGG: the drone checks its fence" "^ok   robot3 planner checks the fence = true"
has "city, MGG: the Husky fills only at the start, as the Scout" "^ok   robot1 baseline fills never-seen ground.*= 2.0"; has "city, MGG: the Go2 fills all run long" "^ok   robot2 baseline fills never-seen ground.*= 0"
state "mgg mgg gbplanner" relay "$MG
P['/robot1/mgg_frames_bridge/sensor_offset_z']=0.4877"; o=$(out); has "city, MGG: the Scout's LiDAR height on the Husky is named" "^FAIL robot1 $L"
state "mgg mgg gbplanner" relay "$MG
P['/robot2/mggplanner_node/PlanningParams/geofence_checking_enable']=True"; o=$(out); has "city, MGG: a ground robot that waits for a fence is named" "^FAIL robot2 planner checks the fence"
HH="$H
P['/heha/mapping_node/params_file']='/x/config/hercules_city.yaml'
for r,z in ((1,0.45),(2,0.15),(3,0.15)): P['/robot%d/heha_robot_bridge/sensor_offset_z'%r]=z"
state "heha heha gbplanner" relay "$HH"; o=$(out); L="HEHA: LiDAR above the body origin"
has "city, HEHA: its parameter file" "^ok   HEHA's parameter file = hercules_city.yaml"
for w in "1 = 0.45" "2 = 0.15" "3 = 0.15"; do has "city, HEHA: LiDAR of robot${w% = *}" "^ok   robot${w%% *} $L = ${w#* = }"; done
state "heha heha gbplanner" relay "$HH
P['/heha/mapping_node/params_file']='/x/config/campus.yaml'"; o=$(out); has "city, HEHA: the campus' file is named" "^FAIL HEHA's parameter file"
state "heha heha gbplanner" relay "$HH
del P['/robot3/heha_robot_bridge/sensor_offset_z']"; o=$(out); has "city, HEHA: a drone without its height is named" "^FAIL robot3 $L"
T7="$H
for r,h in ((1,0.574),(2,0.467)): P['/robot%d/sensor_coverage_planner/tare_planner_node/kViewPointHeightFromTerrain'%r]=h; P['/robot%d/sensor_coverage_planner/tare_planner_node/sub_viewpoint_boundary_topic_'%r]='/robot%d/navigation_boundary'%r"
MU7="${MU/SKID_R2_PLATFORM=anymal_c/SKID_TARE_ENVIRONMENT=campus}"; MU7=${MU7/\'SKID_ANYMAL_CONTROLLER=tbai\',/}
state "tare tare gbplanner" relay "$MU7$T7"; o=$(out); L="viewpoint height = the LiDAR's height above the ground"
has "city, MUI-TARE: the Husky's viewpoint height" "^ok   robot1 $L = 0.574"; has "city, MUI-TARE: the Go2's viewpoint height" "^ok   robot2 $L = 0.467"
has "city, MUI-TARE: upstream's campus file" "^ok   robot1 MUI-TARE planner: source, environment file, package = upstream campus 1"
has "city, MUI-TARE: no boundary from a fence" "^ok   robot1 MUI-TARE's viewpoint boundary = /robot1/navigation_boundary"
state "tare tare gbplanner" relay "$MU7$T7
P['/robot1/sensor_coverage_planner/tare_planner_node/kViewPointHeightFromTerrain']=0.75"; o=$(out); has "city, MUI-TARE: the file's height is named" "^FAIL robot1 $L"
fi
if [ "$part" = 1 ]; then
state "mgg mgg gbplanner" relay ''; o=$(out)
for r in 1 2; do
  hasnot "robot$r: no baseline node is missing" "^FAIL /robot$r/\(mgg\|pci\|gbplanner_robot\)"
  hasnot "robot$r: our planner and auction are not asked for" "^FAIL /robot$r/\(coop_node\|gbplanner_node\) is not running"
  hasnot "robot$r: no auction lines" "robot$r \(no_motion_giveback\|coop_keep_homing\|time_budget_limit\|corners of the auction\)"
  has "robot$r: team" "^ok   robot$r baseline team = robot1,robot2"
  has "robot$r: graphs by the relay" "^ok   robot$r baseline graphs travel by = relay"
  has "robot$r: the relay carries them" "^ok   the link relay carries robot$r's graphs"
done
W="baseline fills never-seen ground only in the first"; S="P['/robot1/mggplanner_node/PlanningParams/footprint_ground_start_m']=2.0"
fill() { state "mgg mgg gbplanner" relay "${2:-pass}; extra+=['SKID_R1_PLATFORM=scout','SKID_R2_PLATFORM=anymal_c','SKID_MGG_FILL_START_ONLY=$1']"; o=$(out); }
fill scout "$S"; has "ground filled only at the start, for a Scout: it has it" "^ok   robot1 $W.*= 2.0"; has "ground filled only at the start, for a Scout: the ANYmal has not" "^ok   robot2 $W.*= 0"
fill scout; has "decided for a Scout and not there: named" "^FAIL robot1 $W"
fill off; has "the filling all run long, as before" "^ok   robot1 $W.*= 0"
fill off "$S"; has "the start only, though decided off: named" "^FAIL robot1 $W"
fill robot2; has "decided for robot2 and not there: named" "^FAIL robot2 $W"; has "decided for robot2: robot1 has not" "^ok   robot1 $W.*= 0"
state "mgg mgg gbplanner" relay ''; o=$(out)
has "robot2 (ART) on the baseline: the fence switch is the fence's" "^ok   robot2 planner checks the fence = true"
has "robot3 on our planner: its planner's lines are there" "robot3 coop_keep_homing"
hasnot "robot3 on our planner: its planner is found, the auction is not asked for" "^FAIL /robot3/\(coop_node\|gbplanner_node\) is not running"
hasnot "robot3 in a baseline run: no auction lines" "robot3 \(no_motion_giveback\|corners of the auction\|numbers its map parts\)"
has "a baseline run: the cooperative stage is off" "^ok   baseline run: our cooperative stage = off"
has "a baseline run: its switches are decided off" "^ok   setting SKID_COOP_RELEASE_ON_ARRIVAL=off"
has "a baseline run: the RSSI nodes issue no route" "^ok   robot3 RSSI node issues no route of its own = false"
hasnot "a baseline run: CUTE's line is not asked of an MGG robot" "CUTE's height map"
no_auction MGG "mgg mgg gbplanner" ''
state "gbplanner gbplanner gbplanner" relay "extra.append('SKID_AERIAL_ESCAPE_BY_TIME=on'); P['/robot3/coop_node/stuck_word']=True"; o=$(out); has "our planners: the auction hears the drone's word" "^ok   the auction hears that the drone is stuck = true"
state "gbplanner gbplanner gbplanner" relay "extra.append('SKID_AERIAL_ESCAPE_BY_TIME=on')"; o=$(out); has "our planners: an auction that does not hear it is named" "^FAIL the auction hears that the drone is stuck"
state "mgg mgg gbplanner" relay "N.append('/robot3/coop_node')"; o=$(out); has "our auction on the drone of a baseline run is named" "^FAIL /robot3/coop_node runs in a baseline run"
state "mgg mgg gbplanner" relay "P['/robot1/rssi_gradient_exploration/gradient_guidance_enabled']=True"; o=$(out); has "an RSSI node that may issue routes is named" "^FAIL robot1 RSSI node issues no route of its own"
state "mgg mgg gbplanner" relay "N.remove('/robot2/mgg_graph_relay')"; o=$(out); has "a missing baseline node is named" "^FAIL /robot2/mgg_graph_relay is not running"
state "mgg mgg gbplanner" relay "N.append('/robot1/coop_node')"; o=$(out); has "our auction beside the baseline is named" "^FAIL /robot1/coop_node runs beside the baseline planner"
state "mgg mgg gbplanner" relay "del P['/skid_link_relay/extra_broadcast']"; o=$(out); has "a relay without the graphs' name is named" "^FAIL the link relay carries robot1's graphs"
state "mgg mgg gbplanner" ideal ''; o=$(out); hasnot "ideal link: the relay is not asked" "the link relay carries robot"; has "ideal link is shown" "^ok   robot1 baseline graphs travel by = ideal"
has "a baseline run: the environment's crop is on" "^ok   baseline run: the teammate crop of the environment = on"
has "a baseline run: the drone takes its teammates' poses" "^ok   robot3 teammates it sends its pose to and takes poses from = robot1,robot2"
hasnot "a baseline run: no pose or crop node is missing" "^FAIL /robot[123]/teammate_\(pose_link\|crop\)"
fi
if [ "$part" = 5 ]; then
state "mgg mgg gbplanner" relay "N.remove('/robot3/teammate_crop')"; o=$(out); has "a drone without the crop is named" "^FAIL /robot3/teammate_crop is not running"
state "mgg mgg gbplanner" relay "N.remove('/robot1/teammate_crop')"; o=$(out); has "an MGG robot without the crop is named" "^FAIL /robot1/teammate_crop is not running"
state "mgg mgg gbplanner" relay "N.remove('/robot2/teammate_pose_link')"; o=$(out); has "a robot that sends no pose is named" "^FAIL /robot2/teammate_pose_link is not running"
state "mgg mgg gbplanner" relay "N.append('/robot2/coop_view')"; o=$(out); has "our cooperative view in a baseline run is named" "^FAIL /robot2/coop_view runs in a baseline run"
state "heha heha gbplanner" relay "N.append('/robot1/teammate_crop')"; o=$(out); has "HEHA: a second crop beside its own mask is named" "^FAIL /robot1/teammate_crop runs beside HEHA's own teammate mask"
state "heha heha gbplanner" relay "N.remove('/robot3/teammate_crop')"; o=$(out); has "HEHA: a drone without the crop is named" "^FAIL /robot3/teammate_crop is not running"
state "heha heha gbplanner" relay ''; o=$(out); hasnot "HEHA: no pose or crop node is missing, none too many" "^FAIL /robot[123]/teammate_"
has "HEHA: the drone's crop takes the pose" "^ok   robot3 teammate pose is taken by /robot3/teammate_crop"; has "HEHA: a HEHA robot's pose node gives the pose" "^ok   robot1 teammate pose comes from /robot1/teammate_pose_link"
hasnot "no walking-teammate line while the setting is off" "taken by /robot[123]/localPlanner"
state "mgg mgg gbplanner" relay "T['/robot1/gbplanner/coop/mate'][1].remove('/robot1/teammate_crop')"; o=$(out); has "a crop that does not take the pose is named" "^FAIL robot1 teammate pose (gbplanner/coop/mate) is not taken by /robot1/teammate_crop"
state "mgg mgg gbplanner" relay "T['/robot2/gbplanner/coop/mate'][0].clear()"; o=$(out); has "a pose nobody gives is named" "^FAIL robot2 teammate pose (gbplanner/coop/mate) does not come from /robot2/teammate_pose_link"
state "mgg mgg gbplanner" relay "extra.append('SKID_SCOUT_MATE_AHEAD_S=4')"; o=$(out); has "walking teammates: the Scout's localPlanner takes the pose" "^ok   robot1 teammate pose is taken by /robot1/localPlanner"
state "mgg mgg gbplanner" relay "extra.append('SKID_SCOUT_MATE_AHEAD_S=4'); T['/robot1/gbplanner/coop/mate'][1].remove('/robot1/localPlanner')"; o=$(out); has "walking teammates: a localPlanner without the pose is named" "^FAIL robot1 teammate pose (gbplanner/coop/mate) is not taken by /robot1/localPlanner"
state "cute gbplanner gbplanner" relay ''; o=$(out); hasnot "our planners: no baseline line at all" "baseline\|RSSI node issues\|teammate_pose_link\|teammates it sends"; has "our planners: lines as before" "robot1 coop_keep_homing"; has "our planners: auction lines as before" "robot3 no_motion_giveback"; has "our planners: CUTE's line as before" "CUTE's height map"
state "cute gbplanner gbplanner" relay "N.remove('/robot1/gbplanner_node')"; o=$(out); has "our planners: a missing planner is named as before" "^FAIL /robot1/gbplanner_node is not running"
fi
if [ "$part" = 2 ]; then
# HEHA: one central planner; the robot's side is its bridge
no_auction HEHA "heha heha gbplanner" ''
state "heha heha gbplanner" relay ''; o=$(out)
for r in 1 2; do
  hasnot "HEHA robot$r: its bridge is found" "^FAIL /robot$r/heha_robot_bridge is not running"
  hasnot "HEHA robot$r: our planner and auction are not asked for" "^FAIL /robot$r/\(coop_node\|gbplanner_node\) is not running"
  hasnot "HEHA robot$r: no planner fence line, no auction lines" "robot$r \(planner checks the fence\|coop_keep_homing\|time_budget_limit\)"
  has "HEHA robot$r: team" "^ok   robot$r HEHA team = robot1,robot2"
  has "HEHA robot$r: mask poses over the link" "^ok   robot$r teammate poses for HEHA's mask come = link"
done
has "HEHA: the link is the run's" "^ok   HEHA's link = relay"; has "HEHA: the relay has its names" "^ok   the link relay carries HEHA's messages"
has "HEHA: the drone is a beacon" "^ok   robot3 sends its pose to the HEHA robots only = beacon"
hasnot "HEHA: no node of the team planner is missing" "^FAIL /heha"
has "HEHA: robot3 on our planner is checked as before" "robot3 coop_keep_homing"
state "heha heha gbplanner" relay ''; o=$(out); has "HEHA: its parameter file is the scene's" "^ok   HEHA's parameter file = campus.yaml"
state "heha heha gbplanner" relay "extra.append('SKID_HEHA_BOX=fence')"; o=$(out); has "HEHA: the scene's own file where the fence's box was asked for is named" "^FAIL HEHA's parameter file"
state "heha heha gbplanner" relay "N.remove('/heha/planner_node')"; o=$(out); has "HEHA: a missing team planner is named" "^FAIL /heha/planner_node is not running"
state "heha heha gbplanner" relay "N.remove('/heha_solo/robot2/planner_node')"; o=$(out); has "HEHA: a missing own planner before the merge is named" "^FAIL /heha_solo/robot2/planner_node is not running"
state "heha heha gbplanner" relay "del P['/skid_link_relay/extra_directed']"; o=$(out); has "HEHA: a relay without its names is named" "^FAIL the link relay carries HEHA's messages"
state "heha heha gbplanner" relay "N.remove('/robot3/heha_robot_bridge')"; o=$(out); has "HEHA: a missing beacon is named" "^FAIL /robot3/heha_robot_bridge is not running"
state "heha heha gbplanner" relay "N.append('/robot2/coop_node')"; o=$(out); has "HEHA: our auction beside it is named" "^FAIL /robot2/coop_node runs beside the baseline planner"
state "heha heha gbplanner" ideal ''; o=$(out); has "HEHA ideal: link shown" "^ok   HEHA's link = ideal"; has "HEHA ideal: the relay has none of its names" "^ok   the link relay carries HEHA's messages = \[\]"; has "HEHA ideal: mask poses read directly" "mask come = direct"
state "cute gbplanner gbplanner" relay "N.append('/heha/planner_node')"; o=$(out); has "our planners: a HEHA planner is named" "^FAIL /heha/planner_node runs without a HEHA robot"
fi
if [ "$part" = 3 ]; then
# M-TARE (SKID_BASELINE_TEAM=mtare): the planners of the team, with their numbers, kTestID, grid, inputs, link
MT="
for r in (1,2):
    b='/robot%d/sensor_coverage_planner/tare_planner_node'%r; N.remove(b)
    for k in [k for k in P if k.startswith(b)]: del P[k]
    b='/robot%d/mtare/sensor_coverage_planner/tare_planner_node'%r; N+=[b,'/robot%d/mtare/frame'%r]
    del T['/robot%d/sensor_coverage_planner/exploration_finish'%r]; T['/robot%d/mtare/exploration_finish'%r]=[[b],['/robot%d/exploration_end'%r]]
    P[b+'/robot_id']=r-1; P[b+'/kRobotNum']=2; P[b+'/kTestID']='1002124'; P[b+'/kRelayComms']=True; P[b+'/kRendezvous']=False; P[b+'/kUseTimeBudget']=False; P[b+'/kExtendWayPoint']=True; P[b+'/kUseTerrainHeight']=True
    P[b+'/kGridWorldCenterX']=0.0; P[b+'/kGridWorldCenterY']=0.0; P[b+'/kGridWorldCenterZ']=0.0
    P[b+'/sub_state_estimation_topic_']='/robot%d/mtare/frame/odometry'%r; P[b+'/sub_registered_scan_topic_']='/robot%d/mtare/frame/scan'%r; P[b+'/sub_viewpoint_boundary_topic_']='/robot%d/mtare/frame/viewpoint_boundary'%r
    P[b+'/config_environment']='campus'; P['/robot%d/mtare/frame/ground_under_start'%r]=0.0
    P['/robot%d/mtare/frame/link'%r]='relay'; P['/robot%d/mtare/frame/range_m'%r]=124
    P['/robot%d/mtare/frame/sensor_above_origin'%r]=(0.4877,0.45)[r-1]; P['/robot%d/sensor_above_base'%r]=(0.4877,0.45)[r-1]; P['/robot%d/mtare/frame/sensor_above_ground'%r]=(0.72249,1.04)[r-1]
P['/robot2/mtare/sensor_coverage_planner/tare_planner_node/kViewPointHeightFromTerrain']=1.04; P['/robot2/art_nav_adapter/sensor_height_m']=1.04
P['/skid_link_relay/extra_broadcast']=['mtare_exploration_info','mtare_position']
extra+=['SKID_BASELINE_TEAM=mtare','SKID_BASELINE_TEAM_ROBOTS=robot1,robot2','SKID_BASELINE_TEAM_LINK=relay','SKID_BASELINE_TEAM_RANGE_M=124','SKID_BASELINE_TEAM_GRID_CENTER=0,0,0','SKID_TARE_VIEWPOINT_HEIGHT=auto','SKID_ANYMAL_CONTROLLER=tbai','SKID_R2_PLATFORM=anymal_c']
"
no_auction M-TARE "tare tare gbplanner" "$MT"
state "tare tare gbplanner" relay "$MT"; log "$(both 124)"; o=$(out)
hasnot "M-TARE: nothing fails in a start as the launch files give it" "^FAIL .*\(M-TARE\|mtare\|viewpoint height\)"
has "M-TARE: the second robot's number" "^ok   robot2 M-TARE number in the team robot1,robot2 = 1"
has "M-TARE: kTestID" "^ok   robot1 M-TARE kTestID (method 1 = pursuit, robots, range m) = 1002124"
has "M-TARE: the relay carries the messages" "^ok   the link relay carries robot2's M-TARE messages"
has "M-TARE: the planners' own range lines are counted" "^ok   M-TARE planners that printed 'Comms Range: 124' = 2"
has "M-TARE: the team manager's range is counted" "^ok   M-TARE planners whose team manager printed 'kCommsRange: 124'"
has "M-TARE: the frame's height starts where the odometry starts" "^ok   robot1 shared frame: LiDAR above the model origin = what its odometry starts with = 0.4877"
has "M-TARE: the environment file is the scene's" "^ok   robot2 M-TARE environment file = campus"
has "M-TARE: campus is level under the start points" "^ok   robot2 shared frame: height of the ground under its start point .* = 0.0"
has "M-TARE: the ANYmal's height above the ground is ART's" "^ok   robot2 shared frame: LiDAR above the ground = ART's sensor_height_m = 1.04"
has "M-TARE: the ANYmal's viewpoint height is its LiDAR's" "^ok   robot2 viewpoint height = the LiDAR's height above the ground (ART's sensor_height_m) = 1.04"
state "tare tare gbplanner" relay "$MT"; log "$(both 30)"; o=$(out); has "M-TARE: planners that printed another range are named" "^FAIL M-TARE planners that printed 'Comms Range: 124' = '0'"
state "tare tare gbplanner" relay "$MT
P['/robot2/mtare/sensor_coverage_planner/tare_planner_node/kTestID']='0002'"; log "$(both 124)"; o=$(out); has "M-TARE: another kTestID is named" "^FAIL robot2 M-TARE kTestID"
state "tare tare gbplanner" relay "$MT
N.remove('/robot1/mtare/frame')"; log "$(both 124)"; o=$(out); has "M-TARE: a missing frame node is named" "^FAIL /robot1/mtare/frame is not running"
state "tare tare gbplanner" relay "$MT
N.append('/robot1/sensor_coverage_planner/tare_planner_node')"; log "$(both 124)"; o=$(out); has "M-TARE: TARE alone beside it is named" "^FAIL /robot1/sensor_coverage_planner/tare_planner_node (TARE alone) runs beside M-TARE"
state "tare tare gbplanner" relay "$MT
P['/skid_link_relay/extra_broadcast']=[]"; log "$(both 124)"; o=$(out); has "M-TARE: a relay without the names is named" "^FAIL the link relay carries robot1's M-TARE messages"
state "tare tare gbplanner" relay "$MT
P['/robot2/mtare/sensor_coverage_planner/tare_planner_node/kViewPointHeightFromTerrain']=0.88"; log "$(both 124)"; o=$(out); has "M-TARE: the ANYmal's old viewpoint height is named" "^FAIL robot2 viewpoint height"
state "tare tare gbplanner" relay "$MT
P['/robot2/mtare/frame/sensor_above_ground']=0.88"; log "$(both 124)"; o=$(out); has "M-TARE: another height of the ANYmal above the ground is named" "^FAIL robot2 shared frame: LiDAR above the ground"
# SKID_TARE_EXTEND_WAYPOINT=auto: false for the robot on ART (robot2), the file's true for the other
state "tare tare gbplanner" relay "$MT
extra+=['SKID_TARE_ENVIRONMENT=tunnel','SKID_TARE_TERRAIN_HEIGHT=true']
for r in (1,2): P['/robot%d/mtare/sensor_coverage_planner/tare_planner_node/config_environment'%r]='tunnel'; P['/robot%d/mtare/frame/ground_under_start'%r]=(-0.734,0.739)[r-1]"; sed -i 's/^SKID_SCENE=.*/SKID_SCENE=mine/' "$t/scene_profile_env.txt"; log "$(both 124)"; o=$(out)
has "M-TARE in the mine: the file the run names" "^ok   robot1 M-TARE environment file = tunnel"
has "M-TARE in the mine: viewpoints follow the ground" "^ok   robot1 M-TARE: viewpoints follow the height of the ground .* = true"
has "M-TARE in the mine: the ground under the Scout's start" "^ok   robot1 shared frame: height of the ground under its start point .* = -0.734"
has "M-TARE in the mine: the ground under the ANYmal's start" "^ok   robot2 shared frame: height of the ground under its start point .* = 0.739"
state "tare tare gbplanner" relay "$MT"; sed -i 's/^SKID_SCENE=.*/SKID_SCENE=mine/' "$t/scene_profile_env.txt"; log "$(both 124)"; o=$(out)
has "M-TARE in the mine: a frame that takes the ground as level is named" "^FAIL robot2 shared frame: height of the ground under its start point"
has "M-TARE in the mine: another file is named" "^FAIL robot2 M-TARE environment file = 'campus'"
state "tare tare gbplanner" relay "$MT
extra+=['SKID_TARE_ENVIRONMENT=tunnel','SKID_TARE_TERRAIN_HEIGHT=true']; P['/robot2/mtare/sensor_coverage_planner/tare_planner_node/kUseTerrainHeight']=False"; log "$(both 124)"; o=$(out)
has "M-TARE: a planner that kept the file's terrain height is named" "^FAIL robot2 M-TARE: viewpoints follow the height of the ground"
state "tare tare gbplanner" relay "$MT
extra.append('SKID_TARE_ENVIRONMENT=tunnel')"; log "$(both 124)"; o=$(out)
has "M-TARE: a terrain height nobody set is named against the file's" "^FAIL robot1 M-TARE: viewpoints follow the height of the ground .* = 'true' (decided 'false')"
state "tare tare gbplanner" relay "$MT
$(printf "$AUTO" 'mtare/')"; log "$(both 124)"; o=$(out); has "M-TARE, push-out auto: off for the robot on ART" "^ok   robot2 M-TARE: the waypoint is pushed out to 8 m .* = false"; has "M-TARE, push-out auto: the file's for the Scout" "^ok   robot1 M-TARE: the waypoint is pushed out to 8 m .* = true"
fi
if [ "$part" = 4 ]; then
# MUI-TARE, re-implemented (SKID_BASELINE_TEAM=muitare): TARE with the team interface per robot, its helper, and on the
# robot that carries the server the team's planner and the merge stage
no_auction MUI-TARE "tare tare gbplanner" "$MU"
state "tare tare gbplanner" relay "$MU"; started; o=$(out)
has "MUI-TARE: the end of the exploration is upstream's own rule when nothing is said" "^ok   robot2 MUI-TARE: when its exploration is over (skid_exploration_end; SKID_TARE_END=) = upstream"
hasnot "MUI-TARE: nothing fails in a start as the launch files give it" "^FAIL .*\(MUI-TARE\|muitare\|viewpoint height\|TARE\)"
has "MUI-TARE: the planner is TARE with the team interface, upstream's file" "^ok   robot2 MUI-TARE planner: source, environment file, package = upstream campus 1"
has "MUI-TARE: the hold time" "^ok   robot1 MUI-TARE: seconds without the server after which the robot plans alone = 10"
has "MUI-TARE: the waypoint goes through the helper" "^ok   robot2 MUI-TARE: TARE's waypoint goes through the helper"
has "MUI-TARE: a cell the navigation gives up on is blocked, by default" "^ok   robot2 MUI-TARE helper: a cell the navigation gives up on is blocked for this robot .* = true"
state "tare tare gbplanner" relay "$MU
$(printf "$AUTO" '')"; started; o=$(out); has "MUI-TARE, push-out auto: off for the robot on ART" "^ok   robot2 MUI-TARE: the waypoint is pushed out to 8 m .* = false"; has "MUI-TARE, push-out auto: the file's for the Scout" "^ok   robot1 MUI-TARE: the waypoint is pushed out to 8 m .* = true"
has "MUI-TARE: the server's team and link" "^ok   MUI-TARE server on robot1: team and link = robot1,robot2 relay"
has "MUI-TARE: the merge stage started with its registration program" "^ok   MUI-TARE merge stage printed its start line"
has "MUI-TARE: the relay carries the messages" "^ok   the link relay carries MUI-TARE's messages"
has "MUI-TARE: the ANYmal's viewpoint height is its LiDAR's" "^ok   robot2 viewpoint height = the LiDAR's height above the ground (ART's sensor_height_m) = 1.04"
has "MUI-TARE: the end flag reaches the log" "^ok   robot2 end-of-exploration flag: from the planner / to the log = 1/1"
hasnot "MUI-TARE: M-TARE's lines are not asked" "M-TARE"
state "tare tare gbplanner" relay "$MU
N.remove('/robot1/muitare_merge')"; started; o=$(out); has "MUI-TARE: a missing merge stage is named" "^FAIL /robot1/muitare_merge is not running"
state "tare tare gbplanner" relay "$MU
N.remove('/robot2/muitare_agent')"; started; o=$(out); has "MUI-TARE: a missing helper is named" "^FAIL /robot2/muitare_agent is not running"
state "tare tare gbplanner" relay "$MU
N.append('/robot2/muitare_server')"; started; o=$(out); has "MUI-TARE: a second server is named" "^FAIL /robot2/muitare_server runs on a robot that does not carry the server"
state "tare tare gbplanner" relay "$MU
P['/robot2/sensor_coverage_planner/tare_planner_node/config_environment_file']='/baseline_ws/src/baselines/another/src/tare_planner/config/campus.yaml'"; started; o=$(out); has "MUI-TARE: TARE without the team interface in its place is named" "^FAIL robot2 MUI-TARE planner: source, environment file, package"
state "tare tare gbplanner" relay "$MU
P['/robot1/sensor_coverage_planner/tare_planner_node/pub_waypoint_topic_']='/robot1/way_point_raw_frame_raw'"; started; o=$(out); has "MUI-TARE: a planner that bypasses the helper is named" "^FAIL robot1 MUI-TARE: TARE's waypoint goes through the helper"
state "tare tare gbplanner" relay "$MU
P['/robot2/muitare_agent/block_cells']=False"; started; o=$(out); has "MUI-TARE: a helper that blocks no cell while the switch is on is named" "^FAIL robot2 MUI-TARE helper: a cell the navigation gives up on"
state "tare tare gbplanner" relay "$MU
P['/robot1/muitare_agent/block_cells']=False; P['/robot2/muitare_agent/block_cells']=False; extra.append('SKID_BASELINE_TEAM_CELL_BLOCK=off')"; started; o=$(out); hasnot "MUI-TARE: switched off on both sides is no failure" "^FAIL .*MUI-TARE helper"
state "tare tare gbplanner" relay "$MU
P['/skid_link_relay/extra_directed']=[]"; started; o=$(out); has "MUI-TARE: a relay without the names is named" "^FAIL the link relay carries MUI-TARE's messages"
state "tare tare gbplanner" relay "$MU"; log 'nothing'; o=$(out); has "MUI-TARE: a merge stage that did not start is named" "^FAIL MUI-TARE merge stage printed its start line"
state "tare tare gbplanner" relay "$MU
extra[extra.index('SKID_MATCHER=solid')]='SKID_MATCHER=inlier'"; started; o=$(out); has "MUI-TARE: another matcher is named" "^FAIL MUI-TARE: the matcher whose keyframes carry the place descriptor"
fi
if [ "$part" = 6 ]; then
# what both TARE teams share, asked of MUI-TARE
state "tare tare gbplanner" relay "$MU
N.remove('/robot1/tare_inputs')"; started; o=$(out); has "MUI-TARE: a missing fence and scan node is named" "^FAIL /robot1/tare_inputs is not running"
state "tare tare gbplanner" relay "$MU
N.remove('/robot2/exploration_end')"; started; o=$(out); has "MUI-TARE: a missing end-of-exploration log is named" "^FAIL /robot2/exploration_end is not running"
state "tare tare gbplanner" relay "$MU
T['/robot1/sensor_coverage_planner/exploration_finish'][0].clear()"; started; o=$(out); has "MUI-TARE: an end flag nobody gives is named" "^FAIL robot1 end-of-exploration flag: from the planner / to the log = '0/1'"
state "tare tare gbplanner" relay "$MU
N.append('/robot1/gbplanner_node')"; started; o=$(out); has "MUI-TARE: our planner beside it is named" "^FAIL /robot1/gbplanner_node runs beside the baseline planner"
# the mine: upstream has no file of that name, run_scene.sh names tunnel's (SKID_TARE_ENVIRONMENT)
mine() { state "tare tare gbplanner" relay "$1
extra+=['SKID_TARE_ENVIRONMENT=tunnel','SKID_TARE_TERRAIN_HEIGHT=true']
for r in (1,2): P['/robot%d/sensor_coverage_planner/tare_planner_node/config_environment'%r]='$2'"; sed -i 's/^SKID_SCENE=.*/SKID_SCENE=mine/' "$t/scene_profile_env.txt"; started; o=$(out); }
mine "$MU" tunnel; has "MUI-TARE in the mine: the file the run names" "^ok   robot2 MUI-TARE planner: source, environment file, package = upstream tunnel 1"
has "MUI-TARE in the mine: viewpoints follow the ground" "^ok   robot2 MUI-TARE: viewpoints follow the height of the ground .* = true"
mine "$MU" campus; has "MUI-TARE in the mine: another file is named" "^FAIL robot2 MUI-TARE planner: source, environment file, package"
# Every baseline planner: a waypoint the environment's frame relay refused (another frame name than its line takes) fails the
# start; TARE family: the first waypoint after the relay is said, none yet is a warning; the merge stage's start line is read
# from the node's own log file (a Python node's lines are not in launch.log during a run).
state "tare tare gbplanner" relay "$MU"; mkdir -p "$t/ros_logs/x"; started; mv "$t/launch.log" "$t/ros_logs/x/robot1-muitare_merge-25.log"
log '[WARN] [1.0, 2.0]: Rejected PointStamped on /robot2/way_point_raw_frame_raw due to frame/data contract'
echo '{"t": 8.0, "event": "start"}' > "$t/robot2_exploration_end.jsonl"; printf '%s\n' '{"t": 8.0, "event": "start"}' '{"t": 9.5, "event": "waypoint"}' > "$t/robot1_exploration_end.jsonl"; o=$(out)
has "a waypoint the frame relay refused is named" "^FAIL robot2 waypoints the frame relay refused (launch.log) = '1' (decided '0')"
has "a robot whose waypoints pass" "^ok   robot1 waypoints the frame relay refused (launch.log) = 0"
has "the first waypoint after the relay is said" "^ok   robot1: a waypoint has arrived after the frame relay"
has "none yet is a warning, not a failure" "^WARN robot2: no waypoint after the frame relay yet"
has "the merge stage's start line is read from its own log file" "^ok   MUI-TARE merge stage printed its start line"
hasnot "the drone on our planner has no such line" "robot3 waypoints the frame relay refused"
rm -r "$t/ros_logs" "$t"/robot?_exploration_end.jsonl
state "mgg mgg gbplanner" relay ''; log 'nothing'; o=$(out); has "MGG: the refused count is asked for" "^ok   robot1 waypoints the frame relay refused (launch.log) = 0"
hasnot "MGG: no line about a TARE end log" "a waypoint .* after the frame relay"
state "heha heha gbplanner" relay ''; o=$(out); has "HEHA: the refused count is asked for" "^ok   robot2 waypoints the frame relay refused (launch.log) = 0"
fi
[ "$fail" = 0 ] && echo PASS || { echo FAILED; exit 1; }
