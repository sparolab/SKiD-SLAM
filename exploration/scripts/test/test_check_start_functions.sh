#!/usr/bin/env bash
# The lines of check_start.sh about the functions that act on one kind of robot (body options, look first, start turn, live obstacles, edge ends, way along
# the global path, the way that is kept, the drone's way out by time, its log and its heights over objects) and about the sizes and limits of a robot, in Gazebo and in HERCULES. With stand-ins for
# rosparam and rosnode (no ROS, nothing is started): a start with the values of start_check/ gives no FAIL, one that is not gives one for each line.
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); t=$(mktemp -d); trap 'rm -r "$t"' EXIT; fail=0
printf '#!/bin/bash\n[ "$1" = list ] && exec cat "%s/ros/params"; f="%s/ros/${2//\\//\\~}"; [ -f "$f" ] && cat "$f"\n' "$t" "$t" > "$t/rosparam"
printf '#!/bin/bash\ncat "%s/ros/nodes"\n' "$t" > "$t/rosnode"; chmod +x "$t"/ros*
# state SCENE CHANGE [NAME=VALUE...]: what a right start looks like (the scene's lists, then these values), then CHANGE (python on N nodes, P parameters)
state() {
  python3 - "$t" "$here/run/start_check" "$@" <<'P'
import os,shutil,sys
t,lists,scene,change=sys.argv[1:5]; hercules=scene in ('town','city'); V={}
for f in ('common',scene):
    V.update(l.strip().split('=',1) for l in open('%s/%s.env'%(lists,f)) if l.startswith(('SKID_','HERCULES_')))
V.update(x.split('=',1) for x in sys.argv[5:])
on=lambda k: V.get(k)=='on'; ahead=not hercules                        # the Go2's LiDAR sees all round, the ANYmal's forward only
number=lambda k,off: off if V.get(k) in (None,'','off') else float(V[k])
follow=V.get('SKID_LOCAL_NAV_FOLLOW_PATH','off').split(','); N=['/x']; P={}
for k,o in (('Margin','SKID_SCOUT_BODY_CHECK_M'),('Room','SKID_SCOUT_BODY_ROOM_M'),('MateAhead','SKID_SCOUT_MATE_AHEAD_S')): P['/robot1/localPlanner/bodyCheck'+k]=number(o,-1.0)
for r in ('robot1','robot2'):
    P['/%s/gbplanner_node/PlanningParams/edge_ends_on_map'%r]=on('SKID_GB_EDGE_ENDS_ON_MAP'); P['/%s/gbplanner_node/PlanningParams/local_nav_follow_path'%r]=r in follow
P['/robot2/art_nav_adapter/live_obstacles']=on('SKID_ART_LIVE_OBSTACLES'); P['/robot2/art_nav_adapter/look_first']=on('SKID_ART_LOOK_FIRST'); P['/robot2/art_nav_adapter/look_at_goal']=ahead
P['/robot2/art_nav_adapter/keep_way']=on('SKID_ART_KEEP_WAY')
if ahead and on('SKID_ANYMAL_START_LOOK_AROUND'): N.append('/robot2/start_look_around')
S='/robot2/art_planner/planner/slope/max_'; P[S+'cross_deg']=number('SKID_ART_SLOPE_CROSS_DEG',10.0); P[S+'along_deg']=number('SKID_ART_SLOPE_ALONG_DEG',12.0)
A='/robot3/aerial_navigation/'; P[A+'escape_by_time_enabled']=P['/robot3/coop_node/stuck_word']=on('SKID_AERIAL_ESCAPE_BY_TIME')
P[A+'nearby_ground']=on('SKID_DRONE_NEARBY_GROUND')
P[A+'body_radius']=number('SKID_AERIAL_BODY_RADIUS_M',0.55); P[A+'min_agl']=number('SKID_DRONE_MIN_AGL',0.8)
if on('SKID_AERIAL_COMMAND_LOG'): N.append('/robot3/aerial_command_log')
if hercules:
    N+=['/hercules_bridge','/start_signal','/robot3/drone_command']; P['/robot3/drone_command/early_braking']=on('SKID_AERIAL_EARLY_BRAKING')
    if on('HERCULES_DRONE_REGISTRATION_FULL_VIEW'): N.append('/robot3/registration_view')
right=dict(P); toggle=lambda n: N.remove(n) if n in N else N.append(n)
exec(change)
shutil.rmtree(t+'/ros',ignore_errors=True); os.mkdir(t+'/ros'); open(t+'/ros/nodes','w').write('\n'.join(N)+'\n'); open(t+'/ros/params','w').write('\n'.join(P)+'\n')
for k,v in P.items(): open(t+'/ros/'+k.replace('/','~'),'w').write(('true' if v else 'false') if isinstance(v,bool) else str(v))
open(t+'/scene_profile_env.txt','w').write('SKID_SCENE=%s\nSKID_R1_NAV=direct\nSKID_R2_NAV=art\nSKID_R2_ROBOT=anymal_d\nSKID_R2_LIDAR=%s\n'%('hercules_'*hercules+scene,'avia' if ahead else 'mid360')); open(t+'/runtime_env.txt','w').write('ROS_MASTER_URI=http://127.0.0.1:1\n')
P
}
ABOUT='local planner|edge ends|global path itself|live obstacles|keeps its way|looks along|turns once|escape by time|is stuck|counts its height|commands recorded|body radius|lowest flight|slope limits|command leads|all its rings|(/hercules_bridge|/start_signal|/robot3/drone_command) is not'
lines() { local r=() x; for x in "$@"; do r+=(--require "$x"); done; SKID_ROS_SETUP=/dev/null PATH="$t:$PATH" bash "$here/run/check_start.sh" "${r[@]}" "$t" 2>/dev/null | grep -E "$ABOUT" | grep -v ' setting '; }
right() { state "$1" "" "${@:4}"; o=$(lines "${@:4}"); [ "$(grep -c '^ok' <<< "$o")" = "$2" ] && ! grep -q '^FAIL' <<< "$o" && echo "ok: $1, $3" || { echo "FAIL: $1, $3:"; echo "$o"; fail=1; }; }
# wrong SCENE CHANGE WHAT NUMBER [TEXT]: so many FAIL lines, all of them with this text
wrong() { state "$1" "$2"; o=$(lines | grep '^FAIL'); [ "$(grep -c . <<< "$o")" = "$4" ] && [ "$(grep -c -- "${5:-}" <<< "$o")" = "$4" ] && echo "ok: $1, $3 is found" || { echo "FAIL: $1, $3: wanted $4 lines"; echo "$o"; fail=1; }; }
OTHERS="P.update({k: (not v) if isinstance(v,bool) else v+1.5 for k,v in P.items() if not k.endswith('look_at_goal')})
for n in ('/robot2/start_look_around','/robot3/aerial_command_log'): toggle(n)"
OFF=(SKID_SCOUT_BODY_CHECK_M=off SKID_SCOUT_BODY_ROOM_M=off SKID_SCOUT_MATE_AHEAD_S=off SKID_GB_EDGE_ENDS_ON_MAP=off SKID_LOCAL_NAV_FOLLOW_PATH=off SKID_ART_LIVE_OBSTACLES=off
  SKID_ART_LOOK_FIRST=off SKID_ART_KEEP_WAY=off SKID_ANYMAL_START_LOOK_AROUND=off SKID_AERIAL_ESCAPE_BY_TIME=off SKID_AERIAL_COMMAND_LOG=off SKID_DRONE_NEARBY_GROUND=off)
right mine 18 'as decided'; right town 20 'as decided'
right mine 18 'every function off and decided so' "${OFF[@]}"; right town 20 'the functions off and decided so' "${OFF[@]}"
# named WANTED WHAT NAME=VALUE...: the lines about the settings of a run that was started with these values (as run_scene.sh hands them on: off is 0 for the retry of
# a meeting and nothing for a body option), with each of the thirteen functions named to the check as off
ALL=(SKID_MEET_DIRECT_RETRY_S=off "${OFF[@]}"); ONE="setting ($(IFS='|'; echo "${ALL[*]%%=*}"))[= ]"
BLOCKS=$(sed -n '/^# >>> meet direct retry/,/^# <<< meet direct retry/p; /^# >>> body options/,/^# <<< body options/p' "$here/run_scene.sh")
named() { state mine ''; env -i PATH="$PATH" "${@:3}" bash -c "$BLOCKS"$'\nenv' | grep '^SKID_' >> "$t/scene_profile_env.txt"; r=(); for x in "${ALL[@]}"; do r+=(--require "$x"); done
  o=$(SKID_ROS_SETUP=/dev/null PATH="$t:$PATH" bash "$here/run/check_start.sh" "${r[@]}" "$t" 2>/dev/null | grep -E "$ONE")
  [ "$(grep -c "^$1 " <<< "$o")" = 13 ] && [ "$(wc -l <<< "$o")" = 13 ] && echo "ok: $2 gives $1" || { echo "FAIL: $2: wanted $1 13 times"; echo "$o"; fail=1; }; }
named ok 'each function off in the run and named as off' "${ALL[@]}"
named FAIL 'each function on in the run and named as off' $(grep -E "^($(IFS='|'; echo "${ALL[*]%%=*}"))=" "$here/run/start_check/common.env")
timeout 20 bash "$here/run/check_start.sh" --require 2>/dev/null; [ $? = 2 ] && echo 'ok: --require without a value ends' || { echo 'FAIL: --require without a value does not end'; fail=1; }
wrong mine "$OTHERS" 'every function, size and limit set differently' 18
# the Go2 sees all round: that look_first is set differently changes nothing on it, and a start turn is wrong
wrong town "$OTHERS
toggle('/robot3/registration_view')" 'every function, size and limit set differently' 19
wrong mine "P['/robot2/gbplanner_node/PlanningParams/edge_ends_on_map']^=True; P['/robot2/art_planner/planner/slope/max_along_deg']=12.5" "robot2's planner and slope limit alone" 2 robot2
wrong city "[N.remove(n) for n in ('/hercules_bridge','/start_signal','/robot3/drone_command')]" 'the nodes to the simulator missing' 3 'is not running'
# adaptive VALUE REQUIRED(or '') WANTED: no node is asked for SKID_RSSI_ADAPTIVE, only the run's settings are compared; off without --require is found
adaptive() { state mine ''; sed -i '/^SKID_RSSI_ADAPTIVE=/d' "$t/scene_profile_env.txt"; [ "$1" = none ] || echo "SKID_RSSI_ADAPTIVE=$1" >> "$t/scene_profile_env.txt"
  o=$(SKID_ROS_SETUP=/dev/null PATH="$t:$PATH" bash "$here/run/check_start.sh" ${2:+--require "SKID_RSSI_ADAPTIVE=$2"} "$t" 2>/dev/null | grep 'setting SKID_RSSI_ADAPTIVE')
  [ "${o%% *}" = "$3" ] && echo "ok: SKID_RSSI_ADAPTIVE $1${2:+ with --require $2} gives $3" || { echo "FAIL: SKID_RSSI_ADAPTIVE $1${2:+ with --require $2}: '$o'"; fail=1; }; }
adaptive none '' FAIL; adaptive off '' FAIL; adaptive on '' ok; adaptive off off ok; adaptive on off FAIL
exit $fail
