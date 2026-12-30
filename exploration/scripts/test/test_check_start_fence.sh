#!/usr/bin/env bash
# The fence lines of check_start.sh for every scene, with stand-ins for rosparam and rosnode (no ROS, nothing is started):
# a right start gives no FAIL, and each way a fence can be wrong gives one. In the HERCULES scene city only the drone's planner has the fence (the
# border stops the others), the auction of all three; town has none.
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); t=$(mktemp -d); trap 'rm -r "$t"' EXIT; fail=0
# stand-ins that read files: ros/nodes, ros/params, and one file per parameter with ~ for /
printf '#!/bin/bash\n[ "$1" = list ] && exec cat "%s/ros/params"; f="%s/ros/${2//\\//\\~}"; [ -f "$f" ] && cat "$f"\n' "$t" "$t" > "$t/rosparam"
printf '#!/bin/bash\ncat "%s/ros/nodes"\n' "$t" > "$t/rosnode"; chmod +x "$t"/ros*
# state SCENE FENCE(on|off) CHANGE: what a start of the scene looks like with the fence on or off, then CHANGE (python on N nodes, P parameters, C corners in the auction's logs)
state() {
  python3 - "$t" "$here" "$@" <<'P'
import json,os,shutil,sys,yaml
t,here,scene,fence,change=sys.argv[1:]; R=(1,2,3); N=[]; P={}; C={r:0 for r in R}; hercules=scene in ('town','city')
F=yaml.safe_load(open(here+'/../envs/'+('hercules/ros1/config/fence_city.yaml' if hercules else 'gazebo/ros1/config/scene_fence.yaml')))
for r in R:
    P['/robot%d/gbplanner_node/PlanningParams/geofence_checking_enable'%r]=fence=='on' or r==2   # robot2 drives with ART: always on
    if fence=='on': P['/robot%d/coop_node/fence_area'%r]=F['fence_area']; C[r]=len(F['fence_area'])
    if fence=='on' and (r==3 or not hercules): N.append('/robot%d/scene_fence'%r); P['/robot%d/scene_fence/keep_in'%r]=F['keep_in']
exec(change)
shutil.rmtree(t+'/ros',ignore_errors=True); os.mkdir(t+'/ros'); open(t+'/ros/nodes','w').write('\n'.join(N or ['/x'])+'\n'); open(t+'/ros/params','w').write('\n'.join(P)+'\n')
for k,v in P.items(): open(t+'/ros/'+k.replace('/','~'),'w').write(yaml.safe_dump(v).replace('\n...',''))
for r in R: open(t+'/coop_cbba_robot%d.jsonl'%r,'w').write(json.dumps({'event':'start','data':{'region_fence_points':C[r]}})+'\n')
open(t+'/scene_profile_env.txt','w').write('SKID_SCENE=%s\nSKID_R1_NAV=direct\nSKID_R2_NAV=art\nSKID_R2_ROBOT=anymal_d\n'%('hercules_'*hercules+scene)); open(t+'/runtime_env.txt','w').write('ROS_MASTER_URI=http://127.0.0.1:1\n')
P
}
lines() { SKID_ROS_SETUP=/dev/null PATH="$t:$PATH" bash "$here/run/check_start.sh" "$t" 2>/dev/null | grep -i fence | grep -v ' setting '; }
right() { state "$1" "$2" "$3"; o=$(lines); [ "$(grep -c '^ok' <<< "$o")" = 9 ] && ! grep -q '^FAIL' <<< "$o" && echo "ok: $1, $4" || { echo "FAIL: $1, $4:"; grep -v '^ok' <<< "$o"; fail=1; }; }
# wrong SCENE FENCE CHANGE WHAT ROBOTS...: exactly these robots get a FAIL
wrong() { state "$1" "$2" "$3"; o=$(lines); w=$(grep '^FAIL' <<< "$o" | grep -oE 'robot[0-9]' | sort -u | tr -d 'robt\n'); [ "$w" = "$5" ] && echo "ok: $1, $4 is found" || { echo "FAIL: $1, $4: robots named '$w', wanted '$5'"; fail=1; }; }
right campus on '' 'fence on'; right city on '' 'fence on'; for s in mine indoor tunnel town; do right $s off '' 'no fence'; done
for a in "1 2 3" "2 3 1" "3 1 2"; do read -r x y z <<< "$a"
  wrong campus on "N.remove('/robot$x/scene_fence')" "robot$x without its fence" $x
  wrong campus on "P['/robot$y/scene_fence/keep_in']=[[0,0],[9,0],[9,9]]; C[$z]=0" "robot$y with another polygon and robot$z's auction without one" "$(printf '%s\n' $y $z | sort | tr -d '\n')"; done
for s in mine indoor tunnel town; do wrong $s off "N+=['/robot%d/scene_fence'%r for r in R]; P.update({'/robot%d/scene_fence/keep_in'%r:F['keep_in'] for r in R})" 'a fence given to all' 123; done
wrong campus on "P['/robot2/gbplanner_node/PlanningParams/geofence_checking_enable']=False" "robot2's planner that does not look at it" 2
wrong mine off "P['/robot1/gbplanner_node/PlanningParams/geofence_checking_enable']=True" "robot1's planner with the check on" 1
wrong campus off '' 'a start with no fence at all' 123; wrong city off '' 'a start with no fence at all' 123
wrong city on "N.remove('/robot3/scene_fence')" 'the drone without its fence' 3
wrong city on "P['/robot3/scene_fence/keep_in']=[[0,0],[9,0],[9,9]]; C[2]=0" "the drone with another polygon and robot2's auction without one" 23
wrong city on "N.append('/robot1/scene_fence'); P['/robot1/scene_fence/keep_in']=F['keep_in']" "the drone's fence given to the Husky too" 1
exit $fail
