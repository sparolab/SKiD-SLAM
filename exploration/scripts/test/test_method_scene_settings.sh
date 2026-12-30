#!/usr/bin/env bash
# A baseline method in a scene, through the settings and checks of run_scene.sh itself (its part between the "scene
# environment" marks, without the Gazebo case that looks for the world's mesh): what the loader gives for the scene's
# profile under the method's overlay is accepted, and on campus the result is the one of the method's own profile.
# No ROS, no simulator; an empty stand-in workspace satisfies the "is it installed" checks.
#   bash exploration/scripts/test/test_method_scene_settings.sh
set -uo pipefail
ROOT=$(cd "$(dirname "$0")/../.." && pwd); C=$ROOT/configs; M=$ROOT/baselines/methods; fail=0
t=$(mktemp -d); trap 'rm -rf "$t"' EXIT
mkdir -p "$t"/ws/devel/lib/{fast_lio,bievr_lio_ros1} "$t/ws/src/kiss_imu_ros1" "$t/kiss/configs/sim" "$t/kiss/kiss_imu_ros1/scripts" "$t/py"
cp /bin/true "$t/ws/devel/lib/fast_lio/fastlio_mapping"; cp /bin/true "$t/ws/devel/lib/bievr_lio_ros1/process_topics"
touch "$t/kiss/configs/sim/mid360.yaml" "$t/kiss/kiss_imu_ros1/scripts/kiss_imu_node.py"
python3 - "$ROOT/scripts/run_scene.sh" > "$t/block.sh" <<'PY'
import re, sys
s = open(sys.argv[1]).read()
a, b = s.index('# >>> scene environment'), s.index('# <<< scene environment')
s, n = re.subn(r'case "\$SKID_SCENE" in\n  mine\)\n.*?\nesac\n', '', s[a:b], count=1, flags=re.S)
assert n == 1 and 'SCENE_LAUNCH' not in s
print(s)
PY
is() { if [ "$2" = "$3" ]; then echo "ok: $1"; else echo "FAIL: $1: '$2', want '$3'"; fail=1; fi; }
# settings <profile> [<overlay>]: every SKID_ name after the loader and the block, or "rc=<n> <last message>" when refused
# CALLER: settings of the calling shell. HEHA's profile leaves its link to the caller (relay or ideal must be given).
settings() {
  env -i ${CALLER:-} PATH="$PATH" ROOT="$ROOT" SKID_WS="$t/ws" KISS_IMU_ROOT="$t/kiss" SKID_KISSIMU_PYTHONPATH="$t/py" SKID_RERUN_PYTHON=/bin/true \
    bash --norc -uc 'source "$ROOT/scripts/run/load_profile.sh"; load_profile "$@" || exit 9; cd "$ROOT"; source "$0" > /dev/null; env | grep "^SKID_" | LC_ALL=C sort' \
    "$t/block.sh" "$@" 2> "$t/err" || echo "rc=$? $(tail -1 "$t/err")"
}
value() { echo "$1" | sed -n "s/^$2=//p"; }
for m in mgg heha mtare muitare; do
  CALLER=; [ $m != heha ] || CALLER=SKID_HEHA_LINK=relay
  a=$(settings "$C/campus_$m.env"); b=$(settings "$C/campus.env" "$M/$m.env")
  case "$a" in rc=*|'') is "campus_$m.env is accepted" "$a" "settings" ;; *) is "$m on campus: the scene under the overlay ends in the settings of campus_$m.env ($(echo "$a" | wc -l) names)" "$(echo "$b" | md5sum)" "$(echo "$a" | md5sum)" ;; esac
done
CALLER=
is "heha on campus without a link named: refused, as with its own profile" "$(settings "$C/campus.env" "$M/heha.env" | cut -c1-55)" "$(settings "$C/campus_heha.env" | cut -c1-55)"
for scene in mine indoor tunnel; do
  ours=$(settings "$C/$scene.env")
  s=$(settings "$C/$scene.env" "$M/mgg.env")
  is "mgg in $scene: accepted, the team is the two ground robots" "$(value "$s" SKID_MGG_ROBOTS)" "robot1,robot2"
  is "mgg in $scene: the box is the scene's own" "$(value "$s" SKID_GB_BOUND_XY)" "$(value "$ours" SKID_GB_BOUND_XY)"
  is "mgg in $scene: the drone's planner is the scene's own" "$(value "$s" SKID_R3_PLANNER)" "$(value "$ours" SKID_R3_PLANNER)"
  s=$(settings "$C/$scene.env" "$M/muitare.env")
  is "mui_tare in $scene: accepted, team and server" "$(value "$s" SKID_BASELINE_TEAM)/$(value "$s" SKID_BASELINE_TEAM_ROBOTS)/$(value "$s" SKID_BASELINE_TEAM_SERVER)/$(value "$s" SKID_BASELINE_TEAM_LINK)" "muitare/robot1,robot2/robot1/relay"
  is "mui_tare in $scene: the environment file" "$(value "$s" SKID_TARE_ENVIRONMENT)" "$([ $scene = mine ] && echo tunnel)"
  # the pairs baselines/scenes.txt refuses are refused by the run's own checks as well
  s=$(CALLER=SKID_HEHA_LINK=relay settings "$C/$scene.env" "$M/heha.env")
  if [ $scene = mine ]; then is "heha in mine: refused by the run's check, no parameter file" "$(echo "$s" | grep -c "^rc=2 .*no HEHA parameter file for the scene 'mine'")" 1
  else is "heha in $scene: accepted, the team, its server and the box of the scene's file" "$(value "$s" SKID_HEHA_TEAM)/$(value "$s" SKID_HEHA_SERVER)/$(value "$s" SKID_HEHA_BOX)" "robot1,robot2/robot1/file"; fi
  s=$(settings "$C/$scene.env" "$M/mtare.env")
  if [ $scene = mine ]; then
    is "mtare in mine: refused by the run's check, no environment file" "$(echo "$s" | grep -c "^rc=2 SKID_BASELINE_TEAM=mtare: upstream M-TARE has no environment file for the mine")" 1
  else   # no fence there: the team by the profile's start poses, no boundary
    is "mtare in $scene: accepted without a fence, the team and its link" "$(value "$s" SKID_BASELINE_TEAM)/$(value "$s" SKID_BASELINE_TEAM_ROBOTS)/$(value "$s" SKID_BASELINE_TEAM_LINK)/$(value "$s" SKID_SCENE_FENCE)" "mtare/robot1,robot2/relay/off"
    is "mtare in $scene: the start poses are the scene's" "$(echo "$s" | grep -E '^SKID_R[12]_(X|Y|YAW)=' | md5sum)" "$(echo "$ours" | grep -E '^SKID_R[12]_(X|Y|YAW)=' | md5sum)"
    is "mtare in $scene: the start poses are six numbers" "$(echo "$s" | grep -cE '^SKID_R[12]_(X|Y|YAW)=-?[0-9]+(\.[0-9]+)?$')" 6
  fi
  # every scene value of the run is the scene's: only names of the method differ from our own run there
  s=$(settings "$C/$scene.env" "$M/mgg.env")
  is "mgg in $scene: start poses, robots and drone settings equal our own run's" "$(echo "$s" | grep -E '^SKID_(R[0-9]_(X|Y|Z|YAW|ROLL|PITCH|ROBOT|LIDAR|PLATFORM|MAX_SPEED)|ANYMAL_D_SPAWN|DRONE_|GB_AERIAL|SCENE|ROBOT_COUNT)' | md5sum)" "$(echo "$ours" | grep -E '^SKID_(R[0-9]_(X|Y|Z|YAW|ROLL|PITCH|ROBOT|LIDAR|PLATFORM|MAX_SPEED)|ANYMAL_D_SPAWN|DRONE_|GB_AERIAL|SCENE|ROBOT_COUNT)' | md5sum)"
done
[ $fail = 0 ] && echo "ALL OK" || { echo "FAILED"; exit 1; }
