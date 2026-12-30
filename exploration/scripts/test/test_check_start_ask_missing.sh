#!/usr/bin/env bash
# SKID_COOP_ASK_MISSING in check_start.sh, with stand-ins for rosparam and rosnode (no ROS, nothing is started): the robots and the link relay
# must be set alike and as expected. One robot, or the relay, set differently gives a FAIL that names it, and the check ends with an error.
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); t=$(mktemp -d); trap 'rm -r "$t"' EXIT; fail=0
printf '#!/bin/bash\n[ "$1" = list ] && exec cat "%s/ros/params"; f="%s/ros/${2//\\//\\~}"; [ -f "$f" ] && cat "$f"\n' "$t" "$t" > "$t/rosparam"
printf '#!/bin/bash\necho /x\n' > "$t/rosnode"; chmod +x "$t"/ros*; printf 'ROS_MASTER_URI=http://127.0.0.1:1\n' > "$t/runtime_env.txt"
# check DECIDED(on|off) SETTING(on|off|none) WHERE...: the start check with ask_missing set at these places (1 2 3: robots, relay)
check() {
  local decided=$1 setting=$2 w; shift 2; rm -rf "$t/ros"; mkdir "$t/ros"; : > "$t/ros/params"
  for w in "$@"; do [ "$w" = relay ] && w=/skid_link_relay/ask_missing || w=/robot$w/coop_view/ask_missing; echo "$w" >> "$t/ros/params"; echo true > "$t/ros/${w//\//\~}"; done
  printf 'SKID_SCENE=mine\nSKID_R2_ROBOT=anymal_d\n' > "$t/scene_profile_env.txt"; [ "$setting" = none ] || echo "SKID_COOP_ASK_MISSING=$setting" >> "$t/scene_profile_env.txt"
  SKID_ROS_SETUP=/dev/null PATH="$t:$PATH" bash "$here/run/check_start.sh" --require SKID_COOP_ASK_MISSING="$decided" "$t" > "$t/out" 2>/dev/null; rc=$?
  o=$(grep -E 'map parts|setting SKID_COOP_ASK_MISSING' "$t/out"); }
right() { check "${@:2}"; [ "$(grep -c '^ok' <<< "$o")" = 5 ] && ! grep -q '^FAIL' <<< "$o" && echo "ok: $1" || { echo "FAIL: $1:"; echo "$o"; fail=1; }; }
wrong() { check "${@:3}"; w=$(grep '^FAIL' <<< "$o" | grep -oE 'robot[123]|relay|setting' | tr '\n' ' '); [ "$w" = "$2 " ] && [ $rc = 1 ] && echo "ok: $1 is found" || { echo "FAIL: $1: named '$w' (code $rc), wanted '$2'"; fail=1; }; }
right 'off everywhere' off off; right 'off everywhere, not named in the settings' off none; right 'on everywhere' on on 1 2 3 relay
for r in 1 2 3; do set -- 1 2 3; wrong "on, robot$r is not" "robot$r" on on $(printf '%s\n' 1 2 3 | grep -v "$r") relay; wrong "off, but robot$r is on" "robot$r" off off "$r"; done
wrong 'on, the relay is not' relay on on 1 2 3; wrong 'off, but the relay is on' relay off off relay
wrong 'everything on, decided off' 'robot1 robot2 robot3 relay setting' off on 1 2 3 relay
exit $fail
