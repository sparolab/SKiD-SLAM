#!/bin/bash
# Runs run_scene.sh's body-option block alone (no ROS, no ports): SKID_SCOUT_BODY_CHECK_M, SKID_SCOUT_BODY_ROOM_M and SKID_SCOUT_MATE_AHEAD_S. off is the
# empty value for the launch files, and it is off as well when a profile has a default for the option (an empty value is not: load_profile.sh).
#   bash exploration/scripts/test/test_run_scene_body_options.sh
H=$(cd "$(dirname "$0")/.." && pwd); fail=0; t=$(mktemp -d); trap 'rm -r "$t"' EXIT
BLOCK=$(sed -n '/^# >>> body options/,/^# <<< body options/p' "$H/run_scene.sh"); [ -n "$BLOCK" ] || { echo 'block not found' >&2; exit 1; }
C=SKID_SCOUT_BODY_CHECK_M R=SKID_SCOUT_BODY_ROOM_M A=SKID_SCOUT_MATE_AHEAD_S
SHOW=$'\nenv | grep -c "^SKID_SCOUT_" | tr "\\n" " "; echo "$SKID_SCOUT_BODY_CHECK_M|$SKID_SCOUT_BODY_ROOM_M|$SKID_SCOUT_MATE_AHEAD_S"'
# check <exit code> <"3 check|room|ahead": three names exported, and their values> VAR=VALUE...
check() {
  local want=$1 value=$2 got rc; shift 2
  got=$(env -i PATH="$PATH" "$@" bash -c "$PROFILE$BLOCK$SHOW" 2>/dev/null); rc=$?
  if [ "$rc" = "$want" ] && [ "$got" = "$value" ]; then echo "ok: ${PROFILE:+profile, }${*:-nothing given} -> $rc $got"; else echo "FAIL: ${PROFILE:+profile, }${*:-nothing given} -> $rc '$got', expected $want '$value'"; fail=1; fi
}
PROFILE=
check 0 '3 ||'
check 0 '3 ||' $C=off $R=off $A=off
check 0 '3 ||' $C= $R= $A=
check 0 '3 0.10|0.3|4' $C=0.10 $R=0.3 $A=4
check 0 '3 0||' $C=0
check 0 '3 ||4' $C=off $A=4
for v in 0.31 -0.1 on 10cm; do check 2 '' $C=$v; done
for v in 0.1 0.05 1.1 on; do check 2 '' $C=0.1 $R=$v; done
check 2 '' $R=0.3; check 2 '' $C=off $R=0.3                      # the room needs the check
for v in 0 11 on; do check 2 '' $A=$v; done
# with a profile that switches all three on
printf 'SKID_CONFIG=x\n%s?=0.10\n%s?=0.3\n%s?=4\n' $C $R $A > "$t/on.env"; PROFILE="source '$H/run/load_profile.sh'; load_profile '$t/on.env' || exit 3; "
check 0 '3 0.10|0.3|4'
check 0 '3 0.10|0.3|4' $C= $R= $A=                              # an empty value is "not given" to a profile
check 0 '3 ||' $C=off $R=off $A=off
check 0 '3 0.10||4' $R=off
check 0 '3 0.10|0.3|' $A=off
check 0 '3 0.2|0.3|4' $C=0.2
check 2 '' $C=off                                               # the room is still on: said, not switched off silently
exit $fail
