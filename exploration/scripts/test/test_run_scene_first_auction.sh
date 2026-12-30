#!/bin/bash
# Runs run_scene.sh's first-auction block alone (no ROS, no ports): SKID_COOP_FIRST_AUCTION_WHOLE_TEAM.
#   bash exploration/scripts/test/test_run_scene_first_auction.sh
H=$(cd "$(dirname "$0")/.." && pwd); fail=0
BLOCK=$(sed -n '/^# >>> first auction/,/^# <<< first auction/p' "$H/run_scene.sh"); [ -n "$BLOCK" ] || { echo 'block not found' >&2; exit 1; }
check() {   # check <exit code> <value exported> VAR=VALUE...
  local want=$1 value=$2 got rc; shift 2
  got=$(env -i PATH="$PATH" "$@" bash -c "$BLOCK"$'\nenv | sed -n "s/^SKID_COOP_FIRST_AUCTION_WHOLE_TEAM=//p"' 2>/dev/null); rc=$?
  if [ "$rc" = "$want" ] && [ "$got" = "$value" ]; then echo "ok: ${*:-unset} -> $rc $got"; else echo "FAIL: ${*:-unset} -> $rc '$got', expected $want '$value'"; fail=1; fi
}
V=SKID_COOP_FIRST_AUCTION_WHOLE_TEAM
check 0 off
check 0 off $V=off
check 0 on $V=on SKID_COOP_CBBA=on
check 2 "" $V=on
check 2 "" $V=yes SKID_COOP_CBBA=on
for f in campus_basic:off campus:on mine:on indoor:on tunnel:on; do   # campus_basic has it off, the scene profiles on
  got=$(env -i PATH="$PATH" bash -c "source '$H/run/load_profile.sh'; load_profile '$H/../configs/${f%:*}.env'; echo \$$V")
  [ "$got" = "${f#*:}" ] && echo "ok: ${f%:*} has it $got" || { echo "FAIL: ${f%:*} has $V=$got"; fail=1; }; done
exit $fail
