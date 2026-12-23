#!/bin/bash
# Runs run_scene.sh's first-auction block alone (no ROS, no ports): SKID_COOP_FIRST_AUCTION_WHOLE_TEAM.
#   bash exploration/scripts/test_run_scene_first_auction.sh
H=$(cd "$(dirname "$0")" && pwd); fail=0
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
for f in campus campus_flow skidpp; do   # no profile switches it on
  ! grep -q "$V" "$H/../configs/$f.env" && echo "ok: $f.env leaves it off" || { echo "FAIL: $V in $f.env"; fail=1; }; done
exit $fail
