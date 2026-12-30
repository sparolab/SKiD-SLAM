#!/usr/bin/env bash
# SKID_COOP_REASSIGN_CLEAR (no ROS): run_scene.sh validates it (on|off, default off; on needs SKID_COOP_AGREED_REGION),
# both planner launch files turn it into PlanningParams/coop_reassign_clear for "on" only, every Gazebo profile leaves it off.
#   bash exploration/scripts/test/test_coop_reassign_clear.sh
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
fail=0
block=$(sed -n '/^case "${SKID_COOP_REASSIGN_CLEAR:=off}" in/,/^esac/p' "$here/run_scene.sh")
[ -n "$block" ] || { echo "FAIL: run_scene.sh block not found"; exit 1; }
check() {  # expected exit code, expected value, environment...
  local want=$1 value=$2 out rc; shift 2
  out=$(env -i "$@" bash -c "$block"'; printenv SKID_COOP_REASSIGN_CLEAR' 2>/dev/null); rc=$?
  if [[ $rc != "$want" || $out != "$value" ]]; then echo "FAIL: run_scene.sh $* -> $rc '$out'"; fail=1
  else echo "ok: run_scene.sh $* -> $rc"; fi
}
check 0 off
check 0 off SKID_COOP_REASSIGN_CLEAR=off
check 0 off SKID_COOP_REASSIGN_CLEAR=
check 0 on SKID_COOP_REASSIGN_CLEAR=on SKID_COOP_AGREED_REGION=on
check 2 "" SKID_COOP_REASSIGN_CLEAR=on
check 2 "" SKID_COOP_REASSIGN_CLEAR=on SKID_COOP_AGREED_REGION=off
check 2 "" SKID_COOP_REASSIGN_CLEAR=true SKID_COOP_AGREED_REGION=on
python3 - "$here/../ros1/skid_exploration/launch/include" <<'PY' || fail=1
import re, sys
import xml.etree.ElementTree as ET
bad = 0
for name in ('gbplanner.launch', 'gbplanner_aerial.launch'):
    found = [p for p in ET.parse('%s/%s' % (sys.argv[1], name)).getroot().iter('param')
             if p.get('name') == 'PlanningParams/coop_reassign_clear']
    ok = len(found) == 1 and found[0].get('value') == 'true'
    for env, want in (({}, False), ({'SKID_COOP_REASSIGN_CLEAR': 'off'}, False), ({'SKID_COOP_REASSIGN_CLEAR': 'on'}, True)):
        expr = re.match(r'\$\(eval (.*)\)$', found[0].get('if')).group(1) if ok else 'None'
        ok = ok and eval(expr, {'optenv': lambda k, d: env.get(k, d)}) is want
    print('%s: %s' % ('ok' if ok else 'FAIL', name))
    bad |= not ok
sys.exit(bad)
PY
source "$here/run/load_profile.sh"
for p in campus_basic campus mine indoor tunnel; do
  ( unset SKID_COOP_REASSIGN_CLEAR; load_profile "$here/../configs/$p.env" >/dev/null
    [[ $SKID_COOP_REASSIGN_CLEAR == off && $SKID_COOP_AGREED_REGION == on ]] &&
    export SKID_COOP_REASSIGN_CLEAR=on && load_profile "$here/../configs/$p.env" >/dev/null &&
    [[ $SKID_COOP_REASSIGN_CLEAR == on ]] ) && echo "ok: profile $p" || { echo "FAIL: profile $p"; fail=1; }
done
exit "$fail"
