#!/usr/bin/env bash
# SKID_COOP_KEEP_HOMING and SKID_GB_TIME_BUDGET_S (no ROS): run_scene.sh validates them (off / empty by default), both
# planner launch files set PlanningParams/coop_keep_homing for "on" only and time_budget_limit for a given value only,
# after the planner configuration is loaded.
#   bash exploration/scripts/test_coop_keep_homing.sh
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
fail=0
block=$(sed -n '/^case "${SKID_COOP_KEEP_HOMING:=off}" in/,/^export SKID_GB_TIME_BUDGET_S/p' "$here/run_scene.sh")
[ -n "$block" ] || { echo "FAIL: run_scene.sh block not found"; exit 1; }
check() {  # expected exit code, expected "switch/budget", environment...
  local want=$1 value=$2 out rc; shift 2
  out=$(env -i "$@" bash -c "$block"'; echo "$(printenv SKID_COOP_KEEP_HOMING)/$(printenv SKID_GB_TIME_BUDGET_S)"' 2>/dev/null); rc=$?
  if [[ $rc != "$want" || $out != "$value" ]]; then echo "FAIL: run_scene.sh $* -> $rc '$out'"; fail=1
  else echo "ok: run_scene.sh $* -> $rc '$out'"; fi
}
check 0 off/
check 0 on/ SKID_COOP_KEEP_HOMING=on
check 0 off/6000 SKID_GB_TIME_BUDGET_S=6000
check 2 "" SKID_COOP_KEEP_HOMING=true
check 2 "" SKID_GB_TIME_BUDGET_S=0
check 2 "" SKID_GB_TIME_BUDGET_S=40m
python3 - "$here/../envs/common/ros1/skid_exploration/launch/include" <<'PY' || fail=1
import re, sys
import xml.etree.ElementTree as ET
bad = 0
for name in ('gbplanner.launch', 'gbplanner_aerial.launch'):
    node = [n for n in ET.parse('%s/%s' % (sys.argv[1], name)).getroot().iter('node') if n.get('name') == 'gbplanner_node'][0]
    kids = list(node)
    load = max(i for i, k in enumerate(kids) if k.tag == 'rosparam' and 'gbplanner_config' in (k.get('file') or ''))
    for param, cases in (('coop_keep_homing', (({}, False), ({'SKID_COOP_KEEP_HOMING': 'off'}, False), ({'SKID_COOP_KEEP_HOMING': 'on'}, True))),
                         ('time_budget_limit', (({}, False), ({'SKID_GB_TIME_BUDGET_S': ''}, False), ({'SKID_GB_TIME_BUDGET_S': '6000'}, True)))):
        found = [i for i, k in enumerate(kids) if k.get('name') == 'PlanningParams/' + param]
        ok = len(found) == 1 and found[0] > load
        for env, want in cases:
            expr = re.match(r'\$\(eval (.*)\)$', kids[found[0]].get('if')).group(1) if ok else 'None'
            ok = ok and eval(expr, {'optenv': lambda k, d: env.get(k, d)}) is want
        print('%s: %s %s' % ('ok' if ok else 'FAIL', name, param))
        bad |= not ok
sys.exit(bad)
PY
exit "$fail"
