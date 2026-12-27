#!/usr/bin/env bash
# SKID_AERIAL_BODY_RADIUS_M (no ROS): run_scene.sh validates it (empty by default); a value reaches the flight layer's body_radius
# after its configuration is loaded, and then the bridge's path tolerance is fixed at 0.55 m; without one neither is set.
#   bash exploration/scripts/test_aerial_body_radius.sh
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); fail=0
block=$(sed -n '/^\[\[ -z "${SKID_AERIAL_BODY_RADIUS_M:=}"/,/^export SKID_AERIAL_BODY_RADIUS_M/p' "$here/run_scene.sh")
[ -n "$block" ] || { echo "FAIL: run_scene.sh block not found"; exit 1; }
check() { local want=$1 value=$2 out rc; shift 2
  out=$(env -i PATH="$PATH" "$@" bash -c "$block"'; printenv SKID_AERIAL_BODY_RADIUS_M' 2>/dev/null); rc=$?
  [[ $rc == "$want" && $out == "$value" ]] && echo "ok: run_scene.sh $* -> $rc '$out'" || { echo "FAIL: run_scene.sh $* -> $rc '$out'"; fail=1; }; }
check 0 ""
check 0 0.70 SKID_AERIAL_BODY_RADIUS_M=0.70
for v in 0.1 2 70cm -0.7; do check 2 "" SKID_AERIAL_BODY_RADIUS_M=$v; done
python3 - "$here/../envs/common/ros1" <<'PY' || fail=1
import re, sys
import xml.etree.ElementTree as ET
bad = 0
for f, node, param in (('aerial/skid_aerial_navigation/launch/navigation.launch', 'aerial_navigation', 'body_radius'),
                       ('skid_exploration/launch/include/gbplanner_aerial.launch', 'gbplanner_aerial_bridge', 'chord_tolerance_m')):
    kids = list([n for n in ET.parse(sys.argv[1] + '/' + f).getroot().iter('node') if n.get('name') == node][0])
    i = [i for i, k in enumerate(kids) if k.get('name') == param]; load = max(i for i, k in enumerate(kids) if k.tag == 'rosparam')
    ok = len(i) == 1 and i[0] > load
    for env, want in (({}, False), ({'SKID_AERIAL_BODY_RADIUS_M': ''}, False), ({'SKID_AERIAL_BODY_RADIUS_M': '0.70'}, True)):
        ok = ok and eval(re.match(r'\$\(eval (.*)\)$', kids[i[0]].get('if')).group(1), {'optenv': lambda k, d: env.get(k, d)}) is want
    print('%s: %s %s' % ('ok' if ok else 'FAIL', node, param)); bad |= not ok
sys.exit(bad)
PY
exit "$fail"
