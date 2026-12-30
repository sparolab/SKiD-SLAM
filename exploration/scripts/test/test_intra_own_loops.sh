#!/bin/bash
# A robot's own loops (no ROS): run_scene.sh validates the options, skid_merge.launch sets skid_intra's parameters only where they differ from
# the node's defaults, and every profile gives the expected values.
H=$(cd "$(dirname "$0")/.." && pwd); fail=0; bad() { echo "FAIL: $*"; fail=1; }
BLOCK=$(sed -n '/^case "${SKID_INTRA_REGISTRATION:=gicp}" in/,/^done$/p' "$H/run_scene.sh"); [ -n "$BLOCK" ] || { echo "FAIL: run_scene block not found"; exit 1; }
N='$SKID_INTRA_REGISTRATION $SKID_INTRA_ODOM_EDGE $SKID_INTRA_OWN_THREAD $SKID_INTRA_KEYFRAME_S $SKID_INTRA_ODOM_SIGMA_M $SKID_INTRA_ODOM_SIGMA_DEG'
get() { env -i PATH="$PATH" "$@" bash -c "$BLOCK"$'\n'"echo $N" 2>/dev/null; }
[ "$(get)" = 'gicp plain off 0 0.1 1.0' ] || bad "script defaults: $(get)"
new='SKID_INTRA_REGISTRATION=kiss SKID_INTRA_ODOM_EDGE=cauchy SKID_INTRA_OWN_THREAD=on SKID_INTRA_KEYFRAME_S=1 SKID_INTRA_ODOM_SIGMA_M=0.01 SKID_INTRA_ODOM_SIGMA_DEG=0.02'
[ "$(get $new)" = 'kiss cauchy on 1 0.01 0.02' ] || bad "asked values: $(get $new)"
for v in REGISTRATION=icp ODOM_EDGE=huber OWN_THREAD=yes KEYFRAME_S=often KEYFRAME_S=-1 ODOM_SIGMA_M=0 ODOM_SIGMA_DEG=x; do get "SKID_INTRA_$v" > /dev/null && bad "SKID_INTRA_$v is taken"; done
for p in campus_basic campus mine indoor tunnel; do for kv in SKID_INTRA_DESCRIPTOR=solid $new; do
  env -i PATH="$PATH" bash -c "source '$H/run/load_profile.sh'; load_profile '$H/../configs/$p.env'; env" | grep -qxF "$kv" || bad "$p: not $kv"; done; done
python3 - "$H/../../ros1/launch/skid_merge.launch" $new <<'PY' || fail=1
import re, sys
s = open(sys.argv[1]).read(); s = re.sub(r'<!--.*?-->', '', s[s.index('type="skid_slam_skidIntra"'):], flags=re.S)
def params(env):
    o = {}; get = lambda k, d='': env.get(k, d)
    for name, rest in re.findall(r'<param name="(\w+)"([^>]*(?:>(?=[^<]*"))?[^>]*)/>', s):
        c = re.search(r'if="\$\(eval (.*)\)"', rest); v = re.search(r'value="([^"]*)"', rest).group(1)
        if name in ('registration', 'keyframe_period_s', 'odom_cauchy', 'odom_sigma_trans', 'odom_sigma_rot_deg', 'own_thread') and eval(c.group(1), {'optenv': get, 'float': float}):
            m = re.match(r'\$\(optenv (\w+) (\S+)\)$', v); o[name] = env.get(*m.groups()) if m else v
    return o
want = dict(registration='kiss', keyframe_period_s='1', odom_cauchy='1.0', odom_sigma_trans='0.01', odom_sigma_rot_deg='0.02', own_thread='true')
a, b = params({}), params(dict(x.split('=') for x in sys.argv[2:]))
print('ok: launch parameters' if a == {} and b == want else 'FAIL: launch parameters: without options %s, with them %s' % (a, b)); sys.exit(not (a == {} and b == want))
PY
[ "$fail" = 0 ] && echo "ok: a robot's own loops"; exit $fail
