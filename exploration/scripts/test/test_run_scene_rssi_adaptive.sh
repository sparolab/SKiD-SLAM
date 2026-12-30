#!/bin/bash
# Runs run_scene.sh's rssi-adaptive block alone (no ROS, no ports): SKID_RSSI_ADAPTIVE is off without a profile and on in the common profile, is refused without the
# radio guidance and the anchor estimate it judges by (it would do nothing, or never judge, without a word), and takes only four
# numbers from 0 to 1 as weights. No profile switches it on, and every profile has what it needs (town and city take theirs from flow.env:
# envs/hercules/ros1/test/test_settings.sh).
H=$(cd "$(dirname "$0")/.." && pwd)
bash -n "$H/run_scene.sh" || { echo "FAIL: run_scene.sh syntax"; exit 1; }
BLOCK=$(sed -n '/^# >>> rssi adaptive/,/^# <<< rssi adaptive/p' "$H/run_scene.sh")
[ -n "$BLOCK" ] || { echo "FAIL: block not found"; exit 1; }
fail=0
check() {  # expected-rc env...
  local want=$1; shift
  env -i "$@" bash -c "$BLOCK" 2>/dev/null; local rc=$?
  if [ "$rc" != "$want" ]; then echo "FAIL: $* -> rc $rc, want $want"; fail=1; else echo "ok: $* -> $rc"; fi
}
N="SKID_RSSI_GBPLANNER=true SKID_RSSI_ANCHOR_ESTIMATE=true"
check 0
check 0 SKID_RSSI_ADAPTIVE=off
check 0 SKID_RSSI_ADAPTIVE=on $N
check 2 SKID_RSSI_ADAPTIVE=on
check 2 SKID_RSSI_ADAPTIVE=on SKID_RSSI_GBPLANNER=true
check 2 SKID_RSSI_ADAPTIVE=on SKID_RSSI_ANCHOR_ESTIMATE=true
check 2 SKID_RSSI_ADAPTIVE=true $N
check 0 SKID_RSSI_ADAPTIVE=on $N SKID_RSSI_ADAPTIVE_WEIGHTS=0.3,0.5,0.8,0
check 0 SKID_RSSI_ADAPTIVE=on $N SKID_RSSI_ADAPTIVE_WEIGHTS=1,1.0,0,0.05
check 2 SKID_RSSI_ADAPTIVE=on $N SKID_RSSI_ADAPTIVE_WEIGHTS=0.3,0.5,0.8
check 2 SKID_RSSI_ADAPTIVE=on $N SKID_RSSI_ADAPTIVE_WEIGHTS=0.3,0.5,1.2,0.1
check 2 SKID_RSSI_ADAPTIVE=on $N SKID_RSSI_ADAPTIVE_WEIGHTS=0.3,0.5,-0.1,0.1
[ "$(env -i bash -c "$BLOCK"$'\necho "$SKID_RSSI_ADAPTIVE"')" = off ] && echo "ok: off without a profile" || { echo "FAIL: not off without a profile"; fail=1; }
for f in campus_basic campus mine indoor tunnel flow; do
  got=$(env -i PATH="$PATH" bash -c "source '$H/run/load_profile.sh'; load_profile '$H/../configs/$f.env'; echo \${SKID_RSSI_ADAPTIVE:-off} \${SKID_RSSI_GBPLANNER:-false} \${SKID_RSSI_ANCHOR_ESTIMATE:-false}")
  want=on; [ $f != campus_basic ] || want=off
  [ "$got" = "$want true true" ] && echo "ok: $f $got" || { echo "FAIL: $f $got"; fail=1; }
done
exit $fail
