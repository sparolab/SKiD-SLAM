#!/bin/bash
# Runs run_scene.sh's keep-way block alone (no ROS, no ports): SKID_ART_KEEP_WAY is off by default and is refused without
# SKID_ART_LIVE_OBSTACLES, whose marks say whether the way a robot keeps is still free. A profile that switches it on has both
# (town and city take theirs from flow.env: envs/hercules/ros1/test/test_settings.sh).
H=$(cd "$(dirname "$0")/.." && pwd)
bash -n "$H/run_scene.sh" || { echo "FAIL: run_scene.sh syntax"; exit 1; }
BLOCK=$(sed -n '/^# >>> art keep way/,/^# <<< art keep way/p' "$H/run_scene.sh")
[ -n "$BLOCK" ] || { echo "FAIL: block not found"; exit 1; }
fail=0
check() {  # expected-rc env...
  local want=$1; shift
  env -i "$@" bash -c "$BLOCK" 2>/dev/null; local rc=$?
  if [ "$rc" != "$want" ]; then echo "FAIL: $* -> rc $rc, want $want"; fail=1; else echo "ok: $* -> $rc"; fi
}
check 0
check 0 SKID_ART_KEEP_WAY=off
check 0 SKID_ART_KEEP_WAY=on SKID_ART_LIVE_OBSTACLES=on
check 2 SKID_ART_KEEP_WAY=on
check 2 SKID_ART_KEEP_WAY=on SKID_ART_LIVE_OBSTACLES=off
check 2 SKID_ART_KEEP_WAY=true SKID_ART_LIVE_OBSTACLES=on
said=$(env -i SKID_ART_KEEP_WAY=on bash -c "$BLOCK" 2>&1)
[[ "$said" == *SKID_ART_KEEP_WAY=on*needs*SKID_ART_LIVE_OBSTACLES=on* ]] && echo "ok: says what is missing" || { echo "FAIL: message: $said"; fail=1; }
[ "$(env -i bash -c "$BLOCK"$'\necho "$SKID_ART_KEEP_WAY"')" = off ] && echo "ok: off by default" || { echo "FAIL: not off by default"; fail=1; }
for f in campus_basic campus mine indoor tunnel flow; do
  got=$(env -i PATH="$PATH" bash -c "source '$H/run/load_profile.sh'; load_profile '$H/../configs/$f.env'; echo \${SKID_ART_KEEP_WAY:-off} \${SKID_ART_LIVE_OBSTACLES:-off}")
  case "$got" in off\ *|'on on') echo "ok: $f $got" ;; *) echo "FAIL: $f $got"; fail=1 ;; esac
done
exit $fail
