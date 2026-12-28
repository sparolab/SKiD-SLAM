#!/bin/bash
# SKID_R2_RELEVEL / SKID_R2_RELEVEL_TAU_S (no ROS): run_scene.sh validates them (on|off, default off; seconds > 0,
# default 20), the run profile configs/campus.env (read by run_profile.sh)
# defaults them to off / 20 and keeps a value set by the caller.
H=$(cd "$(dirname "$0")/.." && pwd)
bash -n "$H/run_scene.sh" || { echo "FAIL: run_scene.sh syntax"; exit 1; }
bash -n "$H/run/run_profile.sh" || { echo "FAIL: run_profile.sh syntax"; exit 1; }
fail=0
BLOCK=$(sed -n '/^# SKID_R2_RELEVEL=on|off/,/^export SKID_R2_RELEVEL_TAU_S$/p' "$H/run_scene.sh")
[ -n "$BLOCK" ] || { echo "FAIL: run_scene block not found"; exit 1; }
check() {  # expected-rc expected-stdout env...
  local want=$1 out=$2; shift 2
  local got; got=$(env -i "$@" bash -c "$BLOCK"'; echo "$SKID_R2_RELEVEL $SKID_R2_RELEVEL_TAU_S"' 2>/dev/null); local rc=$?
  [ "$want" = 2 ] && got=""
  if [ "$rc" != "$want" ] || [ "$got" != "$out" ]; then echo "FAIL: run_scene $* -> rc $rc '$got', want $want '$out'"; fail=1
  else echo "ok: run_scene $* -> $rc $got"; fi
}
check 0 "off 20"
check 0 "on 20" SKID_R2_RELEVEL=on
check 0 "off 20" SKID_R2_RELEVEL=off
check 0 "on 7.5" SKID_R2_RELEVEL=on SKID_R2_RELEVEL_TAU_S=7.5
check 2 "" SKID_R2_RELEVEL=yes
check 2 "" SKID_R2_RELEVEL=ON
check 0 "on 20" SKID_R2_RELEVEL=on SKID_R2_RELEVEL_TAU_S=       # empty = the default, as for the other switches
for bad in 0 0.0 -3 abc 1e3 .5; do check 2 "" SKID_R2_RELEVEL=on "SKID_R2_RELEVEL_TAU_S=$bad"; done
# run_profile.sh takes its settings from the run profile (configs/campus.env, read by load_profile.sh)
grep -q '^SKID_R2_RELEVEL?=off$' "$H/../configs/flow.env" || { echo "FAIL: flow.env has no SKID_R2_RELEVEL?=off"; exit 1; }
r13() {  # expected env...
  local want=$1; shift
  local got; got=$(env -i "$@" bash -c "source '$H/run/load_profile.sh'; load_profile '$H/../configs/campus.env'"'; echo "$SKID_R2_RELEVEL $SKID_R2_RELEVEL_TAU_S"')
  if [ "$got" != "$want" ]; then echo "FAIL: run_profile $* -> '$got', want '$want'"; fail=1; else echo "ok: run_profile $* -> $got"; fi
}
r13 "off 20"
r13 "on 20" SKID_R2_RELEVEL=on
r13 "on 40" SKID_R2_RELEVEL=on SKID_R2_RELEVEL_TAU_S=40
[ "$fail" = 0 ] && echo "PASS" || { echo "FAILED"; exit 1; }
