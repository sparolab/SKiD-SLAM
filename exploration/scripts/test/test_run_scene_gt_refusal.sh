#!/bin/bash
# Runs run_scene.sh's gt-oracle refusal block alone (no ROS, no ports): gt is refused, everything else passes.
H=$(cd "$(dirname "$0")/.." && pwd)
bash -n "$H/run_scene.sh" || { echo "FAIL: run_scene.sh syntax"; exit 1; }
BLOCK=$(sed -n '/^# >>> gt-oracle refusal/,/^# <<< gt-oracle refusal/p' "$H/run_scene.sh")
[ -n "$BLOCK" ] || { echo "FAIL: block not found"; exit 1; }
fail=0
check() {  # expected-rc env...
  local want=$1; shift
  env -i "$@" bash -c "$BLOCK" 2>/dev/null; local rc=$?
  if [ "$rc" != "$want" ]; then echo "FAIL: $* -> rc $rc, want $want"; fail=1; else echo "ok: $* -> $rc"; fi
}
check 2 SKID_MERGE_SERVER=gt
check 2 SKID_COOP_FRAMES=gt
check 2 SKID_MERGE_SERVER=skid SKID_COOP_FRAMES=gt
check 0 SKID_MERGE_SERVER=skid SKID_COOP_FRAMES=merge
check 0 SKID_MERGE_SERVER=commergepp_inlier
check 0
exit $fail
