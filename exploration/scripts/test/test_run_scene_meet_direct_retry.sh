#!/bin/bash
# Runs run_scene.sh's block on the retry of a meeting's registration alone (no ROS, no ports): SKID_MEET_DIRECT_RETRY_S is a number of
# seconds, 0 or off (both: no retry, handed on as 0), and anything else is refused. The merge worker (core/commergepp/commergepp_meet.py) reads it with float().
H=$(cd "$(dirname "$0")/.." && pwd)
bash -n "$H/run_scene.sh" || { echo "FAIL: run_scene.sh syntax"; exit 1; }
BLOCK=$(sed -n '/^# >>> meet direct retry/,/^# <<< meet direct retry/p' "$H/run_scene.sh")
[ -n "$BLOCK" ] || { echo "FAIL: block not found"; exit 1; }
fail=0
check() {  # expected-rc expected-value env...
  local want=$1 out=$2; shift 2
  local got; got=$(env -i "$@" bash -c "$BLOCK"$'\nbash -c \'echo "$SKID_MEET_DIRECT_RETRY_S"\'' 2>/dev/null); local rc=$?   # as a child process sees it
  if [ "$rc" != "$want" ] || [ "$got" != "$out" ]; then echo "FAIL: $* -> rc $rc '$got', want $want '$out'"; fail=1; else echo "ok: $* -> $rc $got"; fi
}
check 0 0
check 0 0 SKID_MEET_DIRECT_RETRY_S=
check 0 0 SKID_MEET_DIRECT_RETRY_S=off
check 0 0 SKID_MEET_DIRECT_RETRY_S=0
check 0 30 SKID_MEET_DIRECT_RETRY_S=30
check 0 7.5 SKID_MEET_DIRECT_RETRY_S=7.5
for bad in on ten -3 1e3 .5 30s; do check 2 "" "SKID_MEET_DIRECT_RETRY_S=$bad"; done
exit $fail
