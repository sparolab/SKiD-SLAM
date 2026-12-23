#!/bin/bash
# SKID_INTRA_4DOF (no ROS): run_scene.sh validates it (on|off, default off), and skid_merge.launch sets skid_intra's
# ~four_dof only when it is on (off: the node's parameters are as before the option).
H=$(cd "$(dirname "$0")" && pwd); L="$H/../../ros1/launch/skid_merge.launch"
fail=0
BLOCK=$(sed -n '/^case "${SKID_INTRA_4DOF:=off}" in/,/^esac/p' "$H/run_scene.sh")
[ -n "$BLOCK" ] || { echo "FAIL: run_scene block not found"; exit 1; }
check() {  # expected-rc expected-value env...
  local want=$1 value=$2 out rc; shift 2
  out=$(env -i "$@" bash -c "$BLOCK"'; echo "$SKID_INTRA_4DOF"' 2>/dev/null); rc=$?
  if [ "$rc" != "$want" ] || [ "$out" != "$value" ]; then echo "FAIL: run_scene $* -> rc $rc '$out'"; fail=1; else echo "ok: run_scene $* -> $rc $out"; fi
}
check 0 off
check 0 on SKID_INTRA_4DOF=on
check 0 off SKID_INTRA_4DOF=off
check 2 "" SKID_INTRA_4DOF=yes
check 2 "" SKID_INTRA_4DOF=robot2
python3 - "$L" <<'PY' || fail=1
import re, sys
s = open(sys.argv[1]).read()
tag = re.findall(r'<param name="four_dof"[^>]*/>', s)
expr = re.search(r'value="true" if="\$\(eval (.*?)\)"/>', tag[0]).group(1) if len(tag) == 1 else None
bad = expr is None
for value, want in ((None, False), ("off", False), ("on", True)):
    got = eval(expr, {"optenv": lambda k, d: d if value is None else {"SKID_INTRA_4DOF": value}.get(k, d)})
    print("%s: launch four_dof with SKID_INTRA_4DOF=%s -> %s" % ("ok" if got is want else "FAIL", value, "true" if got else "not set"))
    bad |= got is not want
sys.exit(bad)
PY
exit $fail
