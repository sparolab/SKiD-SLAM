#!/bin/bash
# SKID_INTRA_4DOF (no ROS): run_scene.sh validates it (off | on | robot list, default off), and skid_merge.launch sets
# skid_intra's ~four_dof only for the robots it names (off: the node's parameters are as before the option).
H=$(cd "$(dirname "$0")/.." && pwd); L="$H/../../ros1/launch/skid_merge.launch"
fail=0
BLOCK=$(sed -n '/^\[\[ "${SKID_INTRA_4DOF:=off}"/,/^export SKID_INTRA_4DOF/p' "$H/run_scene.sh")
[ -n "$BLOCK" ] || { echo "FAIL: run_scene block not found"; exit 1; }
check() {  # expected-rc expected-value env...
  local want=$1 value=$2 out rc; shift 2
  out=$(env -i "$@" bash -c "$BLOCK"'; echo "$SKID_INTRA_4DOF"' 2>/dev/null); rc=$?
  if [ "$rc" != "$want" ] || [ "$out" != "$value" ]; then echo "FAIL: run_scene $* -> rc $rc '$out'"; fail=1; else echo "ok: run_scene $* -> $rc $out"; fi
}
check 0 off
for v in on off robot2 robot2,robot3; do check 0 "$v" "SKID_INTRA_4DOF=$v"; done
for v in yes robot 'robot2,' 'robot2 robot3' on,robot2; do check 2 "" "SKID_INTRA_4DOF=$v"; done
for p in campus_basic campus mine indoor tunnel; do
  [ "$(env -i PATH="$PATH" bash -c "source '$H/run/load_profile.sh'; load_profile '$H/../configs/$p.env'; echo \$SKID_INTRA_4DOF")" = robot2 ] && echo "ok: $p names robot2" || { echo "FAIL: $p"; fail=1; }
done
python3 - "$L" <<'PY' || fail=1
import re, sys
s = open(sys.argv[1]).read()
tag = re.findall(r'<param name="four_dof"[^>]*/>', s)
expr = re.search(r'value="true" if="\$\(eval (.*)\)"/>', tag[0]).group(1) if len(tag) == 1 else None
bad = expr is None
cases = {None: "", "off": "", "on": "1 2 3 12", "robot2": "2", "robot2,robot3": "2 3", "robot12": "12"}
for value, names in cases.items() if expr else ():
    got = [r for r in ("1", "2", "3", "12") if eval(expr, {
        "optenv": lambda k, d: d if value is None else {"SKID_INTRA_4DOF": value}.get(k, d), "arg": {"robot": "robot" + r}.get})]
    ok = got == names.split()
    print("%s: SKID_INTRA_4DOF=%s -> four_dof on robots [%s]" % ("ok" if ok else "FAIL", value, " ".join(got)))
    bad |= not ok
sys.exit(bad)
PY
exit $fail
