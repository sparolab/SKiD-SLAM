#!/bin/bash
# SKID_MATE_ARRIVAL_LEVEL (no ROS): run_scene.sh validates it (on|off, default off), and skid_merge.launch turns the
# node's ~arrival_level on when it or SKID_MEET_DIRECT is on (the launch's own eval expression, evaluated here).
H=$(cd "$(dirname "$0")/.." && pwd); L="$H/../../ros1/launch/skid_merge.launch"
fail=0
BLOCK=$(sed -n '/^case "${SKID_MATE_ARRIVAL_LEVEL:=off}" in/,/^esac/p' "$H/run_scene.sh")
[ -n "$BLOCK" ] || { echo "FAIL: run_scene block not found"; exit 1; }
check() {  # expected-rc env...
  local want=$1; shift
  env -i "$@" bash -c "$BLOCK"' && [ "$SKID_MATE_ARRIVAL_LEVEL" = on -o "$SKID_MATE_ARRIVAL_LEVEL" = off ]' 2>/dev/null
  local rc=$?
  if [ "$rc" != "$want" ]; then echo "FAIL: run_scene $* -> rc $rc, want $want"; fail=1; else echo "ok: run_scene $* -> $rc"; fi
}
check 0
check 0 SKID_MATE_ARRIVAL_LEVEL=on
check 0 SKID_MATE_ARRIVAL_LEVEL=off
check 2 SKID_MATE_ARRIVAL_LEVEL=yes
python3 - "$L" <<'PY' || fail=1
import re, sys
s = open(sys.argv[1]).read()
expr = re.search(r'<param name="arrival_level" value="\$\(eval (.*?)\)"/>', s).group(1)
bad = 0
for meet, mate, want in (("off", "off", False), ("on", "off", True), ("off", "on", True), ("on", "on", True)):
    env = {"SKID_MEET_DIRECT": meet, "SKID_MATE_ARRIVAL_LEVEL": mate}
    got = eval(expr, {"optenv": lambda k, d: env.get(k, d)})
    print("%s: launch arrival_level MEET_DIRECT=%s MATE_ARRIVAL_LEVEL=%s -> %s" % ("ok" if got == want else "FAIL", meet, mate, got))
    bad |= got != want
got = eval(expr, {"optenv": lambda k, d: d})
print("%s: launch arrival_level unset -> %s" % ("ok" if got is False else "FAIL", got))
sys.exit(1 if bad or got is not False else 0)
PY
exit $fail
