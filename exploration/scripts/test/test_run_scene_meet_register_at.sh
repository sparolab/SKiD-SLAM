#!/bin/bash
# SKID_MEET_MATE_REGISTER_AT / _M / _DBM / _MAX_WAIT_S (no ROS): run_scene.sh validates them (closest|distance|rssi,
# default closest; metres > 0, default 5; dBm, default -40; seconds > 0, default 120; distance / rssi only with
# SKID_MEET_MATE_REGISTER=on), skid_robot.launch sets the node's four parameters only for distance / rssi with the
# register switch on (the launch's own conditions, evaluated here), and only the common base flow.env and campus_basic set them.
H=$(cd "$(dirname "$0")/.." && pwd); L="$H/../ros1/skid_exploration/launch/include/skid_robot.launch"
bash -n "$H/run_scene.sh" || { echo "FAIL: run_scene.sh syntax"; exit 1; }
fail=0
BLOCK=$(sed -n '/^case "${SKID_MEET_MATE_PROXIMITY_M:=0}" in/,/^case "${SKID_INTRA_NATURAL:=off}" in/p' "$H/run_scene.sh" | sed '$d')
[ -n "$BLOCK" ] && grep -q 'SKID_MEET_MATE_REGISTER_AT' <<< "$BLOCK" || { echo "FAIL: run_scene block not found"; exit 1; }
check() {  # expected-rc expected-stdout env...
  local want=$1 out=$2; shift 2
  local got; got=$(env -i "$@" bash -c "$BLOCK"'; echo "$SKID_MEET_MATE_REGISTER_AT $SKID_MEET_MATE_REGISTER_M $SKID_MEET_MATE_REGISTER_DBM $SKID_MEET_MATE_REGISTER_MAX_WAIT_S"' 2>/dev/null); local rc=$?
  [ "$want" = 2 ] && got=""
  if [ "$rc" != "$want" ] || [ "$got" != "$out" ]; then echo "FAIL: run_scene $* -> rc $rc '$got', want $want '$out'"; fail=1
  else echo "ok: run_scene $* -> $rc $got"; fi
}
ON="SKID_MEET_MATE_PROXIMITY_M=30 SKID_MEET_MATE_REGISTER=on"
check 0 "closest 5 -40 120"
check 0 "closest 5 -40 120" $ON
check 0 "closest 5 -40 120" $ON SKID_MEET_MATE_REGISTER_AT=closest
check 0 "closest 5 -40 120" $ON SKID_MEET_MATE_REGISTER_AT=        # empty = the default, as for the other switches
check 0 "distance 5 -40 120" $ON SKID_MEET_MATE_REGISTER_AT=distance
check 0 "rssi 5 -40 120" $ON SKID_MEET_MATE_REGISTER_AT=rssi
check 0 "distance 7.5 -40 90" $ON SKID_MEET_MATE_REGISTER_AT=distance SKID_MEET_MATE_REGISTER_M=7.5 SKID_MEET_MATE_REGISTER_MAX_WAIT_S=90
check 0 "rssi 5 -45.5 120" $ON SKID_MEET_MATE_REGISTER_AT=rssi SKID_MEET_MATE_REGISTER_DBM=-45.5
check 0 "closest 8 -50 60" SKID_MEET_MATE_REGISTER_M=8 SKID_MEET_MATE_REGISTER_DBM=-50 SKID_MEET_MATE_REGISTER_MAX_WAIT_S=60  # unused values are still checked
for bad in on off Distance RSSI 5; do check 2 "" $ON "SKID_MEET_MATE_REGISTER_AT=$bad"; done
check 2 "" SKID_MEET_MATE_REGISTER_AT=distance                               # needs the register switch
check 2 "" SKID_MEET_MATE_PROXIMITY_M=30 SKID_MEET_MATE_REGISTER_AT=rssi
check 2 "" SKID_MEET_MATE_REGISTER=on SKID_MEET_MATE_REGISTER_AT=distance    # which needs the proximity range
for bad in 0 0.0 -3 abc 1e3 .5; do
  check 2 "" $ON SKID_MEET_MATE_REGISTER_AT=distance "SKID_MEET_MATE_REGISTER_M=$bad"
  check 2 "" $ON SKID_MEET_MATE_REGISTER_AT=distance "SKID_MEET_MATE_REGISTER_MAX_WAIT_S=$bad"
done
for bad in abc - -- 4-0 --40 -.5 1e3 -40dBm; do check 2 "" $ON SKID_MEET_MATE_REGISTER_AT=rssi "SKID_MEET_MATE_REGISTER_DBM=$bad"; done
# the scene profiles leave them to the common base flow.env; only campus_basic has a line of its own
for f in "$H"/../configs/*.env; do
  [ "${f##*/}" = flow.env ] || [ "${f##*/}" = campus_basic.env ] || ! grep -qE '^SKID_MEET_MATE_REGISTER_(AT|M|DBM|MAX_WAIT_S)\??=' "$f" || { echo "FAIL: ${f##*/} sets a SKID_MEET_MATE_REGISTER_AT option"; fail=1; }
done
python3 - "$L" <<'PY' || fail=1
import re, sys
s = open(sys.argv[1]).read()
names = ("meet_mate_register_at", "meet_mate_register_m", "meet_mate_register_dbm", "meet_mate_register_max_wait_s")
bad = 0
for name in names:
    m = re.search(r'<param name="%s" value="([^"]*)"\s+if="\$\(eval (.*?)\)"/>' % name, s)
    if not m:
        print("FAIL: launch %s has no condition" % name)
        bad = 1
        continue
    for reg, at, want in (("off", None, False), ("on", None, False), ("on", "closest", False), ("off", "distance", False),
                          ("off", "rssi", False), ("on", "distance", True), ("on", "rssi", True)):
        env = {"SKID_MEET_MATE_REGISTER": reg}
        if at is not None:
            env["SKID_MEET_MATE_REGISTER_AT"] = at
        got = eval(m.group(2), {"optenv": lambda k, d: env.get(k, d)})
        if got != want:
            print("FAIL: launch %s REGISTER=%s AT=%s -> %s" % (name, reg, at, got))
            bad = 1
    got = eval(m.group(2), {"optenv": lambda k, d: d})
    if got is not False:
        print("FAIL: launch %s unset -> %s" % (name, got))
        bad = 1
    v = re.match(r'\$\(eval (.*)\)$', m.group(1))
    if v:  # the numeric values: the launch's own expression with the defaults and with a set value
        key = re.search(r"optenv\('(\w+)'", v.group(1)).group(1)
        d = eval(v.group(1), {"optenv": lambda k, d: d, "float": float})
        g = eval(v.group(1), {"optenv": lambda k, d: {key: "-47.5" if key.endswith("DBM") else "7.5"}.get(k, d), "float": float})
        want_d = {"SKID_MEET_MATE_REGISTER_M": 5.0, "SKID_MEET_MATE_REGISTER_DBM": -40.0, "SKID_MEET_MATE_REGISTER_MAX_WAIT_S": 120.0}[key]
        if d != want_d or g != (-47.5 if key.endswith("DBM") else 7.5):
            print("FAIL: launch %s value -> %s / %s" % (name, d, g))
            bad = 1
if not bad:
    print("ok: launch sets the four parameters only with REGISTER=on and AT=distance|rssi")
sys.exit(bad)
PY
[ "$fail" = 0 ] && echo "PASS" || { echo "FAILED"; exit 1; }
