#!/bin/bash
# Runs run_scene.sh's removed-names block alone (no ROS, no ports): the backend value fastlio_hf, which no longer
# exists, is refused with a message that names fastlio instead, a SKID_HF_* variable that is still set is named in a warning,
# everything else passes without output. Also load_scene_profile.py (a profile or the environment naming fastlio_hf)
# and run_profile.sh's default for robot2.
H=$(cd "$(dirname "$0")/.." && pwd)
bash -n "$H/run_scene.sh" || { echo "FAIL: run_scene.sh syntax"; exit 1; }
bash -n "$H/run/run_profile.sh" || { echo "FAIL: run_profile.sh syntax"; exit 1; }
BLOCK=$(sed -n '/^# >>> removed names/,/^# <<< removed names/p' "$H/run_scene.sh")
[ -n "$BLOCK" ] || { echo "FAIL: block not found"; exit 1; }
fail=0
check() {  # expected-rc expected-stderr-pattern('' = no output) env...
  local want=$1 pat=$2; shift 2
  local err; err=$(env -i "$@" bash -c "$BLOCK" 2>&1 >/dev/null); local rc=$?
  local ok=1
  [ "$rc" = "$want" ] || ok=0
  if [ -z "$pat" ]; then [ -z "$err" ] || ok=0; else grep -q -- "$pat" <<< "$err" || ok=0; fi
  if [ "$ok" = 1 ]; then echo "ok: $* -> $rc"; else echo "FAIL: $* -> rc $rc, want $want; stderr: $err"; fail=1; fi
}
R='removed 2026-12-22 (Holistic Fusion)'
check 0 ''
check 0 '' SKID_LIO_BACKEND=fastlio SKID_R2_LIO_BACKEND=fastlio SKID_R3_LIO_BACKEND=kissimu
check 2 "SKID_R2_LIO_BACKEND=fastlio_hf: $R; use fastlio" SKID_R2_LIO_BACKEND=fastlio_hf
check 2 "SKID_LIO_BACKEND=fastlio_hf: $R; use fastlio" SKID_LIO_BACKEND=fastlio_hf
check 2 "SKID_R1_LIO_BACKEND=fastlio_hf: $R; use fastlio" SKID_R1_LIO_BACKEND=fastlio_hf
for name in SKID_HF_ANCHOR_SETTLE_S SKID_HF_ANCHOR_LEVEL SKID_HF_BAG SKID_HF_QR SKID_HF_FALLBACK SKID_HF_RESPAWN \
            SKID_HF_OUTPUT SKID_HF_INIT_GATE SKID_HF_IMU_TOPIC SKID_HF_WS SKID_HF_SRC SKID_HF_LIB SKID_HF_LOG_DIR; do
  check 0 "WARNING: $name is set but was $R" "$name=on" SKID_R2_LIO_BACKEND=fastlio
done
check 0 "WARNING: SKID_HF_QR is set but was $R" SKID_HF_BAG=off SKID_HF_QR=off     # each name gets its own line
check 2 "SKID_INITIAL_MEETING=on: removed 2026-12-23 (planner initial meeting)" SKID_INITIAL_MEETING=on
check 0 '' SKID_INITIAL_MEETING=off
left=$(grep -rn 'coop_initial_meeting' "$H/../envs" "$H/../ros1" --include='*.launch')
[ -z "$left" ] && echo "ok: no launch file passes coop_initial_meeting" || { echo "FAIL: $left"; fail=1; }
# no SKID_HF_* name and no fastlio_hf is left anywhere else in the two scripts
left=$(sed '/^# >>> removed names/,/^# <<< removed names/d' "$H/run_scene.sh" | grep -n 'SKID_HF_[A-Z]\|fastlio_hf' | grep -v '^[0-9]*:#')
[ -z "$left" ] || { echo "FAIL: run_scene.sh still uses: $left"; fail=1; }
left=$(grep -n 'SKID_HF_[A-Z]\|=fastlio_hf\|:-fastlio_hf' "$H/run/run_profile.sh" | grep -v '^[0-9]*:#')
[ -z "$left" ] || { echo "FAIL: run_profile.sh still uses: $left"; fail=1; }
# run_profile.sh takes its settings from the run profile: robot2's default is there
grep -qx 'SKID_R2_LIO_BACKEND?=bievr' "$H/../configs/flow.env" && echo "ok: flow.env robot2 default bievr" ||
  { echo "FAIL: configs/flow.env robot2 default is not bievr"; fail=1; }
left=$(grep -n 'SKID_HF_[A-Z]\|fastlio_hf' "$H/../configs/"*.env | grep -v ':#')
[ -z "$left" ] && echo "ok: no removed name left in configs/*.env" || { echo "FAIL: left in configs: $left"; fail=1; }
python3 - "$H/../ros1/skid_exploration/scripts" <<'PY' || fail=1
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, sys.argv[1])
import load_scene_profile as p
bad = 0
for env in ({"SKID_R2_LIO_BACKEND": "fastlio_hf"}, {"SKID_LIO_BACKEND": "fastlio_hf"}, {"SKID_R3_LIO_BACKEND": "fastlio_hf"}):
    try:
        p.load_profile("campus", dict(env, SKID_PLANNER="gbplanner", SKID_R3_PLANNER="gbplanner", SKID_DRONE_MODE="aerial"))
        print("FAIL: load_scene_profile accepted %s" % env); bad = 1
    except ValueError as e:
        ok = "removed 2026-12-22 (Holistic Fusion); use fastlio" in str(e)
        print("%s: load_scene_profile %s -> %s" % ("ok" if ok else "FAIL", env, e)); bad |= not ok
for env in ({}, {"SKID_LIO_BACKEND": "fastlio", "SKID_R3_LIO_BACKEND": "kissimu"}):
    p.load_profile("campus", dict(env, SKID_PLANNER="gbplanner", SKID_R3_PLANNER="gbplanner", SKID_DRONE_MODE="aerial"))  # this tree has no TARE planner to default to
    print("ok: load_scene_profile %s" % env)
sys.exit(bad)
PY
exit $fail
