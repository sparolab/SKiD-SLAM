#!/usr/bin/env bash
# The run profiles on their common base configs/flow.env (no ROS):
#   the scene profiles set only what is listed here (what belongs to the place), so that a common setting or a function is never written in a
#   scene file, also not in those of the HERCULES scenes;
#   campus_basic is campus with the switches in the list "later" below and the functions of single robots off, and nothing else;
#   a profile's own line wins over the base, the caller's value over a ?= line of either.
#   bash exploration/scripts/test/test_flow_profile.sh
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); c=$here/../configs; fail=0
bad() { echo "FAIL: $*"; fail=1; }
names() { sed -nE 's/^([A-Z][A-Z0-9_]*)\??=.*/\1/p' "$1" | sort; }
resolve() { env -i PATH="$PATH" "${@:2}" bash --norc -c "source '$here/run/load_profile.sh'; load_profile '$c/$1.env' && env | grep -E '^(SKID_|T=|DLIM=)' | sort"; }

scene='SKID_ANYMAL_D_SPAWN SKID_COOP_REGION_FENCE SKID_GB_BOUND_XY SKID_R2_MAX_SPEED SKID_SCENE SKID_SCENE_FENCE PROFILE_BASE'
starts=$(for i in 1 2 3; do for k in X Y Z ROLL PITCH YAW; do echo "SKID_R${i}_$k"; done; done)
mine='SKID_ART_SLOPE_ALONG_DEG SKID_ART_SLOPE_CROSS_DEG'
aede='SKID_DRONE_ALT SKID_DRONE_MAX_AGL SKID_GB_AERIAL_Z_MAX'
# the functions of single robots: the same in every scene, each still a switch for the caller
functions='SKID_MEET_DIRECT_RETRY_S=30 SKID_ART_LIVE_OBSTACLES=on SKID_ART_LOOK_FIRST=on SKID_ART_KEEP_WAY=on SKID_ANYMAL_START_LOOK_AROUND=on SKID_GB_EDGE_ENDS_ON_MAP=on SKID_LOCAL_NAV_FOLLOW_PATH=robot1
SKID_SCOUT_BODY_CHECK_M=0.10 SKID_SCOUT_BODY_ROOM_M=0.3 SKID_SCOUT_MATE_AHEAD_S=4 SKID_AERIAL_ESCAPE_BY_TIME=on SKID_AERIAL_COMMAND_LOG=on SKID_DRONE_NEARBY_GROUND=on'
# HERCULES: what belongs to that simulator, its robots and the two places (envs/hercules/ros1/config)
hercules='PROFILE_BASE SKID_SCENE SKID_CONFIG SKID_R2_MAX_SPEED SKID_R2_ROBOT SKID_SCENE_FENCE SKID_COOP_REGION_FENCE SKID_AERIAL_BODY_RADIUS_M SKID_GB_BOUND_XY SKID_GB_BOUND_Z SKID_GB_AERIAL_Z_MIN SKID_GB_AERIAL_Z_MAX
SKID_DRONE_MIN_AGL SKID_DRONE_FLOOR_RANGE_M SKID_SIM_RTF_MAX SKID_RERUN SKID_R2_ART_SLOPE_FIT SKID_AERIAL_EARLY_BRAKING'
later='SKID_AERIAL_BELOW_BAND_CLIMB SKID_AERIAL_INFLIGHT_HEIGHT SKID_COOP_AUCTION_MIN_GAP_S SKID_COOP_CONSUMED_SEEN SKID_COOP_FIRST_AUCTION_WHOLE_TEAM
SKID_COOP_FREE_LOCAL SKID_COOP_GIVEBACK_ZONE SKID_COOP_HEARD_ONLY SKID_COOP_IDLE_GAP SKID_COOP_KEEP_TARGET SKID_COOP_MEETING_JOIN SKID_COOP_RELEASE_ON_ARRIVAL
SKID_COOP_TARGET_LOCAL SKID_COOP_TARGET_SPACING SKID_COOP_TARGET_STRICT SKID_DRONE_GROUND_CAP_STALE SKID_INTRA_NATURAL SKID_INTRA_ODOM_CONSISTENCY
SKID_MEET_MATE_PROXIMITY_M SKID_MEET_MATE_REGISTER SKID_MEET_MATE_REGISTER_AT SKID_RSSI_ADAPTIVE SKID_WHOLE_TEAM_MAX_WAIT_S'
only() { local x; x=$(comm -23 <(names "$c/$1.env") <(tr ' ' '\n' <<< "$2" | sort)); [ -z "$x" ] || bad "$1.env sets what belongs in flow.env: $x"; }
off=$(tr ' ' '\n' <<< "$functions" | cut -d= -f1)
only campus "$scene"; only mine "$scene $starts $mine"; only indoor "$scene $starts $aede"; only tunnel "$scene $starts $aede"; only campus_basic "$scene $later $off"
for f in run town city; do only "../envs/hercules/ros1/config/$f" "$hercules"; done

for p in campus_basic campus mine indoor tunnel; do
  resolve $p > /tmp/fp_$$_$p || bad "$p does not load"
  for kv in SKID_CONFIG=skidpp SKID_MATCHER=solid SKID_CROSS_CONTRADICTION=on SKID_JOIN_CLOSE=on SKID_MEET_BEFORE_JOIN=on SKID_MEET_BEFORE_JOIN_DBM=-48 SKID_MEET_BEFORE_JOIN_HOLD_S=3 \
    SKID_MEET_BEFORE_JOIN_RETRY_S=30 SKID_INTRA_DESCRIPTOR=solid SKID_INTRA_KEYFRAME_S=1 SKID_INTRA_REGISTRATION=kiss SKID_INTRA_OWN_THREAD=on SKID_INTRA_ODOM_EDGE=cauchy SKID_INTRA_ODOM_SIGMA_M=0.01 SKID_INTRA_ODOM_SIGMA_DEG=0.02 \
    SKID_IMU_MODEL=pose_steps SKID_R2_ROBOT=auto SKID_R2_LIO_BACKEND=bievr \
    SKID_COOP_NO_MOTION_GIVEBACK=on SKID_ROUTE_RECHECK=on SKID_ROUTE_NO_WAY_AT_ONCE=on SKID_COOP_IGNORE_EMPTY_OK=on SKID_COOP_LOG_DROPPED=on SKID_MASK_TEAMMATES_HEIGHT=on SKID_AERIAL_RIM_ESCAPE=on SKID_AERIAL_RETREAT_OWN_WAY=on SKID_GB_TIME_BUDGET_S=4800; do
    grep -qxF -- "$kv" /tmp/fp_$$_$p || bad "$p: not $kv"; done
  [ $p = campus_basic ] || for kv in $functions; do grep -qxF -- "$kv" /tmp/fp_$$_$p || bad "$p: not $kv"; done
done
for kv in $functions; do k=${kv%%=*}; w=off; [ $k != SKID_MEET_DIRECT_RETRY_S ] || w=0
  grep -qxF "$k=$w" /tmp/fp_$$_campus_basic || bad "campus_basic: not $k=$w"
  resolve campus "$k=$w" > /tmp/fp_$$_one; [ "$(diff /tmp/fp_$$_campus /tmp/fp_$$_one | grep '^>')" = "> $k=$w" ] || bad "the caller cannot switch off $k alone"; done
d=$(diff /tmp/fp_$$_campus /tmp/fp_$$_campus_basic | sed -nE 's/^[<>] ([A-Z0-9_]+)=.*/\1/p' | sort -u || true)
[ "$d" = "$( (tr ' ' '\n' <<< "$later"; echo "$off"; printf '%s\n' SKID_COOP_REGION_FENCE SKID_GB_BOUND_XY SKID_R2_MAX_SPEED SKID_SCENE_FENCE) | sort)" ] || bad "campus_basic and campus differ in: $d"
# none is forgotten: every switch in flow.env's part of the functions is in the list above, so campus_basic.env has it off, and the start check asks for each
part=$(sed -n '/^# Functions of single robots/,/^# No way home inside a run/p' "$c/flow.env" | sed -nE 's/^([A-Z][A-Z0-9_]*)\??=.*/\1/p')
[ -n "$part" ] || bad "flow.env: its part with the functions of single robots is not found"
for k in $part; do case "$k" in SKID_AERIAL_RIM_ESCAPE|SKID_AERIAL_RETREAT_OWN_WAY) continue ;; esac   # campus_basic has these two on
  grep -qx "$k" <<< "$off" || bad "$k is new among the functions in flow.env: it belongs into this test, campus_basic.env (off), start_check/common.env and check_start.sh too"; done
for k in $off; do grep -q "^$k=" "$here/run/start_check/common.env" || bad "start_check/common.env does not ask for $k"; done
grep -qxF SKID_R2_MAX_SPEED=0.5 /tmp/fp_$$_campus && grep -qxF SKID_R2_MAX_SPEED= /tmp/fp_$$_mine || bad "a profile's own ?= line does not win over the base"
resolve campus SKID_MATCHER=inlier SKID_GB_BOUND_XY=80 SKID_MEET=off > /tmp/fp_$$_env
grep -qxF SKID_MATCHER=inlier /tmp/fp_$$_env && grep -qxF SKID_GB_BOUND_XY=80 /tmp/fp_$$_env || bad "the caller's value does not win over a ?= line"
grep -qxF SKID_MEET=periodic /tmp/fp_$$_env || bad "a fixed line of the base is overridden by the caller"
# the name campus_flow is accepted for campus, with a notice (the wrong stop ends the script before anything can start)
said=$(bash "$here/run/run_profile.sh" x no-number "" campus_flow 2>&1 || true); grep -q 'campus_flow is now called campus' <<< "$said" || bad "no notice for the former name campus_flow"
# the check of a running simulation has a list of its own (start_check/): the profiles give those values, and where a profile is silent the scene's
# presets (skid_exploration/config/scenes/<scene>.yaml, read by run_scene.sh after it)
for p in campus mine indoor tunnel; do while IFS= read -r l; do
    k=${l%%=*}; w=${l#*=}; u=$(sed -n "s/^$k=//p" /tmp/fp_$$_$p); [ -n "$u" ] || u=$(sed -nE "s/^$k: *([^ #]+).*/\1/p" "$here/../ros1/skid_exploration/config/scenes/$p.yaml")
    if [ "$k" = SKID_R2_ROBOT ]; then [ "$u" = auto ] || bad "$p: SKID_R2_ROBOT=$u"
    elif [ "$u" != "$w" ] && ! { [ -z "$u" ] && [[ "$w" =~ ^(off|all)$ ]]; }; then bad "$p gives $k=$u, decided $w"; fi
  done < <(grep -h '^SKID' "$here/run/start_check/common.env" "$here/run/start_check/$p.env"); done
# roslaunch's own list (ros1/scripts/run_mode.py): every scene has a profile, and those of the HERCULES simulator, and only those, say so in it
python3 - "$here/../../ros1/scripts/run_mode.py" "$c" <<'PY' || fail=1
import os, re, sys
text = open(sys.argv[1]).read(); names = {}
exec('\n'.join(re.findall(r'^(?:HERCULES_)?SCENES = .*$', text, re.M)), names)
ready = names['SCENES']
bad = [s for s in ready if not os.path.isfile(os.path.join(sys.argv[2], s + '.env'))]
bad += [s for s in ('campus', 'mine', 'indoor', 'tunnel', 'town', 'city') if s not in ready]
bad += [s for s in ready if s not in bad and ('SKID_SIMULATOR=hercules' in open(os.path.join(sys.argv[2], s + '.env')).read().split('\n')) != (s in names['HERCULES_SCENES'])]
print('FAIL: run_mode.py and the profiles: %s' % bad if bad else 'ok: run_mode.py starts ' + ', '.join(ready)); sys.exit(bool(bad))
PY
rm -f /tmp/fp_$$_*
[ "$fail" = 0 ] && echo "ok: run profiles"
exit "$fail"
