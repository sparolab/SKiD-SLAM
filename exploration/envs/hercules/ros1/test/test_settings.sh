#!/usr/bin/env bash
# The settings of a run differ from the campus runs' (configs/campus.env through scripts/run_scene.sh) only in the names listed in the
# two profiles; the common settings (configs/flow.env) are the same.
# No ROS; an empty stand-in workspace satisfies the "is it installed" checks.
set -euo pipefail
HERC=$(cd "$(dirname "$0")/.." && pwd); ROOT=$(cd "$HERC/../../.." && pwd); t=$(mktemp -d); trap 'rm -rf "$t"' EXIT
mkdir -p "$t"/ws/devel/lib/{fast_lio,bievr_lio_ros1} "$t/ws/src/kiss_imu_ros1" "$t/kiss/configs/sim" "$t/kiss/kiss_imu_ros1/scripts" "$t/py"
cp /bin/true "$t/ws/devel/lib/fast_lio/fastlio_mapping"; cp /bin/true "$t/ws/devel/lib/bievr_lio_ros1/process_topics"
touch "$t/kiss/configs/sim/mid360.yaml" "$t/kiss/kiss_imu_ros1/scripts/kiss_imu_node.py"
clean() { env -i PATH="$PATH" ROOT="$ROOT" SKID_WS="$t/ws" KISS_IMU_ROOT="$t/kiss" SKID_KISSIMU_PYTHONPATH="$t/py" SKID_RERUN_PYTHON=/bin/true bash --norc -uc "$1"; }
resolve() { clean "$1; hercules_settings 2>/dev/null; env | grep '^SKID_' | sort"; }
resolve "source '$HERC/settings.sh'" > "$t/hercules"
# the campus: the same steps without run.env and robots.env, start poses kept out of the comparison
sed -e 's#load_profile "$env/run.env"#load_profile "$ROOT/configs/campus.env"#' -e 's#load_profile "$env/robots.env" || return 2#:#' "$HERC/settings.sh" > "$t/campus.sh"
resolve "source '$t/campus.sh'" > "$t/campus"
got=$( (diff "$t/campus" "$t/hercules" || true) | sed -nE 's/^> (SKID_[A-Z0-9_]+)=.*/\1/p; s/^< (SKID_[A-Z0-9_]+)=.*/\1/p' | sort -u)
want=$(sed -nE 's/^(SKID_[A-Z0-9_]+)\??=.*/\1/p' "$HERC/config/run.env" "$HERC/config/robots.env" "$ROOT/configs/campus.env" | sort -u)
extra=$(comm -23 <(echo "$got") <(echo "$want")); [ -z "$extra" ] || { echo "FAIL: differs from the campus without being listed in run.env or robots.env: $extra"; exit 1; }
[ "$(wc -l < "$t/hercules")" -gt 150 ] || { echo "FAIL: only $(wc -l < "$t/hercules") settings"; exit 1; }
for kv in SKID_R1_PLATFORM=hercules_husky SKID_R1_PLANNER=cute SKID_R2_PLATFORM=hercules_go2 SKID_R2_LIO_BACKEND=bievr SKID_R2_PLANNER=gbplanner SKID_R2_NAV=art \
  SKID_R3_LIO_BACKEND=kissimu SKID_R3_PLANNER=gbplanner SKID_RELAY_LINK_MODE=rssi SKID_COOP_FIRST_AUCTION_WHOLE_TEAM=on SKID_CROSS_LEVEL_GATE=on; do
  grep -qxF "$kv" "$t/hercules" || { echo "FAIL: $kv is not set"; exit 1; }; done
# the functions of single robots, as in the Gazebo scenes (configs/flow.env)
functions='SKID_MEET_DIRECT_RETRY_S=30 SKID_ART_LIVE_OBSTACLES=on SKID_ART_LOOK_FIRST=on SKID_ART_KEEP_WAY=on SKID_ANYMAL_START_LOOK_AROUND=on SKID_GB_EDGE_ENDS_ON_MAP=on SKID_LOCAL_NAV_FOLLOW_PATH=robot1
  SKID_SCOUT_BODY_CHECK_M=0.10 SKID_SCOUT_BODY_ROOM_M=0.3 SKID_SCOUT_MATE_AHEAD_S=4 SKID_AERIAL_ESCAPE_BY_TIME=on SKID_AERIAL_COMMAND_LOG=on SKID_DRONE_NEARBY_GROUND=on'
for kv in $functions; do for f in hercules campus; do grep -qxF "$kv" "$t/$f" || { echo "FAIL: $f: not $kv"; exit 1; }; done; done
# what a map changes against wiring, and nothing else
declare -A only=([town]='SKID_GB_BOUND_XY=205 SKID_R2_ART_SLOPE_FIT=footprint SKID_AERIAL_EARLY_BRAKING=on'
  [city]='SKID_COOP_REGION_FENCE=on SKID_GB_BOUND_XY=265 SKID_SCENE_FENCE=on SKID_AERIAL_EARLY_BRAKING=on')
for m in town city; do
  ( export HERCULES_MAP=$m; resolve "export HERCULES_MAP=$m; source '$HERC/settings.sh'" ) > "$t/$m"
  b=$( (diff "$t/hercules" "$t/$m" || true) | sed -n 's/^> //p' | sort | tr '\n' ' '); w=$(printf '%s\n' ${only[$m]} "SKID_SCENE=hercules_$m" | sort | tr '\n' ' ')
  [ "$b" = "$w" ] || { echo "FAIL: $m differs from wiring in: $b (wanted: $w)"; exit 1; }
  for k in SKID_AERIAL_EARLY_BRAKING SKID_AERIAL_ESCAPE_BY_TIME SKID_AERIAL_COMMAND_LOG SKID_GB_EDGE_ENDS_ON_MAP SKID_LOCAL_NAV_FOLLOW_PATH; do   # a run can still switch each of them off
    resolve "export HERCULES_MAP=$m $k=off; source '$HERC/settings.sh'" > "$t/asked"; grep -qxF "$k=off" "$t/asked" || { echo "FAIL: a run of $m cannot switch $k off"; exit 1; }; done
  echo "ok: $m differs from wiring in $b"
done
# the defaults on every map; a run can still ask for another value
for kv in SKID_COOP_NO_MOTION_GIVEBACK=on SKID_ROUTE_RECHECK=on SKID_ROUTE_NO_WAY_AT_ONCE=on SKID_COOP_IGNORE_EMPTY_OK=on SKID_COOP_LOG_DROPPED=on SKID_COOP_ASK_MISSING=off SKID_MASK_TEAMMATES_HEIGHT=on SKID_MATCHER=solid SKID_CROSS_CONTRADICTION=on SKID_JOIN_CLOSE=on SKID_MEET_BEFORE_JOIN=on SKID_INTRA_DESCRIPTOR=solid SKID_INTRA_KEYFRAME_S=1 SKID_INTRA_REGISTRATION=kiss SKID_INTRA_OWN_THREAD=on SKID_INTRA_ODOM_EDGE=cauchy SKID_INTRA_ODOM_SIGMA_M=0.01 SKID_INTRA_ODOM_SIGMA_DEG=0.02 \
  SKID_AERIAL_RIM_ESCAPE=on SKID_AERIAL_EARLY_BRAKING=off \
  SKID_AERIAL_RETREAT_OWN_WAY=on SKID_AERIAL_BODY_RADIUS_M=0.70 SKID_DRONE_MIN_AGL=1.7 SKID_DRONE_FLOOR_RANGE_M=10 SKID_GB_TIME_BUDGET_S=4800 SKID_SCENE_FENCE=off SKID_COOP_REGION_FENCE=off; do
  grep -qxF "$kv" "$t/hercules" || { echo "FAIL: $kv is not the default"; exit 1; }; done
for kv in SKID_MATCHER=inlier SKID_CROSS_CONTRADICTION=off SKID_AERIAL_BODY_RADIUS_M=0.55 SKID_DRONE_MIN_AGL=0.8 SKID_DRONE_FLOOR_RANGE_M=6 SKID_GB_TIME_BUDGET_S=2400 SKID_SCENE_FENCE=on SKID_AERIAL_EARLY_BRAKING=on SKID_ART_LOOK_FIRST=off SKID_MEET_DIRECT_RETRY_S=0; do
  resolve "export $kv; source '$HERC/settings.sh'" > "$t/asked"; grep -qxF "$kv" "$t/asked" || { echo "FAIL: a run cannot set $kv"; exit 1; }; done
# the body options go off with the word off, which the launch files get as the empty value
resolve "export SKID_SCOUT_BODY_CHECK_M=off SKID_SCOUT_BODY_ROOM_M=off SKID_SCOUT_MATE_AHEAD_S=off; source '$HERC/settings.sh'" > "$t/asked"
[ "$(grep -cxE 'SKID_SCOUT_(BODY_CHECK_M|BODY_ROOM_M|MATE_AHEAD_S)=' "$t/asked")" = 3 ] || { echo "FAIL: the body options are not off: $(grep '^SKID_SCOUT_' "$t/asked")"; exit 1; }
# the slope options hold the ANYmal's limits, the Go2 has its own: a run that asks for them is refused and says so
for k in SKID_ART_SLOPE_CROSS_DEG SKID_ART_SLOPE_ALONG_DEG SKID_ART_SLOPE_FIT_RADIUS_M SKID_ART_SLOPE_START_FREE_MAX_DEG; do
  rc=0; said=$(clean "export $k=14; source '$HERC/settings.sh'; hercules_settings" 2>&1 > /dev/null) || rc=$?
  [ "$rc" = 2 ] && grep -q "$k=14.*ANYmal" <<< "$said" || { echo "FAIL: $k is not refused (code $rc): $said"; exit 1; }; done
# a baseline planner (HERCULES_METHOD): on town and city only, with the files of that map; nothing of it in our own run
rc_of() { local r=0 o; o=$(clean "export $1; source '$HERC/settings.sh'; hercules_settings" 2>&1 > /dev/null) || r=$?; echo "$(tail -1 <<< "$o") rc=$r"; }
for kv in SKID_R1_PLANNER=mgg SKID_R2_PLANNER=heha SKID_R1_PLANNER=tare SKID_PLANNER=mgg HERCULES_METHOD=mgg HERCULES_METHOD=mtare; do
  [[ "$(rc_of "$kv")" == *"on the maps town and city"*"rc=2" ]] || { echo "FAIL: $kv on the map wiring is not refused: $(rc_of "$kv")"; exit 1; }; done
[[ "$(rc_of HERCULES_METHOD=nothing)" == *"no method overlay"*"rc=2" ]] || { echo "FAIL: an unknown method: $(rc_of HERCULES_METHOD=nothing)"; exit 1; }
for m in town city; do
  ! grep -qE '^SKID_(SCENE_FENCE_ROBOTS|R1_X|MGG_ROBOTS|HEHA_TEAM|BASELINE_TEAM|TARE_ENVIRONMENT)=' "$t/$m" || { echo "FAIL: our own run of $m has a baseline's setting"; exit 1; }
  for q in mgg:mgg heha:heha mtare:tare muitare:tare; do
    k=${q%:*}; resolve "export HERCULES_MAP=$m HERCULES_METHOD=$k; source '$HERC/settings.sh'" > "$t/$m.$k"
    w="SKID_SCENE=hercules_$m SKID_R1_PLANNER=${q#*:} SKID_R2_PLANNER=${q#*:} SKID_R3_PLANNER=gbplanner SKID_SCENE_FENCE_ROBOTS=robot3 SKID_GB_COOP=off SKID_COOP_REGION_FENCE=off SKID_RSSI_GBPLANNER=false SKID_INDEPENDENT_RSSI=false
      SKID_R1_PLATFORM=hercules_husky SKID_R2_PLATFORM=hercules_go2 $(grep '^SKID_SCENE_FENCE=' "$t/$m") $(grep '^SKID_GB_BOUND_XY=' "$t/$m") $(grep '^SKID_DRONE_MIN_AGL=' "$t/$m")"
    case $k in mgg) w+=" SKID_MGG_ROBOTS=robot1,robot2" ;; heha) w+=" SKID_HEHA_TEAM=robot1,robot2 SKID_HEHA_BEACONS=robot3" ;;
      *) w+=" SKID_BASELINE_TEAM=$k SKID_BASELINE_TEAM_ROBOTS=robot1,robot2 SKID_TARE_ENVIRONMENT=campus" ;; esac
    for kv in $w; do grep -qxF "$kv" "$t/$m.$k" || { echo "FAIL: $k in $m: not $kv"; exit 1; }; done
    ! grep -q '^SIMULATOR_SCENE=' "$t/$m.$k" || { echo "FAIL: SIMULATOR_SCENE is exported"; exit 1; }
  done
  # the start poses do not stay in the settings: run_hercules.sh takes them from the map it starts
  said=$(clean "export HERCULES_MAP=$m HERCULES_METHOD=mtare; source '$HERC/settings.sh'; hercules_settings 2>/dev/null; echo \${SKID_R2_X:-none}")
  [ "$said" = none ] || { echo "FAIL: $m: the start poses stay in the settings ($said)"; exit 1; }
done
echo "ok: the four baselines are set up on town and city, and refused on another map"
echo "ok: $(wc -l < "$t/hercules") settings, different from the campus: $(echo $got)"
