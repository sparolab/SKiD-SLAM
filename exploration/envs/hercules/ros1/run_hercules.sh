#!/usr/bin/env bash
# One run on the HERCULES simulator, inside the container that has the workspace. The simulator runs already (its launch line: README.md).
#   MAP=maps/wiring.json STOP=600 [SOLO=robot2] exploration/envs/hercules/ros1/run_hercules.sh
# MAP    the map the simulator was started with (start poses and anchor for the log and for checks). Its file name selects the radio settings
#        config/rf_<name>.yaml and, when there is one, config/<name>.env. town and city: the runs; wiring: wiring and goal test
# STOP   ends the run this many simulated seconds after the start signal; empty: until Ctrl-C
# GOALS  1: goal test (scripts/goal_test.py) instead of exploration
# HERCULES_DRONE_REGISTRATION_FULL_VIEW=on: the drone registers its map with all 70 rings (default off: the upper 40)
# SOLO   robot1 | robot2 | robot3: only that robot's stack
# HERCULES_METHOD=mgg | heha | mtare | muitare: a baseline plans the Husky and the Go2 (exploration/baselines); town and city only
# Writes $SKID_OUTPUTS/hercules_run_XXXXXX/ with the file names of scripts/run_scene.sh, so that the run checks (scripts/run/scene_runs, evaluation/) read it.
set -u
HERC=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); ROOT=$(cd "$HERC/../../.." && pwd)
[[ ${STOP:-0} =~ ^[0-9]+$ ]] || { echo 'STOP: whole seconds' >&2; exit 2; }
MAP=${MAP:-$HERC/maps/wiring.json}; [[ "$MAP" == */* ]] || MAP=$HERC/maps/$MAP   # a name alone is one of maps/
MAP=$(readlink -m "$MAP"); [ -s "$MAP" ] || { echo "MAP not found: $MAP (maps: $(cd "$HERC/maps" && echo *.json))" >&2; exit 2; }
( cd "$HERC/maps" && grep -qx "$(sha256sum < "$MAP" | cut -d' ' -f1)  $(basename "$MAP")" SHA256.txt ) ||
  { echo "$MAP is not a frozen map: its hash is not the one in maps/SHA256.txt" >&2; exit 2; }
export HERCULES_MAP=$(basename "$MAP" .json); RF=$HERC/config/rf_$HERCULES_MAP.yaml
[ -s "$RF" ] || { echo "no radio settings for the map $HERCULES_MAP: $RF" >&2; exit 2; }
# SKID_MASTER_PORT (set by run.launch mode:=exploration): use the caller's ROS master, which must be fresh, instead of an own one
P=${SKID_MASTER_PORT:-${HERCULES_MASTER_PORT:-11711}}
export ROS_MASTER_URI=http://127.0.0.1:$P ROS_IP=127.0.0.1 DISABLE_ROS1_EOL_WARNINGS=1
source /opt/ros/noetic/setup.bash; source "${SKID_SCENE_OVERLAY_SETUP:-${SKID_WS:-/skidpp_ws}/devel/setup.bash}"
python3 -c 'import msgpack' 2>/dev/null || { echo 'missing the Python package msgpack: pip3 install msgpack' >&2; exit 2; }
[ -z "${SOLO:-}" ] || export SKID_SOLO=$SOLO
source "$HERC/settings.sh"; hercules_settings || exit 2
W=$ROOT/scripts/run/scene_runs
exec 9>"/tmp/hercules-$P.lock"; flock -n 9 || { echo "a run already uses port $P" >&2; exit 2; }
if [ -n "${SKID_MASTER_PORT:-}" ]; then python3 "$W/runtime_guard.py" fresh-master "$ROS_MASTER_URI" ${SKID_MASTER_ALLOW:-} || exit 2
else python3 "$W/runtime_guard.py" ports "$P" || exit 2; fi
while IFS= read -r k; do grep -qxF "$k" "$ROOT/configs/known_options.txt" || echo "unknown option $k, ignored" >&2
done < <(env | grep -oE '^SKID_[A-Za-z0-9_]+' | sort -u)
OUT=${SKID_OUTPUTS:-/skidpp_outputs}; mkdir -p "$OUT"; RUN=$(mktemp -d "$OUT/hercules_run_XXXXXX"); chmod 755 "$RUN"; echo "$RUN" > "$OUT/LAST_RUN_HERCULES"
echo "Run: $RUN"   # at once: scripts/run/hercules_host.sh finds the folder of its run by this line
export ROS_LOG_DIR=$RUN/ros_logs SKID_SCENE_RUN_ID=$RUN
export SKID_KISSIMU_OUT=$RUN/kiss
cp "$MAP" "$RUN/map.json"
# start poses and anchor of the map, and the same anchor in the radio settings
python3 "$HERC/checks/map_facts.py" "$MAP" "$RF" > "$RUN/start_poses.env" || exit 2
{ env | grep -E '^(SKID|HERCULES)_'; cat "$RUN/start_poses.env"; } | sort > "$RUN/scene_profile_env.txt"
# SKID_SCENE_FENCE (default off): the test area of the map, given with the start poses (simulator knowledge)
FENCE=$HERC/config/fence_$(basename "$MAP" .json).yaml
if [ "${SKID_SCENE_FENCE:-off}" = on ] || [ "${SKID_COOP_REGION_FENCE:-off}" = on ]; then
  [ -s "$FENCE" ] || { echo "no fence for this map: $FENCE" >&2; exit 2; }
  set -a; . "$RUN/start_poses.env"; set +a; cp "$FENCE" "$RUN/"
fi
# a baseline: HEHA's box and M-TARE's shared frame are placed by the start poses
if [ -n "${SKID_HEHA_TEAM:-}${SKID_BASELINE_TEAM_ROBOTS:-}${SKID_MGG_ROBOTS:-}" ]; then set -a; . "$RUN/start_poses.env"; set +a; fi
printf 'ROS_MASTER_URI=%s\nSTOP_SIM_TIME_S=%s\nSIMULATOR=HERCULES\n' "$ROS_MASTER_URI" "${STOP:-disabled}" > "$RUN/runtime_env.txt"
reason='script exited'; now=unknown; start=; LAUNCH=0; WATCH=0
cleanup() {
  local result=$?; trap - EXIT; trap '' INT TERM HUP
  printf 'reason=%s\nlast_sim_time_s=%s\nexit_code=%s\nrun_start_sim_s=%s\n' "$reason" "$now" "$result" "${start:-not started}" > "$RUN/exit_reason.txt"
  python3 "$W/runtime_guard.py" stop "$RUN" "$LAUNCH" || true
  [ "$LAUNCH" -gt 0 ] && wait "$LAUNCH" 2>/dev/null; [ "$WATCH" -gt 0 ] && wait "$WATCH" 2>/dev/null
  python3 "$W/scan_health.py" "$RUN" > "$RUN/scan_health.txt" 2>&1 || true
  python3 "$W/stuck_times.py" "$RUN" 2>&1 | tee "$RUN/stuck_times.txt" || true
  echo "$RUN"; exit "$result"
}
trap cleanup EXIT; trap 'reason=SIGINT; exit 130' INT; trap 'reason=SIGTERM; exit 143' TERM; trap 'reason=SIGHUP; exit 129' HUP
setsid roslaunch --port="$P" hercules_bridge hercules_three.launch log_dir:="$RUN" task_time_limit_s:="${T:-10000}" task_distance_limit_m:="${DLIM:-10000}" \
  map:="$RUN/map.json" fence:="$FENCE" rf_config:="$RF" scenario:="$SKID_SCENE" goal_test:="$([ "${GOALS:-0}" = 1 ] && echo true || echo false)" \
  9>&- > "$RUN/launch.log" 2>&1 & LAUNCH=$!
setsid python3 -u "$W/registration_watch.py" "$RUN" --follow --parent-pid "$$" --output "$RUN/registration.log" 9>&- > /dev/null 2>&1 & WATCH=$!
ready=false
for _ in $(seq 1 60); do kill -0 "$LAUNCH" 2>/dev/null || break; python3 "$W/runtime_guard.py" sim-time "$ROS_MASTER_URI" && { ready=true; break; }; sleep 1; done
$ready || { reason='roslaunch or the clock did not start'; tail -30 "$RUN/launch.log" >&2; exit 1; }
python3 "$W/gt_logger.py" "$RUN/gt_lio_diag.jsonl" 9>&- > "$RUN/gt_logger.log" 2>&1 &
if [ "${SKID_PROCESS_MEMORY_S:-0}" != 0 ]; then   # logging only, default off: memory of every process of the run, anonymous and file-backed apart
  python3 "$W/process_memory.py" "$RUN" "$SKID_PROCESS_MEMORY_S" 9>&- > "$RUN/process_memory.log" 2>&1 &
fi
python3 "$HERC/scripts/truth_subscribers.py" --every 10 --log "$RUN/truth_subscribers.jsonl" 9>&- > "$RUN/truth_subscribers.txt" 2>&1 &
# for the run checks: wall and simulated time and memory every 20 s, the topics once at 60 s
echo 'wall_s,sim_s,mem_gib' > "$RUN/fleet4_watch.csv"; round=0; listed=false
while sleep 5; do
  now=$(tail -n 1 "$RUN/gt_lio_diag.jsonl" 2>/dev/null | python3 -c 'import json,sys; print(int(json.load(sys.stdin)["t"]))' 2>/dev/null || echo 0)
  if [ $((round++ % 4)) = 0 ]; then
    mem=$(cat /sys/fs/cgroup/memory.current 2>/dev/null || cat /sys/fs/cgroup/memory/memory.usage_in_bytes 2>/dev/null || echo 0)
    awk -v w="$(date +%s)" -v s="$now" -v m="$mem" 'BEGIN { printf "%s,%s,%.2f\n", w, s, m / 1073741824 }' >> "$RUN/fleet4_watch.csv"
  fi
  if ! $listed && [ "$now" -gt 60 ]; then listed=true; timeout 60 rostopic list -v > "$RUN/fleet4_topics.txt" 2>&1 & fi
  [ -n "$start" ] || start=$(timeout 8 rosparam get /skid_exploration/start_s 2>/dev/null | grep -E '^[0-9.]+$' || true)
  if ! kill -0 "$LAUNCH" 2>/dev/null; then
    wait "$LAUNCH"; result=$?; reason="roslaunch exited with code $result"
    if [ "$result" -eq 0 ] && grep -Eq 'REQUIRED process \[[^]]+\] has died!' "$RUN/launch.log"; then result=1; reason='required process died'; fi
    tail -25 "$RUN/launch.log" >&2; exit "$result"
  fi
  if [ -n "${STOP:-}" ] && [ -n "$start" ] && [ "$now" -ge $(( STOP + ${start%.*} )) ]; then reason="STOP=$STOP s after the start"; break; fi
done
