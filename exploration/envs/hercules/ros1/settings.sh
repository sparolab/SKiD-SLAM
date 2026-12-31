#!/usr/bin/env bash
# hercules_settings: every SKID_* setting of a run, exported. The settings and checks of scripts/run_scene.sh are used themselves (its part
# between the "scene environment" marks), for the campus fleet; config/robots.env then puts this simulator's robots in the same roles.
# HERCULES_MAP=town (default wiring): config/<map>.env is read after run.env when there is one.
# HERCULES_METHOD=mgg|heha|mtare|muitare: a baseline as the ground robots' planner (baselines/methods/<name>.env, read as an overlay over
# both files above); empty: our own run.
# Needs ROOT = exploration/. No ROS command. Test: test/test_settings.sh
hercules_settings() {
  local env=$ROOT/envs/hercules/ros1/config block i k over= baseline=0 map=${HERCULES_MAP:-wiring} poses
  # read by the baselines' part of run_scene.sh's settings: the scene whose files a baseline gets (the settings start from the campus)
  local SIMULATOR_SCENE=
  if [ -n "${HERCULES_METHOD:-}" ]; then
    over=$ROOT/baselines/methods/$HERCULES_METHOD.env
    [ -f "$over" ] || { echo "HERCULES_METHOD=$HERCULES_METHOD: no method overlay $over" >&2; return 2; }
  fi
  source "$ROOT/scripts/run/load_profile.sh"
  load_profile "$env/run.env" ${over:+"$over"} || return 2   # on configs/flow.env
  if [ -f "$env/$map.env" ]; then load_profile "$env/$map.env" ${over:+"$over"} || return 2; fi
  # slope limits given from outside are the ANYmal's (robot.launch), and none walks here: refused, not dropped without a word
  for k in SKID_ART_SLOPE_CROSS_DEG SKID_ART_SLOPE_ALONG_DEG SKID_ART_SLOPE_FIT_RADIUS_M SKID_ART_SLOPE_START_FREE_MAX_DEG; do
    [ -z "${!k:-}" ] || { echo "$k=${!k}: these are the ANYmal's limits. The Go2 has its own: ros1/skid_hardware/config/art/hercules_go2/art_planner.yaml" >&2; return 2; }
  done
  # a baseline planner (exploration/baselines): its files are those of this map, and its box or shared frame is placed by the map's start
  # poses. Our own planners get neither. Only the drone has a fence node here (launch/hercules_three.launch).
  for k in SKID_R1_PLANNER SKID_R2_PLANNER SKID_R3_PLANNER SKID_PLANNER; do case "${!k:-}" in mgg|heha|tare) baseline=1 ;; esac; done
  if [ $baseline = 1 ]; then
    case "$map" in town|city) ;; *) echo "a baseline planner runs on the maps town and city, not on '$map' (exploration/baselines/scenes.txt)" >&2; return 2 ;; esac
    SIMULATOR_SCENE=hercules_$map
    poses=$(python3 "$ROOT/envs/hercules/ros1/checks/map_facts.py" "$ROOT/envs/hercules/ros1/maps/$map.json" "$env/rf_$map.yaml") || return 2
    while IFS='=' read -r k i; do case "$k" in SKID_R[1-3]_*) export "$k=$i" ;; esac; done <<< "$poses"
  fi
  export SKID_BIEVR_SENSOR_CONFIG=$env/bievr_go2.yaml
  export SKID_KISSIMU_OVERRIDES='["extrinsics.t_I_L=[0.0, 0.0, 0.15]"]'
  # without the Gazebo part: the case that picks the world's launch file and looks for its mesh
  block=$(python3 - "$ROOT/scripts/run_scene.sh" <<'PY'
import re, sys
s = open(sys.argv[1]).read()
a, b = s.index('# >>> scene environment'), s.index('# <<< scene environment')
s, n = re.subn(r'case "\$SKID_SCENE" in\n  mine\)\n.*?\nesac\n', '', s[a:b], count=1, flags=re.S)
assert n == 1 and 'SCENE_LAUNCH' not in s
print(s)
PY
) || return 2
  cd "$ROOT" && eval "$block"
  load_profile "$env/robots.env" || return 2
  export SKID_SCENE=hercules_$map
  # start poses of the campus: not used here, removed so that no log shows them (run_hercules.sh exports the map's where they are needed)
  for i in 1 2 3; do for k in X Y Z ROLL PITCH YAW; do unset "SKID_R${i}_$k"; done; done
}
