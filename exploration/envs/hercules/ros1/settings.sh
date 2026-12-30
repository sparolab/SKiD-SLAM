#!/usr/bin/env bash
# hercules_settings: every SKID_* setting of a run, exported. The settings and checks of scripts/run_scene.sh are used themselves (its part
# between the "scene environment" marks), for the campus fleet; config/robots.env then puts this simulator's robots in the same roles.
# HERCULES_MAP=town (default wiring): config/<map>.env is read after run.env when there is one.
# Needs ROOT = exploration/. No ROS command. Test: test/test_settings.sh
hercules_settings() {
  local env=$ROOT/envs/hercules/ros1/config block i k
  source "$ROOT/scripts/run/load_profile.sh"
  load_profile "$env/run.env" || return 2   # on configs/flow.env
  if [ -f "$env/${HERCULES_MAP:-wiring}.env" ]; then load_profile "$env/${HERCULES_MAP:-wiring}.env" || return 2; fi
  # slope limits given from outside are the ANYmal's (robot.launch), and none walks here: refused, not dropped without a word
  for k in SKID_ART_SLOPE_CROSS_DEG SKID_ART_SLOPE_ALONG_DEG SKID_ART_SLOPE_FIT_RADIUS_M SKID_ART_SLOPE_START_FREE_MAX_DEG; do
    [ -z "${!k:-}" ] || { echo "$k=${!k}: these are the ANYmal's limits. The Go2 has its own: ros1/skid_hardware/config/art/hercules_go2/art_planner.yaml" >&2; return 2; }
  done
  # a baseline planner (exploration/baselines) is not connected to this simulator's robots and launch path: refused by name, and not
  # checked as the campus scene these settings start from (its HEHA box, its TARE file). baselines/scenes.txt has the pairs.
  for k in SKID_R1_PLANNER SKID_R2_PLANNER SKID_R3_PLANNER SKID_PLANNER SKID_BASELINE_TEAM; do
    case "$k=${!k:-}" in SKID_R?_PLANNER=mgg|SKID_R?_PLANNER=heha|SKID_R?_PLANNER=tare|SKID_PLANNER=mgg|SKID_PLANNER=heha|SKID_BASELINE_TEAM=mtare|SKID_BASELINE_TEAM=muitare)
      echo "$k=${!k}: the baseline planners are not connected to the HERCULES scenes (town, city): they run in the Gazebo scenes (exploration/baselines/scenes.txt)" >&2; return 2 ;; esac
  done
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
  export SKID_SCENE=hercules_${HERCULES_MAP:-wiring}
  # start poses of the campus: not used here, removed so that no log shows them
  for i in 1 2 3; do for k in X Y Z ROLL PITCH YAW; do unset "SKID_R${i}_$k"; done; done
}
