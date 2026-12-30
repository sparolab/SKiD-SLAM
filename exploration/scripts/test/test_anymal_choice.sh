#!/usr/bin/env bash
# SKID_R2_ROBOT=auto|anymal_c|anymal_d: which ANYmal a run gets, and that it stops before the start without the files of the ANYmal D (no ROS).
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); t=$(mktemp -d); trap 'rm -rf "$t"' EXIT; fail=0
block=$(sed -n '/^# >>> which ANYmal/,/^# <<< which ANYmal/p' "$here/run_scene.sh"); [ -n "$block" ] || { echo "FAIL: block not found"; exit 1; }
mkdir -p "$t/full/ws/devel/lib/tbai_ros_bob" "$t/part"; touch "$t"/full/{anymal_d.urdf,run.sh,config_anymal_d_blind.yaml,ws/devel/lib/tbai_ros_bob/simple_blind} "$t/part/run.sh"
run() { env -i PATH="$PATH" SKID_R2_PLATFORM=anymal_c SKID_ANYMAL_CONTROLLER=tbai "$@" bash --norc -c "$block
echo \"\${SKID_R2_ROBOT:-unset}\"" 2> "$t/err" || echo "exit $?"; }
check() { [ "$2" = "$3" ] && echo "ok: $1" || { echo "FAIL: $1: $2, wanted $3"; fail=1; }; }
check 'auto with the files' "$(run SKID_R2_ROBOT=auto SKID_ANYMAL_D_ENV="$t/full")" anymal_d
fetch='bash exploration/scripts/setup/fetch_assets.sh anymal_d'
check 'auto without them: no run' "$(run SKID_R2_ROBOT=auto SKID_ANYMAL_D_ENV="$t/none")" 'exit 2'
grep -qF "$fetch" "$t/err" && echo 'ok: and names the command' || { echo 'FAIL: no command'; fail=1; }
check 'auto with some of them: no run' "$(run SKID_R2_ROBOT=auto SKID_ANYMAL_D_ENV="$t/part")" 'exit 2'
check 'auto with the champ controller' "$(run SKID_R2_ROBOT=auto SKID_ANYMAL_D_ENV="$t/full" SKID_ANYMAL_CONTROLLER=champ)" anymal_c
check 'auto on a Scout' "$(run SKID_R2_ROBOT=auto SKID_ANYMAL_D_ENV="$t/full" SKID_R2_PLATFORM=scout)" anymal_c
check 'anymal_d asked for, not there' "$(run SKID_R2_ROBOT=anymal_d SKID_ANYMAL_D_ENV="$t/none")" 'exit 2'
check 'anymal_c asked for' "$(run SKID_R2_ROBOT=anymal_c SKID_ANYMAL_D_ENV="$t/full")" anymal_c
check 'unknown name' "$(run SKID_R2_ROBOT=spot)" 'exit 2'
check 'not set' "$(run)" unset
# preflight.sh, before anything starts: what it says of the ANYmal D (it also misses the workspace here)
pre() { env -i PATH="$PATH" SKID_WS="$t" SKID_OUTPUTS="$t" SKID_ASSETS_DIR="$t/assets" SKID_R2_PLATFORM=anymal_c SKID_ANYMAL_CONTROLLER=tbai "$@" bash "$here/run/preflight.sh" 2>&1 | grep 'ANYmal D of robot2' || echo nothing; }
for s in campus mine indoor tunnel; do check "$s without the files names the command" "$(pre SKID_SCENE=$s SKID_R2_ROBOT=auto | grep -oF "$fetch")" "$fetch"; done
check 'with the files nothing' "$(pre SKID_R2_ROBOT=auto SKID_ANYMAL_D_ENV="$t/full")" nothing
check 'the C asked for: nothing' "$(pre SKID_R2_ROBOT=anymal_c)" nothing
# town and city (a Go2 in this place) must not ask for them
check 'HERCULES asks for the C' "$(grep -c '^SKID_R2_ROBOT=anymal_c$' "$here/../envs/hercules/ros1/config/run.env")" 1
exit $fail
