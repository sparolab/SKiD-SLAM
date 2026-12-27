#!/usr/bin/env bash
# SKID_R2_ROBOT=auto|anymal_c|anymal_d: which ANYmal a run gets with and without the files of the ANYmal D (no ROS).
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); t=$(mktemp -d); trap 'rm -rf "$t"' EXIT; fail=0
block=$(sed -n '/^# >>> which ANYmal/,/^# <<< which ANYmal/p' "$here/run_scene.sh"); [ -n "$block" ] || { echo "FAIL: block not found"; exit 1; }
mkdir -p "$t/full/ws/devel/lib/tbai_ros_bob" "$t/part"; touch "$t"/full/{anymal_d.urdf,run.sh,config_anymal_d_blind.yaml,ws/devel/lib/tbai_ros_bob/simple_blind} "$t/part/run.sh"
run() { env -i PATH="$PATH" SKID_R2_PLATFORM=anymal_c SKID_ANYMAL_CONTROLLER=tbai "$@" bash --norc -c "$block
echo \"\${SKID_R2_ROBOT:-unset}\"" 2> "$t/err" || echo "exit $?"; }
check() { [ "$2" = "$3" ] && echo "ok: $1" || { echo "FAIL: $1: $2, wanted $3"; fail=1; }; }
check 'auto with the files' "$(run SKID_R2_ROBOT=auto SKID_ANYMAL_D_ENV="$t/full")" anymal_d
check 'auto without them' "$(run SKID_R2_ROBOT=auto SKID_ANYMAL_D_ENV="$t/none")" anymal_c
grep -q 'NOTICE: robot2 is the ANYmal C' "$t/err" && echo 'ok: and says so' || { echo 'FAIL: no notice'; fail=1; }
check 'auto with some of them' "$(run SKID_R2_ROBOT=auto SKID_ANYMAL_D_ENV="$t/part")" anymal_c
check 'auto with the champ controller' "$(run SKID_R2_ROBOT=auto SKID_ANYMAL_D_ENV="$t/full" SKID_ANYMAL_CONTROLLER=champ)" anymal_c
check 'auto on a Scout' "$(run SKID_R2_ROBOT=auto SKID_ANYMAL_D_ENV="$t/full" SKID_R2_PLATFORM=scout)" anymal_c
check 'anymal_d asked for, not there' "$(run SKID_R2_ROBOT=anymal_d SKID_ANYMAL_D_ENV="$t/none")" 'exit 2'
check 'anymal_c asked for' "$(run SKID_R2_ROBOT=anymal_c SKID_ANYMAL_D_ENV="$t/full")" anymal_c
check 'unknown name' "$(run SKID_R2_ROBOT=spot)" 'exit 2'
check 'not set' "$(run)" unset
exit $fail
