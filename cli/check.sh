#!/usr/bin/env bash
# skid check [RUN] [--require NAME=VALUE]     is the run that is going on the one its scene describes?
#
# Asks the running nodes and compares what they got with the settings of the scene. Changes nothing. Use it about five
# minutes after the start. Without RUN: the run that is going on. The last line is START OK when everything agrees.
#
#   --require NAME=VALUE   expect this value instead of the scene's, for a run that was started with it
set -euo pipefail
source "$skid_root/cli/lib/common.sh"
require=(); wanted=
while [[ $# -gt 0 ]]; do case "$1" in
  -h|--help) usage "${BASH_SOURCE[0]}"; exit 0 ;;
  --require) [[ "${2:-}" == *=* ]] || die "check: --require needs NAME=VALUE"; require+=(--require "$2"); shift ;;
  -*) die "check: unknown option '$1' (./skid help check)" ;;
  *) wanted=$1 ;;
esac; shift; done
script=exploration/scripts/check_start.sh
if [[ $in_container == 1 ]]; then exec bash "$skid_root/$script" "${require[@]}" ${wanted:+"$wanted"}; fi

host_folders; need_docker
source "$exploration/scripts/run/host_settings.sh"; host_names || exit 2
[[ -z "$wanted" ]] || wanted=$(run_folder "$wanted")
found=0; status=0
for name in "$gazebo_name" "$hercules_name"; do
  [[ -n "$(docker ps -q -f "name=^$name\$")" ]] || continue
  found=1; status=0
  docker exec "$name" bash "/opt/skid-slam/$script" "${require[@]}" ${wanted:+"$wanted"} && exit 0 || status=$?
  [[ $status == 2 ]] || exit "$status"   # 2: no run in this container, look into the other one
done
[[ $found == 1 ]] || die "check: none of your containers is running ($gazebo_name, $hercules_name)"
exit "$status"
