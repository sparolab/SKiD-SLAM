#!/usr/bin/env bash
# skid eval [RUN] [--length SECONDS] [--volume | --merge]     judge a finished run
#
# RUN is a run folder or its name in the output folder; without it the newest run is judged. Nothing in it is changed.
#
#   (nothing)    the 14 lines of exploration/evaluation/README.md: yes, no or not shown for each
#   --length S   simulated seconds that the run must have (default 1000)
#   --volume     the explored volume, computed again from the recorded scans
#   --merge      the error of the merged map against the simulator's poses
#
# Exit status of the judgement: 0 no line failed, 1 a line failed, 2 a record is missing.
set -euo pipefail
source "$skid_root/cli/lib/common.sh"
wanted=; merged=; tool=exploration/evaluation/judge_run.py; args=()
while [[ $# -gt 0 ]]; do case "$1" in
  -h|--help) usage "${BASH_SOURCE[0]}"; exit 0 ;;
  --length) [[ "${2:-}" =~ ^[0-9.]+$ ]] || die "eval: --length needs a number"; args+=(--length "$2"); shift ;;
  --volume) tool=exploration/evaluation/explored_volume/scan_volume.py ;;
  --merge) tool=exploration/evaluation/merged_map/merge_eval.py; merged=1 ;;
  -*) die "eval: unknown option '$1' (./skid help eval)" ;;
  *) [[ -z "$wanted" ]] || die "eval: one run at a time"; wanted=$1 ;;
esac; shift; done
if [[ $in_container == 0 ]]; then host_folders; need_docker; fi
folder=$(run_folder "$wanted"); [[ -n "$folder" ]] || die "eval: there is no run yet"
[[ -z "$merged" ]] || args+=(--merge "$folder/skid_merge")
in_stack python3 "$( [[ $in_container == 0 ]] || echo "$skid_root/")$tool" "$folder" "${args[@]}"
