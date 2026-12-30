#!/usr/bin/env bash
# The SKID_* names this tree knows: exploration/configs/known_options.txt, generated from the sources.
#   known_options.sh            write the list
#   known_options.sh --check    exit 1 (with the difference) when the committed list is not what the sources give
# run_scene.sh warns about every SKID_* variable in a run's environment that is not in the list ("unknown option
# X, ignored"), so that a misspelt name, or one that nothing reads, does not go unnoticed.
# A name is known when it is written out anywhere in the code, configuration, launch files, patches or tests
# below (not in the *.md documentation, and not in test_run_scene_removed_names.sh, which names switches that no longer exist). Added to those:
#   - per robot names: one written out for one robot (SKID_R2_NAV) holds for robots 1-4, and so does one the code
#     builds from the robot's number (SKID_R%s_LASERS, SKID_R${i}_LIDAR, SKID_R<n>_MAX_SPEED);
#   - EXTRA: names to accept although no file here has them (none now).
set -euo pipefail
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
list=exploration/configs/known_options.txt
EXTRA=""
generate() {
  cd "$repo"
  {
    # a whole name: not the stem of a built one (SKID_R<n>_, SKID_R${i}_, 'SKID_' + ...)
    grep -rIhoP 'SKID_[A-Z0-9_]*[A-Z0-9](?![A-Za-z0-9_<$%{])' \
      --exclude='*.md' --exclude=known_options.txt --exclude=options.tsv --exclude=test_known_options.sh --exclude=test_run_scene_removed_names.sh --exclude-dir=__pycache__ --exclude-dir=thirdparty \
      exploration/configs exploration/scripts exploration/envs exploration/ros1 exploration/common exploration/patches exploration/tools exploration/baselines \
      exploration/docker core ros1 docker
    # ROS 2 and the evaluation: without their tests and CMakeLists.txt, whose SKID_* names are build variables, not options
    grep -rIhoP 'SKID_[A-Z0-9_]*[A-Z0-9](?![A-Za-z0-9_<$%{])' --exclude='*.md' --exclude=CMakeLists.txt --exclude-dir=test --exclude-dir=__pycache__ \
      exploration/ros2 exploration/evaluation
    # built per robot: SKID_R%s_X, SKID_R%d_X, SKID_R${i}_X, SKID_R<n>_X  ->  SKID_R1_X (expanded below)
    grep -rIhoP 'SKID_R(?:%[sd]|\$\{?[a-z]+\}?|<[a-z]>)_[A-Z0-9_]*[A-Z0-9](?![A-Za-z0-9_<$%{])' \
      --exclude='*.md' --exclude=known_options.txt --exclude=options.tsv --exclude=test_known_options.sh --exclude=test_run_scene_removed_names.sh --exclude-dir=__pycache__ --exclude-dir=thirdparty \
      exploration/configs exploration/scripts exploration/envs exploration/ros1 exploration/common exploration/patches exploration/tools exploration/baselines core ros1 |
      sed -E 's/^SKID_R[^_]+_/SKID_R1_/'
    [ -z "$EXTRA" ] || printf '%s\n' $EXTRA
  } | grep -vx 'SKID_R' | LC_ALL=C sort -u > "$1.raw"
  # a name written out for one robot holds for all four
  { cat "$1.raw"; sed -nE 's/^SKID_R[1234]_(.+)$/\1/p' "$1.raw" | while read -r s; do printf 'SKID_R%s_%s\n' 1 "$s" 2 "$s" 3 "$s" 4 "$s"; done; } |
    LC_ALL=C sort -u > "$1"
  rm -f "$1.raw"
}
if [[ ${1:-} == --check ]]; then
  tmp=$(mktemp); trap 'rm -f "$tmp" "$tmp.raw"' EXIT
  generate "$tmp"
  diff "$repo/$list" "$tmp" > "$tmp.raw" || {
    echo "known_options.txt is not what the sources give (< committed, > sources); run exploration/scripts/run/known_options.sh:" >&2
    cat "$tmp.raw" >&2; exit 1; }
  echo "known_options.txt: $(wc -l < "$repo/$list") names, as the sources give"
else
  generate "$repo/$list"
  echo "$list: $(wc -l < "$repo/$list") names"
fi
