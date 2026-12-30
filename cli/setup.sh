#!/usr/bin/env bash
# skid setup [TARGET] [--rebuild] [--dry-run]     build the image and fetch the files that TARGET needs
#
#   campus | indoor | tunnel   exploration image, model and controller of the ANYmal D     (default: campus)
#   mine                       the same, and the map of the mine
#   town | city                exploration image, and the HERCULES simulator. It needs an Epic Games account:
#                              exploration/envs/hercules/sim/README.md, step 1
#   baselines                  the planners to compare with (`skid run --method`), on top of the exploration image
#   mapping | mapping-ros2     the mapping image for ROS 1 or ROS 2, without anything of the exploration
#
# The exploration image takes 1 to 1.5 hours the first time, about 17 GB, and 80 GB of free disk while it is built.
# What is there already is not built or downloaded again.
#
#   --rebuild   build the image even when it exists, for example after a git pull
#   --dry-run   print the commands only
#
# Environment
#   SKID_ASSETS_DIR   folder for the downloaded files (default ~/skid_slam_data/assets)
#   SKID_IMAGE        name of the image; with SKID_PULL=1 it is pulled from its registry instead of built
#   SKID_JOBS         build jobs (default 4)
#   SKID_BUILDER      buildx builder (default: the current one)
set -euo pipefail
source "$skid_root/cli/lib/common.sh"
target=; dry=0; rebuild=0
for a in "$@"; do case "$a" in
  -h|--help) usage "${BASH_SOURCE[0]}"; exit 0 ;;
  --dry-run) dry=1 ;;
  --rebuild) rebuild=1 ;;
  -*) die "setup: unknown option '$a' (./skid help setup)" ;;
  *) [[ -z "$target" ]] || die "setup: one target at a time ($target, $a)"; target=$a ;;
esac; done
target=${target:-campus}
[[ $in_container == 0 ]] || die "setup works on the host, not in the container"

[[ $dry == 1 ]] || need_docker
wanted() { [[ $rebuild == 1 ]] || ! have_image "$1"; }

case "$target" in
  mapping|mapping-ros2)
    distro=noetic; [[ $target == mapping ]] || distro=humble
    ! wanted "$(mapping_image $distro)" || build_mapping_image $distro
    [[ $dry == 1 ]] || echo "Ready. Next: ./skid run majang --bag <bag file>$([[ $distro == noetic ]] || echo ' --ros2')"
    exit 0 ;;
esac
if [[ $target == baselines ]]; then
  [[ $dry == 1 ]] || need_image "$(exploration_image)" campus
  ! wanted "$(baselines_image)" || build_baselines_image
  [[ $dry == 1 ]] || echo "Ready. Next: ./skid run campus --method mgg"
  exit 0
fi
is_scene "$target" || die "setup: unknown target '$target' (${scenes[*]} baselines mapping mapping-ros2)"
host_folders

# The simulator first: when its licence step is missing, that is said before the long build of the other image.
! is_hercules "$target" || run bash "$exploration/envs/hercules/sim/build.sh"
! wanted "$(exploration_image)" || build_exploration_image
if ! is_hercules "$target"; then
  sets=(anymal_d); [[ $target != mine ]] || sets+=(mine)
  for s in "${sets[@]}"; do
    if [[ $dry == 1 ]]; then echo "+ (in a container of the image) bash exploration/scripts/setup/fetch_assets.sh $s"
    else in_stack bash exploration/scripts/setup/fetch_assets.sh "$s"; fi
  done
fi
[[ $dry == 1 ]] || echo "Ready. Next: ./skid run $target"
