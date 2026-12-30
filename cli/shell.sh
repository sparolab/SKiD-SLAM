#!/usr/bin/env bash
# skid shell [exploration | mapping | mapping-ros2] [--dry-run]     open a shell in a container (default: exploration)
#
#   exploration    the container of the Gazebo runs, with the built workspace; `skid-build-ws` in it builds a changed package
#   mapping        ROS 1 with the mapping package:  roslaunch skid_slam run.launch config:=majang
#   mapping-ros2   ROS 2 with the mapping package:  ros2 launch skid_slam run.launch.py config:=majang
#
# Environment: SKID_DATA=<folder with your bags>, mounted at /data in the mapping containers
set -euo pipefail
source "$skid_root/cli/lib/common.sh"
kind=exploration; flags=()
for a in "$@"; do case "$a" in
  -h|--help) usage "${BASH_SOURCE[0]}"; exit 0 ;;
  --dry-run) flags+=(--dry-run) ;;
  exploration|mapping|mapping-ros2) kind=$a ;;
  *) die "shell: unknown argument '$a' (./skid help shell)" ;;
esac; done
[[ $in_container == 0 ]] || die "this is the container's shell already"
case "$kind" in
  mapping) exec bash "$skid_root/docker/run.sh" "${flags[@]}" ;;
  mapping-ros2) exec bash "$skid_root/docker/run.sh" --ros2 "${flags[@]}" ;;
esac
host_folders
exec bash "$skid_root/docker/run.sh" --exploration "${flags[@]}"
