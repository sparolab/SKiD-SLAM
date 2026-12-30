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
kind=exploration; dry=0
for a in "$@"; do case "$a" in
  -h|--help) usage "${BASH_SOURCE[0]}"; exit 0 ;;
  --dry-run) dry=1 ;;
  exploration|mapping|mapping-ros2) kind=$a ;;
  *) die "shell: unknown argument '$a' (./skid help shell)" ;;
esac; done
[[ $in_container == 0 ]] || die "this is the container's shell already"
[[ $dry == 1 ]] || need_docker
if [[ $kind != exploration ]]; then
  distro=noetic; [[ $kind == mapping ]] || distro=humble
  image=$(mapping_image $distro); [[ $dry == 1 ]] || need_image "$image" "$kind"
  arguments=(-it --rm --net=host -e "DISPLAY=${DISPLAY:-}" -v /tmp/.X11-unix:/tmp/.X11-unix)
  if [[ -n "${SKID_DATA:-}" ]]; then arguments+=(-v "$SKID_DATA:/data"); else echo "No bags mounted: set SKID_DATA=/path/to/bags to have them at /data."; fi
  run docker run "${arguments[@]}" "$image"
  exit
fi

source "$skid_root/cli/lib/container.sh"
host_folders; host_names || exit 2
image=$(exploration_image); [[ $dry == 1 ]] || need_image "$image" campus
warn_old_image "$image" ''; start_container "$image"
echo "Container $gazebo_name. Results: /skidpp_outputs = $SKID_OUTPUTS. To remove the container when you are done: docker rm -f $gazebo_name"
# bash -i reads ~/.bashrc, which sources the built workspace.
if [[ -t 0 && -t 1 ]]; then run docker exec -it "$gazebo_name" bash -i; else echo "Open a shell: docker exec -it $gazebo_name bash"; fi
