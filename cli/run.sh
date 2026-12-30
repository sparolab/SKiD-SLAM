#!/usr/bin/env bash
# skid run SCENE [--stop SECONDS] [--seed N] [NAME=VALUE ...] [--dry-run]     run a scene until its stop time
#
#   SCENE        campus | mine | indoor | tunnel (Gazebo), town | city (HERCULES)
#   --stop S     length of the run in simulated seconds (default: SKID_STOP_S of the scene)
#   --seed N     seed of the simulator
#   NAME=VALUE   a setting of the run, for example SKID_MATCHER=inlier; `./skid options` lists them
#   --dry-run    print the commands only
#
# The results are in a new folder of SKID_OUTPUTS (default ~/skid_slam_data/outputs). Ctrl-C ends the run and everything it started.
#
# Environment
#   SKID_OUTPUTS, SKID_ASSETS_DIR   host folders for the results and for the downloaded files
#   SKID_USER                       your name, when several people share one account; it is part of the container names
#   SKID_IMAGE, SKID_CONTAINER      image and container name
#   SKID_GPUS                       value for `docker run --gpus` (default: none, the CPU renders)
set -euo pipefail
source "$skid_root/cli/lib/common.sh"
scene=; dry=0; words=(); flags=()
while [[ $# -gt 0 ]]; do case "$1" in
  -h|--help) usage "${BASH_SOURCE[0]}"; exit 0 ;;
  --dry-run) dry=1; flags+=(--dry-run) ;;
  --stop|--seed) [[ "${2:-}" =~ ^[0-9]+$ ]] || die "run: $1 needs a whole number"; words+=("${1#--}:=$2"); shift ;;
  --stop=*|--seed=*) a=${1#--}; [[ "${a#*=}" =~ ^[0-9]+$ ]] || die "run: --${a%%=*} needs a whole number"; words+=("${a%%=*}:=${a#*=}") ;;
  SKID_*=*|HERCULES_*=*)
    name=${1%%=*}
    grep -qxF "$name" "$exploration/configs/known_options.txt" || grep -qE "^$name\??=" "$exploration"/configs/*.env ||
      die "run: there is no setting $name (./skid options ${name#*_})"
    export "${1?}" ;;
  -*) die "run: unknown option '$1' (./skid help run)" ;;
  [a-z]*:=*) words+=("$1") ;;
  *) [[ -z "$scene" ]] || die "run: one scene at a time ($scene, $1)"; scene=$1 ;;
esac; shift; done
[[ -n "$scene" ]] || die "run: which scene? ${scenes[*]}"
is_scene "$scene" || die "run: unknown scene '$scene' (${scenes[*]})"

if [[ $in_container == 1 ]]; then
  run exec roslaunch skid_slam run.launch mode:=exploration "config:=$scene" "${words[@]}"
  exit 0
fi

host_folders
if [[ $dry == 0 ]]; then   # what is missing is said now, with the command that brings it, and not after a long build
  need_docker
  have_image "$(exploration_image)" || die "there is no image $(exploration_image) yet. Type: ./skid setup $scene"
  if ! is_hercules "$scene"; then
    [[ -s "$SKID_ASSETS_DIR/anymal_d/anymal_d.urdf" ]] || die "the ANYmal D is not in $SKID_ASSETS_DIR. Type: ./skid setup $scene"
    [[ $scene != mine || -d "$SKID_ASSETS_DIR/gazebo_maps/large_mine_abandoned" ]] || die "the map of the mine is not in $SKID_ASSETS_DIR. Type: ./skid setup mine"
  fi
fi
exec bash "$skid_root/docker/run.sh" "$scene" "${words[@]}" "${flags[@]}"
