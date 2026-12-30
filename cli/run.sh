#!/usr/bin/env bash
# skid run SCENE [--method NAME] [--stop SECONDS] [--seed N] [NAME=VALUE ...]     run an exploration scene until its stop time
# skid run DATASET [--bag FILE] [--ros2] [NAME:=VALUE ...]        map a recorded dataset with several robots
#
# Exploration
#   SCENE        campus | mine | indoor | tunnel (Gazebo), town | city (HERCULES)
#   --method M   planner of the ground robots: skidpp (default), or one to compare with: mgg | heha | mtare | mui_tare.
#                They need `./skid setup baselines`; which scenes each one takes: exploration/baselines/README.md
#   --stop S     length of the run in simulated seconds (default: SKID_STOP_S of the scene)
#   --seed N     seed of the simulator
#   NAME=VALUE   a setting of the run, for example SKID_MATCHER=inlier; `./skid options` lists them
#   The results are in a new folder of SKID_OUTPUTS (default ~/skid_slam_data/outputs). Ctrl-C ends the run and all it started.
#
# Mapping
#   DATASET      majang | planetary_analog, or your own file in ros1/config/params
#   --bag FILE   play this bag too; without it the nodes wait for the topics
#   NAME:=VALUE  an argument of the launch file, for example rviz:=false (ros1/launch/GUIDE.md)
#
#   --dry-run    print the commands only
#
# Environment
#   SKID_OUTPUTS, SKID_ASSETS_DIR   host folders for the results and for the downloaded files
#   SKID_USER                       your name, when several people share one account: it is part of the container names
#   SKID_IMAGE, SKID_CONTAINER      image and container name
#   SKID_GPUS                       value for `docker run --gpus` when the container is made (default: none, the CPU renders)
set -euo pipefail
source "$skid_root/cli/lib/common.sh"
what=; method=; dry=0; ros2=0; bag=; words=()
while [[ $# -gt 0 ]]; do case "$1" in
  -h|--help) usage "${BASH_SOURCE[0]}"; exit 0 ;;
  --dry-run) dry=1 ;;
  --ros2) ros2=1 ;;
  --bag) [[ -e "${2:-}" ]] || die "run: there is no bag '${2:-}'"; bag=$2; shift ;;
  --method) case "${2:-}" in skidpp|mgg|heha|mtare|mui_tare) method=$2; shift ;; *) die "run: --method is skidpp, mgg, heha, mtare or mui_tare" ;; esac ;;
  --stop|--seed) [[ "${2:-}" =~ ^[0-9]+$ ]] || die "run: $1 needs a whole number"; words+=("${1#--}:=$2"); shift ;;
  SKID_*=*|HERCULES_*=*)
    name=${1%%=*}
    grep -qxF "$name" "$exploration/configs/known_options.txt" || grep -qE "^$name\??=" "$exploration"/configs/*.env ||
      die "run: there is no setting $name (try ./skid options ${name#*_})"
    export "${1?}" ;;
  -*) die "run: unknown option '$1' (./skid help run)" ;;
  [a-z]*:=*) words+=("$1") ;;
  *) [[ -z "$what" ]] || die "run: one scene at a time ($what, $1)"; what=$1 ;;
esac; shift; done
[[ -n "$what" ]] || die "run: which one? Scenes: ${scenes[*]}. Datasets: majang planetary_analog"

run_dataset() {
  local distro=noetic target=mapping play='rosbag play --clock' launch='roslaunch skid_slam run.launch' image arguments line
  if [[ $ros2 == 1 ]]; then distro=humble; target=mapping-ros2; play='ros2 bag play --clock'; launch='ros2 launch skid_slam run.launch.py'; fi
  line="$launch config:=$what ${words[*]:-}"
  if [[ -n "$bag" ]]; then line="$line & sleep 5; $play $(printf %q "/data/$(basename "$bag")"); wait"; fi
  if [[ $in_container == 1 ]]; then die "run: a dataset is mapped in the mapping image: type this on the host"; fi
  image=$(mapping_image $distro)
  [[ " ${words[*]:-}" != *" save_"* ]] || echo "skid: note: what is saved goes with the container. To keep it, use ./skid shell (ros1/launch/GUIDE.md)" >&2
  [[ $dry == 1 ]] || { need_docker; need_image "$image" "$target"; }
  arguments=(--rm --net=host -e "DISPLAY=${DISPLAY:-}" -v /tmp/.X11-unix:/tmp/.X11-unix)
  [[ ! -t 0 || ! -t 1 ]] || arguments+=(-it)
  [[ -z "$bag" ]] || arguments+=(-v "$(dirname "$(realpath "$bag")"):/data:ro")
  run docker run "${arguments[@]}" "$image" bash -ic "$line"
}

run_scene() {
  local image tty=()
  [[ -z "$method" || $method == skidpp ]] || words+=("exploration:=$method")
  if [[ $in_container == 1 ]]; then
    run roslaunch skid_slam run.launch mode:=exploration "config:=$what" "${words[@]}"; return
  fi
  host_folders; image=$(exploration_image)
  if [[ -n "$method" && $method != skidpp ]]; then
    ! is_hercules "$what" || die "run: --method $method runs in the Gazebo scenes only"
    image=$(baselines_image); [[ $dry == 1 ]] || need_image "$image" baselines
  fi
  if [[ $dry == 0 ]]; then   # what is missing is said now, with the command that brings it
    need_docker; need_image "$image" "$what"
    if ! is_hercules "$what"; then
      [[ -s "$SKID_ASSETS_DIR/anymal_d/anymal_d.urdf" ]] || die "the ANYmal D is not in $SKID_ASSETS_DIR. Type: ./skid setup $what"
      [[ $what != mine || -d "$SKID_ASSETS_DIR/gazebo_maps/large_mine_abandoned" ]] || die "the map of the mine is not in $SKID_ASSETS_DIR. Type: ./skid setup mine"
    fi
  fi
  warn_old_image "$image" "$what"
  if is_hercules "$what"; then   # its simulator runs in a container of its own, beside that of the robots
    [[ $dry == 0 ]] || words+=(--dry-run)
    SKID_IMAGE=$image exec bash "$exploration/scripts/run/hercules_host.sh" "$what" "${words[@]}"
  fi
  source "$skid_root/cli/lib/container.sh"; host_names || exit 2
  [[ -z "$method" || $method == skidpp ]] || gazebo_name+=-baselines   # another image, so a container of its own
  start_container "$image"
  [[ ! -t 0 || ! -t 1 ]] || tty=(-it)
  host_settings "$exploration/configs/known_options.txt"   # the settings of the run, not folders and programs of the host
  run docker exec "${tty[@]}" "${pass[@]}" "$gazebo_name" bash -ic "exec roslaunch skid_slam run.launch mode:=exploration config:=$what ${words[*]:-}"
}

if is_scene "$what"; then [[ -z "$bag" && $ros2 == 0 ]] || die "run: --bag and --ros2 belong to a dataset, $what is a scene"; run_scene
elif [[ -f "$skid_root/ros$((ros2 + 1))/config/params/$what.yaml" ]]; then [[ -z "$method" ]] || die "run: --method belongs to a scene, $what is a dataset"; run_dataset
else die "run: unknown scene or dataset '$what'. Scenes: ${scenes[*]}. Datasets: $(basename -a -s .yaml "$skid_root"/ros1/config/params/*.yaml | xargs)"; fi
