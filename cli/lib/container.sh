# The container of the Gazebo runs and of the shell. It goes on living between runs. Sourced, never run.
source "$exploration/scripts/run/host_settings.sh"   # host_names, host_settings, yours

exists() { [[ -n "$(docker ps -aq -f "name=^$1\$")" ]]; }
is_running() { [[ -n "$(docker ps -q -f "name=^$1\$")" ]]; }

# start_container IMAGE: makes or starts $gazebo_name. Needs host_folders and host_names before it.
start_container() {
  local image=$1 name=$gazebo_name owner=0 arguments
  if exists "$name"; then
    # On a machine with several people the container of somebody else is neither entered nor removed.
    yours "$name" || owner=$?
    [[ $owner != 1 ]] || die "the container $name belongs to somebody else ($(docker inspect -f '{{index .Config.Labels "skid.user"}}' "$name")). Set SKID_USER=<your name> first"
    [[ "$(docker inspect -f '{{.Image}}' "$name" 2> /dev/null)" == "$(docker image inspect -f '{{.Id}}' "$image" 2> /dev/null)" ]] ||
      echo "NOTICE: the container $name was made from another image than $image. If it is yours and nothing runs in it: docker rm -f $name, then this command again" >&2
    is_running "$name" || run docker start "$name"
    return
  fi
  arguments=(-d --name "$name" --label "skid.user=$SKID_USER" --init --shm-size 2g -e "TZ=$(time_zone)")
  run mkdir -p "$SKID_OUTPUTS" "$SKID_ASSETS_DIR"
  arguments+=(-v "$(realpath -m "$SKID_OUTPUTS"):/skidpp_outputs" -v "$(realpath -m "$SKID_ASSETS_DIR"):/opt/skid_assets")
  [[ -z "${SKID_GPUS:-}" ]] || arguments+=(--gpus "$SKID_GPUS")
  run docker run "${arguments[@]}" "$image"
}
