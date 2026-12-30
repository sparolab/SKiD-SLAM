# Shared by the commands of `skid`; sourced, never run.
scenes=(campus mine indoor tunnel town city)
exploration=$skid_root/exploration
in_container=0; [[ ! -d /skidpp_ws/devel ]] || in_container=1

die() { echo "skid: $*" >&2; exit 2; }

# usage FILE: the comment block at the head of a command, which is its help text.
usage() { sed -n '2,/^[^#]/p' "$1" | sed -n 's/^# \{0,1\}//p'; }

is_scene() { local s; for s in "${scenes[@]}"; do [[ $s != "$1" ]] || return 0; done; return 1; }
is_hercules() { [[ $1 == town || $1 == city ]]; }   # scenes of the HERCULES simulator, which has an image of its own

# Folders on the host. Both can be set beforehand; without that they lie in one folder of the home directory.
host_folders() {
  export SKID_OUTPUTS=${SKID_OUTPUTS:-$HOME/skid_slam_data/outputs}
  export SKID_ASSETS_DIR=${SKID_ASSETS_DIR:-$HOME/skid_slam_data/assets}
}

need_docker() {
  command -v docker > /dev/null || die "Docker is not installed (exploration/docs/GUIDE_install.md)"
  docker info > /dev/null 2>&1 || die "Docker does not answer this user: start its service, or join the group docker"
}

exploration_image() { echo "${SKID_IMAGE:-skid-slam:exploration}"; }
have_image() { docker image inspect "$1" > /dev/null 2>&1; }

show() { printf '+ '; printf '%q ' "$@"; echo; }
run() { show "$@"; [[ ${dry:-0} == 1 ]] || "$@"; }

# in_stack COMMAND...: one command in the built workspace. Here when this is the container, else in a container that is
# made for it from the exploration image, with the two host folders mounted, and removed afterwards.
in_stack() {
  if [[ $in_container == 1 ]]; then "$@"; return; fi
  local tty=(); [[ ! -t 0 || ! -t 1 ]] || tty=(-it)
  have_image "$(exploration_image)" || die "there is no image $(exploration_image) yet. Type: ./skid setup campus"
  mkdir -p "$SKID_OUTPUTS" "$SKID_ASSETS_DIR"
  # bash -i reads ~/.bashrc, which sources the workspace.
  docker run --rm --init "${tty[@]}" -v "$(realpath "$SKID_OUTPUTS"):/skidpp_outputs" \
    -v "$(realpath "$SKID_ASSETS_DIR"):/opt/skid_assets" "$(exploration_image)" bash -ic 'exec "$@"' skid "$@"
}

# run_folder [RUN]: the run as a path inside the container. RUN is a folder, or its name in the output folder; without it the newest run.
run_folder() {
  local r=${1:-}
  if [[ -z "$r" ]]; then
    in_stack bash -c 'f=$(ls -t "${SKID_OUTPUTS:-/skidpp_outputs}"/LAST_RUN* 2> /dev/null | head -1); [ -z "$f" ] || cat "$f"' | tr -d '\r' | tail -1
  elif [[ $in_container == 1 ]]; then echo "$r"
  elif [[ -d "$r" ]]; then
    local full base; full=$(realpath "$r"); base=$(realpath -m "$SKID_OUTPUTS")
    [[ $full == "$base"/* ]] || die "$r is not in the output folder $base (set SKID_OUTPUTS to the folder that holds it)"
    echo "/skidpp_outputs/${full#"$base"/}"
  else echo "/skidpp_outputs/$r"; fi
}
