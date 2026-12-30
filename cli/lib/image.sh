# The Docker images: names, builds, and whether an image is still the one of this checkout. Sourced, never run.

mapping_image() { echo "${SKID_IMAGE:-skid-slam:$1}"; }   # $1: noetic | humble
exploration_image() { echo "${SKID_IMAGE:-skid-slam:exploration}"; }
baselines_image() { echo "$(exploration_image)-baselines"; }   # the exploration image and the planners of exploration/baselines
have_image() { docker image inspect "$1" > /dev/null 2>&1; }
need_image() { have_image "$1" || die "there is no image $1 yet. Type: ./skid setup $2"; }

pull_instead() { [[ ${SKID_PULL:-0} == 1 ]] && run docker pull "$1"; }   # SKID_PULL=1: SKID_IMAGE names an image of a registry

build_mapping_image() {   # $1: noetic | humble
  local image; image=$(mapping_image "$1")
  ! pull_instead "$image" || return 0
  run git -C "$skid_root" submodule update --init   # the submodules of the mapping only: those of the exploration are `update = none`
  run docker build -f "$skid_root/docker/Dockerfile.$1" -t "$image" "$skid_root"
}

build_exploration_image() {
  local image gid context target; image=$(exploration_image)
  ! pull_instead "$image" || return 0
  docker buildx version > /dev/null 2>&1 || die "the exploration image needs BuildKit (docker buildx)"
  [[ -z "$(git -C "$skid_root" status --porcelain --untracked-files=no)" ]] ||
    echo "skid: note: uncommitted changes are not part of the image (it is built from HEAD $(git -C "$skid_root" rev-parse --short HEAD))" >&2
  # The image gets a user with your number, so that the results belong to you. A group number below 1000 is taken in it.
  [[ $(id -u) != 0 ]] || die "build the exploration image as a normal user (in the group docker), not as root: its user gets your number"
  gid=$(id -g); [[ $gid -ge 1000 ]] || gid=$(id -u)
  # The source of the image is HEAD of this checkout as a git bundle: that works for unpushed commits and for worktrees too.
  context=$skid_root/docker/.exploration_context
  run mkdir -p "$context"
  run git -C "$skid_root" bundle create "$context/skid-slam.bundle" HEAD
  local builder=(); [[ -z "${SKID_BUILDER:-}" ]] || builder=(--builder "$SKID_BUILDER")
  local arguments=(--build-arg "JOBS=${SKID_JOBS:-4}" --build-arg "HOST_UID=$(id -u)" --build-arg "HOST_GID=$gid")
  [[ -z "${SKID_KISS_PYDEPS:-}" ]] || arguments+=(--build-arg "KISS_PYDEPS=$SKID_KISS_PYDEPS")
  local build=(docker buildx build "${builder[@]}" -f "$skid_root/exploration/docker/Dockerfile.noetic")
  # One stage after the other: BuildKit alone would build them side by side, each with SKID_JOBS jobs. Every stage stays in the
  # build cache, and the last line makes the image from them.
  for target in src tbai pyenvs kisspy assets wsprep env ws; do run "${build[@]}" --target "$target" "${arguments[@]}" "$context"; done
  run "${build[@]}" --target exploration "${arguments[@]}" --label "skid.commit=$(git -C "$skid_root" rev-parse HEAD)" --load -t "$image" "$context"
  run rm -rf "$context"
}

build_baselines_image() {   # on top of the exploration image; no files of this folder are sent to the build
  run docker build -f "$skid_root/exploration/docker/Dockerfile.baselines" --build-arg "BASE=$(exploration_image)" --build-arg "JOBS=${SKID_JOBS:-4}" \
    --build-arg "RUN_AS=$(id -u)" --label "skid.commit=$(docker image inspect -f '{{index .Config.Labels "skid.commit"}}' "$(exploration_image)" 2> /dev/null || true)" \
    -t "$(baselines_image)" "$skid_root/exploration/docker"
}

# changed_for SCENE COMMIT: the files changed since COMMIT that a run of SCENE reads in the image. Pages, tests, files read
# on the host and files of other scenes are no reason to build again.
changed_for() {
  local scene=$1 file profile
  git -C "$skid_root" cat-file -e "$2^{commit}" 2> /dev/null || { echo "(unknown)"; return; }
  git -C "$skid_root" diff --name-only "$2" HEAD | while IFS= read -r file; do
    case "$file" in
      *.md|LICENSE|NOTICE|CITATION.cff|.git*|docs/*|assets/*|docker/*|skid|cli/*|ros2/*|exploration/ros2/*) continue ;;
      exploration/docs/*|exploration/envs/hercules/sim/*|*/test/*|*/test_*|exploration/configs/known_options.txt) continue ;;
      exploration/scripts/run/hercules_host.sh|exploration/scripts/run/host_settings.sh) continue ;;
      exploration/envs/hercules/*) [[ -z "$scene" ]] || is_hercules "$scene" || continue ;;
      exploration/configs/*.env)
        profile=$(basename "$file" .env)
        [[ -z "$scene" || $profile == "$scene" || $profile == flow || $profile == skidpp ]] || continue ;;
    esac
    echo "$file"
  done
}

# After a git pull the image is still the old one: say so when it matters for this scene.
warn_old_image() {
  local image=$1 scene=$2 built head files count
  built=$(docker image inspect -f '{{index .Config.Labels "skid.commit"}}' "$image" 2> /dev/null || true)
  head=$(git -C "$skid_root" rev-parse HEAD 2> /dev/null || true)
  [[ "$built" != "$head" ]] || return 0
  files=$(changed_for "$scene" "$built"); [[ -n "$files" ]] || return 0
  if ! grep -qv '^exploration/docker/' <<< "$files"; then
    echo "NOTE: only the recipe of the image $image changed since it was built. Build again (./skid setup --rebuild) if something is said to be missing in it" >&2
    return
  fi
  if [[ "$files" != "(unknown)" ]]; then
    count=$(wc -l <<< "$files")
    echo "NOTICE: changed since the image was built: $(head -3 <<< "$files" | xargs)$([[ $count -le 3 ]] || echo " and $((count - 3)) more")" >&2
  fi
  echo "NOTICE: the image $image was built from ${built:-a version that it does not name}, this folder is at ${head:0:12}. For this version: ./skid setup --rebuild" >&2
}
