#!/usr/bin/env bash
# One step from a clone to a shell where the run command works. Builds the image when it is missing, then starts it.
#
#   bash docker/run.sh                  mapping, ROS 1 (default): image skid-slam:noetic
#   bash docker/run.sh --ros2           mapping, ROS 2: image skid-slam:humble
#   bash docker/run.sh --exploration    SKiD-SLAM++ exploration (ROS 1 only): image skid-slam:exploration
#   bash docker/run.sh SCENE [stop:=1000 seed:=1 ...]   the same image, then starts the run of that scene: campus | mine | indoor | tunnel | town | city
#                  town and city: starts their simulator (HERCULES) too and ends it with the run
#                  settings given before the command go into the run: SKID_MATCHER=inlier SKID_INTRA_DESCRIPTOR=inlier bash docker/run.sh campus
#
# Then, in the shell it opens:
#   mapping       roslaunch skid_slam run.launch config:=majang          (ROS 2: ros2 launch skid_slam run.launch.py ...)
#   exploration   roslaunch skid_slam run.launch mode:=exploration config:=campus
#
# Mapping never fetches or builds anything of exploration: only the five mapping submodules (a plain
# `git submodule update --init`; exploration's are `update = none` in .gitmodules) and docker/Dockerfile.<distro>,
# whose context leaves exploration/ out (.dockerignore).
# Exploration builds exploration/docker/Dockerfile.noetic from the commit that is checked out here (git bundle of
# HEAD, so uncommitted changes are NOT in the image): about 17 GB, 1 to 1.5 hours the first time, 80 GB of free disk, needs network.
#
# Options
#   --build-only   build (or pull) the image, do not start a container
#   --rebuild      build even when the image exists
#   --dry-run      print the commands instead of running them
#   -- ARGS        further arguments for `docker run`
# Environment
#   SKID_IMAGE     image name (default skid-slam:noetic | skid-slam:humble | skid-slam:exploration); when it names an
#                  image in a registry and SKID_PULL=1, it is pulled instead of built
#   SKID_DATA      mapping: folder with your bags, mounted at /data
#   SKID_OUTPUTS   exploration: host folder for the run directories (default: the docker volume skid-exploration-outputs-<SKID_USER>)
#   SKID_ASSETS_DIR  exploration: host folder for the files that are not in the repository (mine, ANYmal D), mounted at
#                  /opt/skid_assets; exploration/scripts/fetch_assets.sh fills it (default: none; campus, mine, indoor and tunnel need the ANYmal D from it, town and city nothing)
#   SKID_USER      exploration: who you are (default: your user number); it is in the default names of the containers and the volume. People
#                  who share one account set it, each to their own name
#   SKID_CONTAINER exploration: name of the container (default skid-exploration-<SKID_USER>; town and city: <SKID_CONTAINER>-hercules)
#   SKID_JOBS      exploration: parallel build jobs per stage (default 4)
#   SKID_GPUS      exploration: value for `docker run --gpus` (default: none, CPU rendering)
#   SKID_BUILDER   buildx builder for the exploration build (default: the current one)
set -euo pipefail

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
mode=mapping; distro=noetic; build_only=0; rebuild=0; dry=0; extra=(); scene=; words=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --exploration) mode=exploration ;;
    --mapping) mode=mapping ;;
    --ros2) distro=humble ;;
    --build-only) build_only=1 ;;
    --rebuild) rebuild=1 ;;
    --dry-run) dry=1 ;;
    --) shift; extra=("$@"); break ;;
    -h|--help) sed -n '2,/^set -euo/p' "${BASH_SOURCE[0]}" | sed '$d; s/^# \{0,1\}//'; exit 0 ;;
    campus|mine|indoor|tunnel|town|city|campus_basic|campus_flow) mode=exploration; scene=$1 ;;   # a scene implies --exploration
    [a-z]*:=*) words+=("$1") ;;
    *) echo "docker/run.sh: unknown argument '$1' (scenes: campus, mine, indoor, tunnel, town, city; options: --exploration, --ros2, --build-only, --rebuild, --dry-run)" >&2; exit 2 ;;
  esac
  shift
done
if [[ $mode == exploration && $distro != noetic ]]; then
  echo "docker/run.sh: exploration is ROS 1 only for now (drop --ros2)" >&2; exit 2
fi
hercules=; case "$scene" in town|city) hercules=$repo/exploration/scripts/run_hercules_host.sh ;; esac   # the simulator has an image of its own
command -v docker >/dev/null || { echo "docker/run.sh: docker is not installed" >&2; exit 2; }

run() { printf '+ '; printf '%q ' "$@"; echo; [[ $dry == 1 ]] || "$@"; }
have_image() { docker image inspect "$1" >/dev/null 2>&1; }

if [[ $mode == mapping ]]; then
  image=${SKID_IMAGE:-skid-slam:$distro}
  if [[ $rebuild == 1 ]] || ! have_image "$image"; then
    if [[ ${SKID_PULL:-0} == 1 ]]; then
      run docker pull "$image"
    else
      # Mapping submodules only: exploration's are `update = none` and stay untouched.
      run git -C "$repo" submodule update --init
      run docker build -f "$repo/docker/Dockerfile.$distro" -t "$image" "$repo"
    fi
  fi
  [[ $build_only == 1 ]] && exit 0
  args=(-it --rm --net=host -e "DISPLAY=${DISPLAY:-}" -v /tmp/.X11-unix:/tmp/.X11-unix)
  [[ -n "${SKID_DATA:-}" ]] && args+=(-v "$SKID_DATA:/data")
  echo "Inside: roslaunch skid_slam run.launch config:=majang   (ROS 2: ros2 launch skid_slam run.launch.py config:=majang)"
  [[ -z "${SKID_DATA:-}" ]] && echo "No bags mounted: set SKID_DATA=/path/to/bags to have them at /data."
  run docker run "${args[@]}" "${extra[@]}" "$image"
  exit 0
fi

# ---- exploration ----
image=${SKID_IMAGE:-skid-slam:exploration}
source "$repo/exploration/scripts/run/host_settings.sh"; host_names || exit 2; name=$gazebo_name
jobs=${SKID_JOBS:-4}
# What the simulator lacks is said before an image is built for an hour and a half.
[[ -z "$hercules" || $build_only == 1 ]] || bash "$hercules" "$scene" --before-image "${words[@]}" || exit $?
if [[ $rebuild == 1 ]] || ! have_image "$image"; then
  if [[ ${SKID_PULL:-0} == 1 ]]; then
    run docker pull "$image"
  else
    docker buildx version >/dev/null 2>&1 || { echo "docker/run.sh: the exploration image needs BuildKit (docker buildx)" >&2; exit 2; }
    [[ -z "$(git -C "$repo" status --porcelain --untracked-files=no)" ]] ||
      echo "docker/run.sh: note: uncommitted changes are not part of the image (it is built from HEAD $(git -C "$repo" rev-parse --short HEAD))" >&2
    # The image gets a user with your number. A group number below 1000 (100 = users) is taken in it: the group is then numbered as the user.
    [[ $(id -u) != 0 ]] || { echo "docker/run.sh: build the exploration image as a normal user (in the docker group), not as root: its user gets your number" >&2; exit 2; }
    gid=$(id -g); [[ $gid -ge 1000 ]] || gid=$(id -u)
    ctx="$repo/docker/.exploration_context"
    run mkdir -p "$ctx"
    # The source of the image: this checkout's HEAD, as a git bundle (works for unpushed commits and worktrees).
    run git -C "$repo" bundle create "$ctx/skid-slam.bundle" HEAD
    builder=(); [[ -n "${SKID_BUILDER:-}" ]] && builder=(--builder "$SKID_BUILDER")
    pydeps=(); [[ -n "${SKID_KISS_PYDEPS:-}" ]] && pydeps=(--build-arg "KISS_PYDEPS=$SKID_KISS_PYDEPS")
    # Stage by stage, so that at most SKID_JOBS build jobs run at a time (BuildKit would build the stages in
    # parallel). Each stage stays in the build cache; the last line builds the image from them.
    for target in src tbai pyenvs kisspy assets wsprep env ws; do
      run docker buildx build "${builder[@]}" -f "$repo/exploration/docker/Dockerfile.noetic" --target "$target" \
        --build-arg "JOBS=$jobs" --build-arg "HOST_UID=$(id -u)" --build-arg "HOST_GID=$gid" "${pydeps[@]}" "$ctx"
    done
    run docker buildx build "${builder[@]}" -f "$repo/exploration/docker/Dockerfile.noetic" --target exploration \
      --build-arg "JOBS=$jobs" --build-arg "HOST_UID=$(id -u)" --build-arg "HOST_GID=$gid" "${pydeps[@]}" --label "skid.commit=$(git -C "$repo" rev-parse HEAD)" --load -t "$image" "$ctx"
    run rm -rf "$ctx"
  fi
fi
[[ $build_only == 1 ]] && exit 0

# After a git pull the image and the container are still the old ones: say so, a newer scene or setting is not in them.
head=$(git -C "$repo" rev-parse HEAD 2>/dev/null || true); built=$(docker image inspect -f '{{index .Config.Labels "skid.commit"}}' "$image" 2>/dev/null || true)
# Only when it matters: a page, a test, a file that is read on the host, or one of another scene alone is no reason to build again.
matters() {   # the changed files between the image's commit and this folder that the run of $scene reads in the image; everything when that cannot be told
  git -C "$repo" cat-file -e "$built^{commit}" 2>/dev/null || { echo "(unknown)"; return; }
  git -C "$repo" diff --name-only "$built" "$head" | while IFS= read -r f; do
    case "$f" in
      *.md|LICENSE|CITATION.cff|.git*|docs/*|assets/*|docker/*|ros2/*|exploration/docs/*|exploration/envs/hercules/sim/*|*/test/*|*/test_*|exploration/configs/known_options.txt) continue ;;
      exploration/scripts/run_hercules_host.sh|exploration/scripts/run/host_settings.sh) continue ;;
      exploration/envs/hercules/*) [[ -z "$scene" || "$scene" == town || "$scene" == city ]] || continue ;;
      exploration/configs/*.env) s=$(basename "$f" .env); [[ -z "$scene" || "$s" == "$scene" || "$s" == flow || "$s" == skidpp ]] || continue ;;
    esac
    echo "$f"
  done
}
if [[ $dry == 0 || -n "$built" ]] && have_image "$image" && [[ "$built" != "$head" ]] && files=$(matters) && [[ -n "$files" ]]; then
  if ! grep -qv '^exploration/docker/' <<< "$files"; then   # the build recipe alone: often the same content, and it cannot be told from here
    echo "NOTE: only the recipe of the image changed since $image was built. It goes on being used; build again (bash docker/run.sh --exploration --rebuild) if something is said to be missing in it" >&2
  else
  [[ "$files" == "(unknown)" ]] || echo "NOTICE: changed since the image was built: $(head -3 <<< "$files" | xargs)$(n=$(wc -l <<< "$files"); [ "$n" -le 3 ] || echo " and $((n - 3)) more")" >&2
  echo "NOTICE: the image $image was built from ${built:-an earlier version (it does not name its commit)}, this folder is at ${head:0:12}. For this version:" >&2
  echo "        bash docker/run.sh --exploration --rebuild     (your folders stay; SKID_OUTPUTS and SKID_ASSETS_DIR must be set as before)" >&2
  fi
fi
if [[ -n "$hercules" ]]; then
  opt=(); [[ $dry == 1 ]] && opt=(--dry-run)
  SKID_IMAGE=$image exec bash "$hercules" "$scene" "${opt[@]}" "${words[@]}"
fi
# On a machine with several people: the container of somebody else is neither entered nor removed.
if [[ -n "$(docker ps -aq -f "name=^${name}\$")" ]]; then who=0; yours "$name" || who=$?
  if [[ $who == 1 ]]; then echo "docker/run.sh: the container $name belongs to somebody else ($(docker inspect -f '{{index .Config.Labels "skid.user"}}' "$name")). Set SKID_USER=<your name> first (exploration/docs/GUIDE_run_all.md, several people)" >&2; exit 2; fi
fi
if [[ -n "$(docker ps -aq -f "name=^${name}\$")" && "$(docker inspect -f '{{.Image}}' "$name" 2>/dev/null)" != "$(docker image inspect -f '{{.Id}}' "$image" 2>/dev/null)" ]]; then
  echo "NOTICE: the container $name was made from another image than $image. If it is yours and nothing runs in it: docker rm -f $name, then this command again" >&2
fi
if [[ -n "$(docker ps -aq -f "name=^${name}\$")" ]]; then
  [[ -n "$(docker ps -q -f "name=^${name}\$")" ]] || run docker start "$name"
else
  args=(-d --name "$name" --label "skid.user=$SKID_USER" --init --shm-size 2g -e TZ="${TZ:-Asia/Seoul}")
  if [[ -n "${SKID_OUTPUTS:-}" ]]; then run mkdir -p "$SKID_OUTPUTS"; args+=(-v "$SKID_OUTPUTS:/skidpp_outputs"); else args+=(-v "$outputs_volume:/skidpp_outputs"); fi
  [[ -n "${SKID_ASSETS_DIR:-}" ]] && { run mkdir -p "$SKID_ASSETS_DIR"; args+=(-v "$(realpath -m "$SKID_ASSETS_DIR"):/opt/skid_assets"); }
  [[ -n "${SKID_GPUS:-}" ]] && args+=(--gpus "$SKID_GPUS")
  # The folders of a new container come from this shell: name the ones that are not set, files of an earlier container would seem gone.
  [[ -n "${SKID_OUTPUTS:-}" ]] || echo "NOTICE: SKID_OUTPUTS is not set: results go to the docker volume $outputs_volume, not to a folder" >&2
  [[ -n "${SKID_ASSETS_DIR:-}" ]] || echo "NOTICE: SKID_ASSETS_DIR is not set: the new container has no files of the ANYmal D, which every Gazebo scene needs, and none of the mine (exploration/docs/GUIDE_run_all.md, step 1)" >&2
  run docker run "${args[@]}" "${extra[@]}" "$image"
fi
if [[ -n "$scene" ]]; then
  tty=(); [[ -t 0 && -t 1 ]] && tty=(-it)
  # settings of the run given on the host (SKID_MATCHER=inlier bash docker/run.sh campus) go into it; folders and programs of the host do not
  host_settings "$repo/exploration/configs/known_options.txt"
  run docker exec "${tty[@]}" "${pass[@]}" "$name" bash -ic "exec roslaunch skid_slam run.launch mode:=exploration config:=$scene ${words[*]:-}"
  exit $?
fi
cat <<MSG
Container $name is running (image $image). Inside it:
  roslaunch skid_slam run.launch mode:=exploration config:=campus
Run directories: /skidpp_outputs (${SKID_OUTPUTS:-docker volume $outputs_volume}). When it is yours and you are done: docker rm -f $name
MSG
# -i: an interactive shell reads ~/.bashrc, which sources the built workspace.
if [[ -t 0 && -t 1 ]]; then run docker exec -it "$name" bash -i; else echo "Open a shell: docker exec -it $name bash"; fi
