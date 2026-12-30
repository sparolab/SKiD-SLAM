#!/usr/bin/env bash
# Start a run of a Gazebo scene from its run profile, inside the ROS 1 Noetic image.
#   run_profile.sh [name] [stop] [seed] [profile] [method overlay]
# Without a seed (or with an empty one) run_scene.sh keeps its own default.
# The settings come from the run profile exploration/configs/<profile>.env
# (default campus; a path to such a file also works). This script adds only what
# belongs to the machine and the command: paths, dependency checks, stop, seed.
set -euo pipefail

name=${1:-run}
stop=${2:-1000}
seed=${3:-}
profile=${4:-campus}
[[ "$profile" != campus_flow ]] || { echo "run_profile: campus_flow is now called campus" >&2; profile=campus; }

exploration=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
repo=$(dirname "$exploration")

kiss_root=${KISS_IMU_ROOT:-$repo/thirdparty/KISS-IMU}
kiss_py=${SKID_KISSIMU_PYTHONPATH:-$kiss_root/.pydeps38}
tbai_env=${SKIDPP_TBAI_ENV:-${SKID_TBAI_ENV:-/tmp/tbai_env}}
ws=${SKID_WS:-/skidpp_ws}
outputs=${SKID_OUTPUTS:-/skidpp_outputs}

# One line: what is missing, then how to get it.
die() { echo "run_profile: $*" >&2; exit 2; }
# shellcheck source=load_profile.sh
source "$exploration/scripts/run/load_profile.sh"
profile_file=$profile
[[ -f "$profile_file" ]] || profile_file="$exploration/configs/$profile.env"
! grep -qs '^SKID_SIMULATOR=hercules$' "$profile_file" || die "$profile runs in the HERCULES simulator, not here. On the host: ./skid run $profile"
[[ -f "$profile_file" ]] || die "no scene '$profile'. Scenes: campus, mine, indoor, tunnel, town, city (profiles: $exploration/configs)"

# a method overlay (exploration:=<method> in a scene without a profile of its own for the method): baselines/methods/<name>.env
overlay=${5:-}
if [[ -n "$overlay" ]]; then
  [[ "$overlay" =~ ^[a-z_]+$ && -f "$exploration/baselines/methods/$overlay.env" ]] || die "no method overlay '$overlay' ($exploration/baselines/methods)"
  overlay="$exploration/baselines/methods/$overlay.env"
fi
[[ "$stop" =~ ^[0-9]+$ ]] || die "stop must be an integer"
[[ -z "$seed" || "$seed" =~ ^[0-9]+$ ]] || die "seed must be an integer"
want_kiss=d76083be402f817951c57f57711e64ee39bbc7b5
# Only verify the submodule's commit, never initialize it here: .git may be mounted read-only in a container.
kiss_checkout="$repo/thirdparty/KISS-IMU"
# KISS_IMU_ROOT elsewhere (the exploration image has its own clone at /opt/kiss): the pin is checked on the
# KISS-IMU the run uses (its git HEAD, or the .skid_commit file the image build leaves there), and the checkout's
# submodule is not needed.
[[ "$(readlink -f "$kiss_root")" == "$(readlink -f "$kiss_checkout")" ]] || kiss_checkout=$kiss_root
sub="Setup: git submodule update --init --checkout thirdparty/KISS-IMU (in $repo)"
[[ -e "$kiss_checkout/.git" || -f "$kiss_checkout/.skid_commit" ]] || die "KISS-IMU submodule is not initialized: $kiss_checkout. $sub"
[[ "$(git -C "$kiss_checkout" rev-parse HEAD 2>/dev/null || cat "$kiss_checkout/.skid_commit" 2>/dev/null)" == "$want_kiss" ]] || die "KISS-IMU is not pinned to $want_kiss. $sub"

[[ -f "$ws/devel/setup.bash" ]] || die "exploration workspace is not built: $ws (SKID_WS). Setup, inside the exploration image (./skid shell): SKIDPP_FETCH_ASSETS=0 SKIDPP_WS=$ws bash $exploration/scripts/setup/setup_workspace.sh --env campus-ros1 && (cd $ws && catkin build -j4 -p2)"
[[ -f "$kiss_root/configs/sim/mid360.yaml" ]] || die "missing KISS-IMU Mid-360 config: $kiss_root (KISS_IMU_ROOT). $sub"
[[ -f "$kiss_root/kiss_imu_ros1/scripts/kiss_imu_node.py" ]] || die "missing KISS-IMU ROS wrapper: $kiss_root (KISS_IMU_ROOT). $sub"
# These have no stand-alone setup script: the exploration image builds them (./skid setup).
[[ -d "$kiss_py" ]] || die "missing KISS-IMU Python deps: $kiss_py. Setup: ./skid setup (the image has them at /opt/kiss_pydeps38), or pip install --no-deps --target <dir> -r exploration/docker/kiss_pydeps38.txt and set SKID_KISSIMU_PYTHONPATH=<dir>"
[[ -d "$tbai_env" ]] || die "missing TBAI environment: $tbai_env. Setup: ./skid setup (the image has it at /opt/tbai), or SKIDPP_TBAI_ENV=$tbai_env bash $exploration/scripts/setup/setup_tbai.sh (conda, ~9 GB, 40-60 min), then setup_workspace.sh again and rebuild the workspace"

mkdir -p "$outputs"
export SKIDPP_TBAI_ENV="$tbai_env" SKID_TBAI_ENV="$tbai_env"
export SKIDPP_KISS_IMU="$kiss_root" KISS_IMU_ROOT="$kiss_root"
export SKID_KISSIMU_PYTHONPATH="$kiss_py"
export SKID_WS="$ws" SKID_OUTPUTS="$outputs"
# The run's settings: one profile file (configs/campus.env, mine.env, ...), shared with
# `roslaunch skid_slam run.launch mode:=exploration`.
load_profile "$profile_file" ${overlay:+"$overlay"} || exit 2
bash "$exploration/scripts/run/preflight.sh" || exit 2
export STOP="$stop"
if [[ -n "$seed" ]]; then
  export SKID_GAZEBO_SEED="$seed"
fi

echo "run=$name source=$(git -C "$repo" rev-parse HEAD) kiss=$want_kiss seed=${seed:-run_scene-default} stop=$stop"
cd "$exploration"
exec bash scripts/run_scene.sh
