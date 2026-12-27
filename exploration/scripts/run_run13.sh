#!/usr/bin/env bash
# Run the Run13-compatible Campus configuration inside ROS 1 Noetic.
#   run_run13.sh [name] [stop] [seed] [profile]
# The optional seed is a reproducibility knob, not part of the compatibility
# contract. With no seed argument (or an empty one), run_scene.sh keeps its own default.
# The settings come from the run profile exploration/configs/<profile>.env
# (default campus; a path to such a file also works). This script adds only what
# belongs to the machine and the command: paths, dependency checks, stop, seed.
set -euo pipefail

name=${1:-run13}
stop=${2:-1700}
seed=${3:-}
profile=${4:-campus}
[[ "$profile" != campus_flow ]] || { echo "run13: campus_flow is now called campus" >&2; profile=campus; }

exploration=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
repo=$(dirname "$exploration")

kiss_root=${KISS_IMU_ROOT:-$repo/thirdparty/KISS-IMU}
kiss_py=${SKID_KISSIMU_PYTHONPATH:-$kiss_root/.pydeps38}
tbai_env=${SKIDPP_TBAI_ENV:-${SKID_TBAI_ENV:-/tmp/tbai_env}}
ws=${SKID_WS:-/skidpp_ws}
outputs=${SKID_OUTPUTS:-/skidpp_outputs}

# One line: what is missing, then how to get it.
die() { echo "run13: $*" >&2; exit 2; }
# shellcheck source=load_profile.sh
source "$exploration/scripts/load_profile.sh"
profile_file=$profile
[[ -f "$profile_file" ]] || profile_file="$exploration/configs/$profile.env"
case "$profile" in town|city) die "config:=$profile comes with the HERCULES simulator part, not in this version yet (exploration/docs/GUIDE_run_all.md). Ready now: campus, mine, indoor, tunnel" ;; esac
[[ -f "$profile_file" ]] || die "no scene '$profile'. Scenes: campus, mine, indoor, tunnel, town, city (profiles: $exploration/configs)"

[[ "$stop" =~ ^[0-9]+$ ]] || die "stop must be an integer"
[[ -z "$seed" || "$seed" =~ ^[0-9]+$ ]] || die "seed must be an integer"
want_kiss=d76083be402f817951c57f57711e64ee39bbc7b5
# Do not mutate .git during a run. This matters for containers that mount the
# repository metadata read-only. Checkout/setup is responsible for initializing
# submodules; the launcher only verifies the resolved commits.
kiss_checkout="$repo/thirdparty/KISS-IMU"
# KISS_IMU_ROOT elsewhere (the exploration image has its own clone at /opt/kiss): the pin is checked on the
# KISS-IMU the run uses (its git HEAD, or the .skid_commit file the image build leaves there), and the checkout's
# submodule is not needed.
[[ "$(readlink -f "$kiss_root")" == "$(readlink -f "$kiss_checkout")" ]] || kiss_checkout=$kiss_root
sub="Setup: git submodule update --init --checkout thirdparty/KISS-IMU (in $repo)"
[[ -e "$kiss_checkout/.git" || -f "$kiss_checkout/.skid_commit" ]] || die "KISS-IMU submodule is not initialized: $kiss_checkout. $sub"
[[ "$(git -C "$kiss_checkout" rev-parse HEAD 2>/dev/null || cat "$kiss_checkout/.skid_commit" 2>/dev/null)" == "$want_kiss" ]] || die "KISS-IMU is not pinned to $want_kiss. $sub"

[[ -f "$ws/devel/setup.bash" ]] || die "exploration workspace is not built: $ws (SKID_WS). Setup, inside the exploration image (bash docker/run.sh --exploration): SKIDPP_FETCH_ASSETS=0 SKIDPP_WS=$ws bash $exploration/scripts/setup.sh --env campus-ros1 && (cd $ws && catkin build -j4 -p2)"
[[ -f "$kiss_root/configs/sim/mid360.yaml" ]] || die "missing KISS-IMU Mid-360 config: $kiss_root (KISS_IMU_ROOT). $sub"
[[ -f "$kiss_root/kiss_imu_ros1/scripts/kiss_imu_node.py" ]] || die "missing KISS-IMU ROS wrapper: $kiss_root (KISS_IMU_ROOT). $sub"
# These have no stand-alone setup script: the exploration image builds them (bash docker/run.sh --exploration).
[[ -d "$kiss_py" ]] || die "missing KISS-IMU Python deps: $kiss_py. Setup: bash docker/run.sh --exploration (the image has them at /opt/kiss_pydeps38), or pip install --no-deps --target <dir> -r exploration/docker/kiss_pydeps38.txt and set SKID_KISSIMU_PYTHONPATH=<dir>"
[[ -d "$tbai_env" ]] || die "missing TBAI environment: $tbai_env. Setup: bash docker/run.sh --exploration (the image has it at /opt/tbai), or SKIDPP_TBAI_ENV=$tbai_env bash $exploration/scripts/setup_tbai.sh (conda, ~9 GB, 40-60 min), then setup.sh again and rebuild the workspace"

mkdir -p "$outputs"
export SKIDPP_TBAI_ENV="$tbai_env" SKID_TBAI_ENV="$tbai_env"
export SKIDPP_KISS_IMU="$kiss_root" KISS_IMU_ROOT="$kiss_root"
export SKID_KISSIMU_PYTHONPATH="$kiss_py"
export SKID_WS="$ws" SKID_OUTPUTS="$outputs"
# The run's settings: one profile file (configs/campus.env, mine.env, ...), shared with
# `roslaunch skid_slam run.launch mode:=exploration`.
load_profile "$profile_file" || exit 2
bash "$exploration/scripts/preflight.sh" || exit 2
export STOP="$stop"
if [[ -n "$seed" ]]; then
  export SKID_GAZEBO_SEED="$seed"
fi

echo "run13=$name source=$(git -C "$repo" rev-parse HEAD) kiss=$want_kiss seed=${seed:-run_scene-default} stop=$stop"
cd "$exploration"
exec bash scripts/run_scene.sh
