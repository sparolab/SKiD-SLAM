#!/usr/bin/env bash
# Prepare the exploration sources of ONE environment: its submodules, our patches to them, scene assets, workspace.
#   exploration/scripts/setup.sh --env campus-ros1
# The environment is required; there is no default. Only that environment's submodules and patch set are touched,
# so another environment's trees (e.g. SKiD-SLAM#'s CUTE-Planner ROS 2 workspace, which uses only CUTE-Planner's
# own patch) are never patched from here. Safe to run again: a second run changes no file.
#   --env campus-ros1   Gazebo campus, ROS 1 Noetic: the fleet's thirdparty + patches/*.patch + patches/after_cute/
#                       on CUTE-Planner's ROS 1 GBPlanner 3 tree
# Settings (environment variables):
#   SSPP_AEDE_ASSETS  folder that already holds the AEDE scenes (campus/ forest/ garage/ indoor/ tunnel/); they are
#                     linked instead of downloaded (default: download the official archive once, ~1 GB)
#   SSPP_FETCH_ASSETS 0 = leave the scene meshes alone (default 1)
#   SSPP_WS           catkin workspace to create or reuse (default: none, only prepare the sources); it gets this
#                     repository (SKiD-SLAM's ros1 package + exploration/thirdparty) and CUTE-Planner's ROS 1 sources
#   SSPP_TBAI_ENV     tbai environment made by setup_tbai.sh (default /opt/tbai); its messages join the workspace
set -euo pipefail
expl="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"   # exploration/
repo="$(dirname "$expl")"
third="$expl/thirdparty"
patches="$expl/patches"

usage() { echo "usage: $0 --env campus-ros1" >&2; exit 2; }
env_name=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --env) [[ $# -ge 2 ]] || usage; env_name="$2"; shift 2 ;;
    --env=*) env_name="${1#--env=}"; shift ;;
    *) usage ;;
  esac
done

# Per environment: the submodules it uses and the patches/<name>.patch applied to them (name = submodule folder).
case "$env_name" in
  campus-ros1)
    submodules=(art_planner aede ugv_gazebo_sim livox_laser_simulation champ champ_robots husky yocs_velocity_smoother
                CUTE-Planner)
    patch_set=(aede art_planner champ husky livox_laser_simulation ugv_gazebo_sim)
    cute_ros1_after=1   # step 3: CUTE-Planner's ROS 1 tree + patches/after_cute/
    ;;
  "") usage ;;
  *) echo "unknown environment: $env_name (known: campus-ros1)" >&2; exit 2 ;;
esac
echo "environment: $env_name"

ignore() { [[ -e "$1/CATKIN_IGNORE" ]] || touch "$1/CATKIN_IGNORE"; }
link() { [[ "$(readlink "$2" 2>/dev/null)" == "$1" ]] || ln -sfn "$1" "$2"; }

# 1. Submodules of this environment. ART Planner without its git LFS file (the learned motion cost, not used).
for name in "${submodules[@]}"; do
  GIT_LFS_SKIP_SMUDGE=1 git -C "$repo" submodule update --init "exploration/thirdparty/$name"
done
git -C "$third/champ" submodule update --init --recursive
# only Scout's description and Gazebo plugin (set once: the applied patch leaves the tree modified)
if [[ "$(git -C "$third/ugv_gazebo_sim" config --bool core.sparseCheckout)" != true ]]; then
  git -C "$third/ugv_gazebo_sim" sparse-checkout init --cone
  git -C "$third/ugv_gazebo_sim" sparse-checkout set scout/scout_description scout/scout_gazebo_sim
fi

# 2. patches/<name>.patch of this environment's set: the whole change to thirdparty/<name>, from the pinned commit to
#    the tree that runs (taken from Hexplore, see patches/README.md). Applied once; a tree with an earlier version of
#    the patch goes back to the pinned commit first.
for name in "${patch_set[@]}"; do
  patch="$patches/$name.patch"
  dir="$third/$name"
  if git -C "$dir" apply --reverse --check "$patch" 2>/dev/null; then
    echo "$name: patch already applied"
  else
    if ! git -C "$dir" apply --check "$patch" 2>/dev/null; then
      git -C "$dir" checkout -q -- . && git -C "$dir" clean -fdq
      echo "$name: earlier patch removed"
    fi
    git -C "$dir" apply "$patch"
    echo "$name: patch applied"
  fi
done

# 3. CUTE-Planner's ROS 1 tree, only for environments that set cute_ros1_after (GBPlanner 3 + CUTE; cute_enable:
#    false = plain GBPlanner 3). Its own ROS 1 setup fetches its submodules and applies the CUTE patch (SIM=0:
#    without GBPlanner's simulators). patches/after_cute/ goes on top: gbplanner_ros.patch (RSSI guidance,
#    coop_team.h; off unless enabled), then gbplanner_ros_aerial.patch. CUTE's setup only knows its own patch, so
#    ours come off before it runs and go on again after it. A stamp in the fork's git folder records which patch
#    versions are on; if they all match, nothing is touched.
if [[ "${cute_ros1_after:-0}" == 1 ]]; then
  gb="$third/CUTE-Planner/ros1/thirdparty/gbplanner_ros"
  gb_rssi="$patches/after_cute/gbplanner_ros.patch"
  gb_aerial="$patches/after_cute/gbplanner_ros_aerial.patch"
  want="$(cat "$third/CUTE-Planner/ros1/patches/gbplanner_ros.patch" "$gb_rssi" "$gb_aerial" | sha256sum | cut -c1-16)"
  stamp=""
  [[ -d "$gb/ros1" ]] && stamp="$(git -C "$gb" rev-parse --absolute-git-dir)/sspp_patches"
  if [[ -n "$stamp" && "$(cat "$stamp" 2>/dev/null)" == "$want" ]] &&
     git -C "$gb" apply --directory=ros1 --reverse --check "$gb_aerial" 2>/dev/null; then
    echo "gbplanner_ros: CUTE + RSSI + aerial patches already applied"
  else
    if [[ -d "$gb/ros1" ]]; then
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_aerial" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_aerial"
      fi
      if [[ -e "$gb/ros1/gbplanner/include/gbplanner/rssi_guidance.h" ]]; then
        if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_rssi" 2>/dev/null; then
          git -C "$gb" apply --directory=ros1 --reverse "$gb_rssi"
        else
          git -C "$gb" checkout -q -- . && git -C "$gb" clean -fdq
          echo "gbplanner_ros: earlier RSSI guidance patch removed"
        fi
      fi
    fi
    SIM=0 BUILD=0 bash "$third/CUTE-Planner/ros1/setup.sh"
    git -C "$gb" apply --directory=ros1 "$gb_rssi" && echo "gbplanner_ros: RSSI guidance patch applied"
    git -C "$gb" apply --directory=ros1 "$gb_aerial" && echo "gbplanner_ros: aerial patch applied"
    echo "$want" > "$(git -C "$gb" rev-parse --absolute-git-dir)/sspp_patches"
  fi
  # Only CUTE-Planner's catkin source space (ros1/src) goes into the workspace (SSPP_WS links it). Note: colcon
  # honours CATKIN_IGNORE too, so a ROS 2 workspace must not reach CUTE-Planner through its root folder.
  ignore "$third/CUTE-Planner"
fi

# 4. Packages not built. Husky: only its description. ART Planner: not the learned motion cost (PyTorch).
for skip in husky_control husky_desktop husky_gazebo husky_msgs husky_navigation husky_simulator husky_viz; do
  ignore "$third/husky/$skip"
done
ignore "$third/art_planner/art_planner_motion_cost"

# 5. AEDE scene meshes (campus, forest, garage, indoor, tunnel) in aede's mesh folder.
mesh="$third/aede/src/vehicle_simulator/mesh"
envs=(campus forest garage indoor tunnel)
if [[ "${SSPP_FETCH_ASSETS:-1}" == 1 ]]; then
  if [[ -n "${SSPP_AEDE_ASSETS:-}" ]]; then
    for env in "${envs[@]}"; do link "$SSPP_AEDE_ASSETS/$env" "$mesh/$env"; done
  else
    missing=0
    for env in "${envs[@]}"; do [[ -d "$mesh/$env" ]] || missing=1; done
    if [[ "$missing" == 1 ]]; then
      echo "Downloading the AEDE scenes ..."
      (cd "$mesh" && bash ./download_environments.sh) && rm -f /tmp/gcokie
    fi
  fi
  # an interrupted download leaves a folder without its mesh: check one model and mesh per scene
  for spec in campus/model.sdf:256 campus/meshes/campus.dae:104857600 forest/house_1/meshes/house_1.dae:65536 \
              garage/meshes/garage.dae:1048576 indoor/meshes/indoor.dae:1048576 tunnel/meshes/tunnel.dae:131072; do
    f="$mesh/${spec%%:*}"
    if [[ ! -f "$f" ]] || (( $(stat -L -c %s "$f") < ${spec##*:} )); then
      echo "AEDE scene file missing or too small: $f" >&2; exit 1
    fi
  done
  echo "AEDE scenes ready: $mesh"
fi

# 6. Workspace.
if [[ -n "${SSPP_WS:-}" ]]; then
  mkdir -p "$SSPP_WS/src"
  link "$repo" "$SSPP_WS/src/SKiD-SLAM"
  link "$third/CUTE-Planner/ros1/src" "$SSPP_WS/src/cute_planner"
  # tbai's messages, when its environment has been built (setup_tbai.sh)
  tbai_msgs="${SSPP_TBAI_ENV:-/opt/tbai}/ws/src/tbai_ros/tbai_ros_msgs"
  [[ -d "$tbai_msgs" ]] && link "$tbai_msgs" "$SSPP_WS/src/tbai_ros_msgs"
  if [[ ! -d "$SSPP_WS/.catkin_tools" ]]; then
    set +u; source /opt/ros/noetic/setup.bash; set -u
    (cd "$SSPP_WS" && catkin init >/dev/null &&
     catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release >/dev/null)
  fi
  echo "Workspace ready: cd $SSPP_WS && catkin build"
fi
