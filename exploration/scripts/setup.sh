#!/usr/bin/env bash
# Prepare the exploration sources (ROS 1 Noetic): submodules, our patches to them, scene assets, catkin workspace.
# Safe to run again: a second run changes no file.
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

ignore() { [[ -e "$1/CATKIN_IGNORE" ]] || touch "$1/CATKIN_IGNORE"; }
link() { [[ "$(readlink "$2" 2>/dev/null)" == "$1" ]] || ln -sfn "$1" "$2"; }

# 1. Submodules. ART Planner first and without its git LFS file (the learned motion cost, not used).
GIT_LFS_SKIP_SMUDGE=1 git -C "$repo" submodule update --init exploration/thirdparty/art_planner
git -C "$repo" submodule update --init exploration/thirdparty
git -C "$third/champ" submodule update --init --recursive
# only Scout's description and Gazebo plugin (set once: the applied patch leaves the tree modified)
if [[ "$(git -C "$third/ugv_gazebo_sim" config --bool core.sparseCheckout)" != true ]]; then
  git -C "$third/ugv_gazebo_sim" sparse-checkout init --cone
  git -C "$third/ugv_gazebo_sim" sparse-checkout set scout/scout_description scout/scout_gazebo_sim
fi

# 2. patches/<name>.patch: the whole change to thirdparty/<name>, from the pinned commit to the tree that runs
#    (taken from Hexplore, see patches/README.md). Applied once; a tree with an earlier version of the patch goes
#    back to the pinned commit first.
for patch in "$patches"/*.patch; do
  name="$(basename "$patch" .patch)"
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

# 3. CUTE-Planner (GBPlanner 3 + CUTE; cute_enable: false = plain GBPlanner 3). Its own ROS 1 setup fetches its
#    submodules and applies the CUTE patch (SIM=0: without GBPlanner's simulators). patches/after_cute/ goes on top:
#    gbplanner_ros.patch (RSSI guidance, coop_team.h; off unless enabled), then gbplanner_ros_aerial.patch. CUTE's
#    setup only knows its own patch, so ours come off before it runs and go on again after it. A stamp in the
#    fork's git folder records which patch versions are on; if they all match, nothing is touched.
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
# Only CUTE-Planner's catkin source space (ros1/src) goes into the workspace (SSPP_WS links it).
ignore "$third/CUTE-Planner"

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
