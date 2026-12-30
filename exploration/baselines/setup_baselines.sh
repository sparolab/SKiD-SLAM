#!/usr/bin/env bash
# Prepare the sources of the baseline planners (exploration/baselines/) and link them into a catkin workspace.
#   exploration/baselines/setup_baselines.sh mgg [heha mtare muitare ...]
# Each method keeps its upstream sources in its own thirdparty/ (plain clones at the pinned commits, not submodules
# of this repository) and their whole change in its own patches/<name>.patch. Safe to run again.
# Settings:
#   SKIDPP_WS             catkin workspace that gets the links (src/baselines/...); default: none, sources only
#   SKID_BASELINE_MIRROR  folder with clones of the upstream repositories (<name>/), used instead of the network
#   SKID_BASELINE_PIP    check (default) | install: what to do about a missing Python package of a method (heha)
#   SKIDPP_UNDERLAY       built workspace the baselines' workspace extends (e.g. /skidpp_ws of the exploration image).
#                         The image keeps no build tree, but voxblox's package configuration names
#                         <underlay>/build/voxblox as the include folder of its generated protobuf headers
#                         (Block.pb.h, Layer.pb.h); they are generated there again when missing (same protoc).
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[[ $# -ge 1 ]] || { echo "usage: $0 mgg [heha mtare muitare ...]" >&2; exit 2; }

fetch() {  # fetch DIR URL COMMIT
  local dir=$1 url=$2 commit=$3 name; name=${SKID_BASELINE_MIRROR_NAME:-$(basename "$dir")}   # the mirror's folder name
  if [[ ! -d "$dir/.git" ]]; then
    mkdir -p "$(dirname "$dir")"
    if [[ -n "${SKID_BASELINE_MIRROR:-}" && -d "$SKID_BASELINE_MIRROR/$name" ]]; then url="$SKID_BASELINE_MIRROR/$name"; fi
    git clone -q "$url" "$dir"
  fi
  [[ "$(git -C "$dir" rev-parse HEAD 2>/dev/null)" == "$commit" ]] || git -C "$dir" checkout -q --detach "$commit"
}
apply_patch() {  # apply_patch DIR PATCH: once; a tree with an earlier version of the patch goes back to the pin first
  local dir=$1 patch=$2 name; name=$(basename "$dir")
  if git -C "$dir" apply --reverse --check "$patch" 2>/dev/null; then echo "$name: patch already applied"; return; fi
  if ! git -C "$dir" apply --check "$patch" 2>/dev/null; then
    git -C "$dir" checkout -q -- . && git -C "$dir" clean -fdq; echo "$name: earlier patch removed"
  fi
  git -C "$dir" apply "$patch"; echo "$name: patch applied"
}
link() { mkdir -p "$(dirname "$2")"; [[ "$(readlink "$2" 2>/dev/null)" == "$1" ]] || ln -sfn "$1" "$2"; }

voxblox_headers() {
  local under=${SKIDPP_UNDERLAY:-}; [[ -n "$under" && ! -f "$under/build/voxblox/Block.pb.h" ]] || return 0
  local proto; proto=$(readlink -f "$under/src/cute_planner/thirdparty/gbplanner_ros/ros1/voxblox/voxblox/proto/voxblox")
  mkdir -p "$under/build/voxblox"
  protoc --cpp_out="$under/build/voxblox" -I "$proto" "$proto/Block.proto" "$proto/Layer.proto"
  echo "voxblox: protobuf headers generated in $under/build/voxblox"
}

for method in "$@"; do
  case "$method" in
    mgg)
      pkg="$here/skid_mgg"; third="$pkg/thirdparty"
      fetch "$third/MGGPlanner" https://github.com/MISTLab/MGGPlanner.git e571ad8b5cfa216096e5cae64da114f09b03232d
      fetch "$third/pci_general" https://github.com/ntnu-arl/pci_general.git 152eb2dfa19180391c7291d02414b1684f8f8198
      fetch "$third/adaptive_obb_ros" https://github.com/ntnu-arl/adaptive_obb_ros.git 7dc24c973d233f63d73f2a8548e6f5227bc422bb
      for name in MGGPlanner pci_general adaptive_obb_ros; do apply_patch "$third/$name" "$pkg/patches/$name.patch"; done
      # MGGPlanner packages not built: its simulation, local planner, UI and tools (this stack's robots and navigation run)
      for skip in local_planner visualization_tools smb_path_tracker smb_teleop_twist_joy planner_gazebo_sim \
          mggplanner_ui mggplanner_ros; do
        touch "$third/MGGPlanner/$skip/CATKIN_IGNORE"
      done
      voxblox_headers
      if [[ -n "${SKIDPP_WS:-}" ]]; then
        link "$pkg" "$SKIDPP_WS/src/baselines/skid_mgg"
        # catkin does not look for packages inside a package: the upstream sources get their own link
        link "$third" "$SKIDPP_WS/src/baselines/mgg_thirdparty"
      fi ;;
    heha)
      pkg="$here/skid_heha"; third="$pkg/thirdparty"
      fetch "$third/heha" https://github.com/rap-lab-org/public_HEHA_exploration.git 1a17791b089c97053a2f48b1c0033c48b03f9e09
      apply_patch "$third/heha" "$pkg/patches/heha.patch"
      # HEHA's planner embeds Python (pybind11) and imports pyrch when it plans: both from pip, at the versions it was
      # tested with. Checked here, installed only with SKID_BASELINE_PIP=install.
      # The hashes are those of the files pip gives Python 3.8 on x86_64 (the exploration image): pybind11's wheel for
      # any Python, pyrch's cp38 manylinux2014 wheel. Neither has a dependency.
      for need in pybind11==2.13.6:237c41e29157b962835d356b370ededd57594a26d5894a795960f0047cb5caf5 \
          pyrch==0.2.1:273b7c85256a8b9d1f6932c7345d40f075ecc14bb565777a88f672c05bab8f15; do
        hash=${need##*:}; need=${need%%:*}; name=${need%%==*}; want=${need##*==}
        have=$(python3 -m pip show "$name" 2>/dev/null | sed -n 's/^Version: //p' || true)   # not installed: pip fails
        if [[ "$have" != "$want" ]]; then
          if [[ "${SKID_BASELINE_PIP:-check}" == install ]]; then
            python3 -m pip install -q --no-deps --require-hashes -r <(echo "$need --hash=sha256:$hash")
          else echo "heha: python package $need is needed (found: ${have:-none}); SKID_BASELINE_PIP=install installs it" >&2; fi
        fi
      done
      # only skid_heha is a catkin package: HEHA's own (ROS 2) package is compiled from it
      touch "$third/heha/CATKIN_IGNORE"
      if [[ -n "${SKIDPP_WS:-}" ]]; then link "$pkg" "$SKIDPP_WS/src/baselines/skid_heha"; fi ;;
    mtare)
      pkg="$here/skid_mtare"; third="$pkg/thirdparty"
      fetch "$third/mtare_planner" https://github.com/caochao39/mtare_planner.git 57b0a183c4578cb1412c0c35326232372b60bd25
      apply_patch "$third/mtare_planner" "$pkg/patches/mtare_planner.patch"
      if [[ -n "${SKIDPP_WS:-}" ]]; then
        link "$pkg" "$SKIDPP_WS/src/baselines/skid_mtare"
        link "$here/skid_tare" "$SKIDPP_WS/src/baselines/skid_tare"   # what the two TARE teams share
        # upstream's two packages (its tare_planner is named mtare_planner by the patch) get their own links
        link "$third/mtare_planner/src/tare_planner" "$SKIDPP_WS/src/baselines/mtare_planner"
        link "$third/mtare_planner/src/tare_msgs" "$SKIDPP_WS/src/baselines/tare_msgs"
      fi ;;
    muitare)
      # MUI-TARE (re-implemented): upstream TARE's source with the patch that names the package
      # (tare_team) and adds the team interface
      pkg="$here/skid_muitare"; third="$pkg/thirdparty"
      SKID_BASELINE_MIRROR_NAME=tare_planner fetch "$third/tare_team" https://github.com/caochao39/tare_planner.git 44500592b86138257273e0cab264e6a847ccefc7
      apply_patch "$third/tare_team" "$pkg/patches/tare_team.patch"
      # the sequence selection of the merge stage: Commerge's re-implementation of AutoMerge's selection
      # (python/commerge/baselines/automerge.py, BSD-3). Python only: read from this folder, nothing is built.
      fetch "$third/Commerge" https://github.com/sparolab/Commerge.git 9a9e35489cc019864b26ddd7505b06beb703f72e
      if [[ -n "${SKIDPP_WS:-}" ]]; then
        link "$pkg" "$SKIDPP_WS/src/baselines/skid_muitare"
        link "$third/tare_team/src/tare_planner" "$SKIDPP_WS/src/baselines/tare_team"
        link "$here/skid_tare" "$SKIDPP_WS/src/baselines/skid_tare"   # what the two TARE teams share
      fi ;;
    *) echo "unknown method: $method (known: mgg, heha, mtare, muitare)" >&2; exit 2 ;;
  esac
done
