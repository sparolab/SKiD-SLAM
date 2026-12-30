#!/usr/bin/env bash
# Put GBPlanner 3 / CUTE-Planner with this repository's patches into the colcon workspace of the ROS 2 exploration mode (Jazzy).
#   exploration/scripts/setup/setup_planner_ros2.sh <workspace> [--cute DIR] [--until PATCH]
# Makes <workspace>/src/skid_planner/ (written anew each time) from CUTE-Planner 90b2b31, the commit of the submodule
# exploration/thirdparty/CUTE-Planner, which ROS 1 uses too (DIR = another checkout of that commit with its
# ros2/thirdparty submodules):
#   gbplanner_ros   sparolab/gbplanner_ros 4cd6776, ros2/ + CUTE's ros2/patches/gbplanner_ros.patch
#                   + patches/after_cute_ros2/*.patch, the ROS 2 versions of patches/after_cute/, all of them, in the
#                   same order (test_planner_ros2_pin.sh compares the order and the commit below)
#   mav_msgs        ethz-asl/mav_comm abc21fb (branch ros2) + CUTE's patch
#   height_mapping, height_mapping_core, terrain_travel   CUTE-Planner ros2/src
# The submodules stay unmodified. --until PATCH stops after that patch (name without .patch), to build one step.
# Then: colcon build --packages-up-to gbplanner pci_general height_mapping terrain_travel \
#         --cmake-args -DCMAKE_BUILD_TYPE=Release
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../../.." && pwd)"
patches="$repo/exploration/patches/after_cute_ros2"
# the order of scripts/setup/setup_workspace.sh (ROS 1)
order=(gbplanner_ros gbplanner_ros_aerial adaptive_obb_min_points geofence_root_exit rssi_release coop_gate_fallback
       coop_target_strict coop_team_new_only coop_target_local coop_cbba_gate local_nav_log coop_reassign_clear
       coop_target_no_frontier coop_keep_homing route_recheck edge_ends_on_map local_nav_follow_path route_no_way
       pci_cam_pitch_init)
cute="" until=""
usage() { sed -n '2,3p' "${BASH_SOURCE[0]}" >&2; exit 2; }
[[ $# -ge 1 && "$1" != -* ]] || usage
ws="$1"; shift
while [[ $# -gt 0 ]]; do
  case "$1" in
    --cute) cute="${2:?}"; shift 2 ;;
    --until) until="${2:?}"; shift 2 ;;
    *) usage ;;
  esac
done
[[ -z "$until" || " ${order[*]} " == *" $until "* ]] || { echo "setup_planner_ros2: no patch $until (${order[*]})" >&2; exit 2; }
if [[ -z "$cute" ]]; then
  git -C "$repo" submodule update --init --checkout exploration/thirdparty/CUTE-Planner
  cute="$repo/exploration/thirdparty/CUTE-Planner"
  git -C "$cute" submodule update --init ros2/thirdparty/gbplanner_ros ros2/thirdparty/mav_comm
fi
at() {
  local have; have="$(cat "$1/.skid_commit" 2>/dev/null || git -C "$1" rev-parse HEAD 2>/dev/null || true)"
  [[ "$have" == "$2" ]] || { echo "setup_planner_ros2: $1 is at ${have:-an unknown commit}, not the pinned $2." >&2; exit 2; }
}
# The commit of the submodule (git ls-tree HEAD exploration/thirdparty/CUTE-Planner). When the submodule moves, change this
# line too, once the patch series applies and builds on the new commit.
at "$cute" 90b2b31384bb16e5dd56d2e4568bb3afdcf58275
at "$cute/ros2/thirdparty/gbplanner_ros" 4cd6776d2ba69c566ac1f5a3f75341834434442e
at "$cute/ros2/thirdparty/mav_comm" abc21fbafb6d8c924ceba013a48425bd0292ee9b

out="$ws/src/skid_planner"
rm -rf "$out"; mkdir -p "$out/gbplanner_ros"
# from git, not the working tree: CUTE's own setup may have patched the submodule in place
tree() { if [[ -e "$1/.skid_commit" ]]; then tar -C "$1" --exclude=.git -cf - "$2"; else git -C "$1" archive HEAD "$2"; fi; }
tree "$cute/ros2/thirdparty/gbplanner_ros" ros2 | tar -C "$out/gbplanner_ros" --strip-components=1 --no-same-owner -xf -
tree "$cute/ros2/thirdparty/mav_comm" mav_msgs | tar -C "$out" --no-same-owner -xf -
tree "$cute" ros2 | tar -C "$out" --strip-components=2 --no-same-owner -xf - ros2/src
rm -f "$out/thirdparty" "$out/height_mapping_core"   # links into CUTE-Planner's own tree
tree "$cute" common/height_mapping_core | tar -C "$out" --strip-components=1 --no-same-owner -xf -
apply() { patch -d "$1" -p1 --forward --fuzz=0 --silent --no-backup-if-mismatch < "$2" && echo "applied $(basename "$(dirname "$2")")/$(basename "$2")"; }
apply "$out/gbplanner_ros" "$cute/ros2/patches/gbplanner_ros.patch"
apply "$out" "$cute/ros2/patches/mav_comm.patch"
for p in "${order[@]}"; do
  apply "$out/gbplanner_ros" "$patches/$p.patch"
  [[ "$p" != "$until" ]] || break
done
for p in ugv_simulator planner_gazebo_sim gbplanner_ui vcstool; do   # simulators and the GUI: not used
  [[ ! -d "$out/gbplanner_ros/$p" ]] || touch "$out/gbplanner_ros/$p/COLCON_IGNORE"
done
echo "setup_planner_ros2: $out"
