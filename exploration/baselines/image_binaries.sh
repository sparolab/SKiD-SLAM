#!/usr/bin/env bash
# image_binaries.sh [OVERLAY] [IMAGE WORKSPACE]   in the container, before a run: the common programs a baseline run uses are
# the image's own. Prints the sha256 of every executable and library of skid_exploration and of pci_general (the planner
# interface every robot with one of our planners runs, the drone of a baseline run too) as a run through the overlay
# workspace gets it and as the image workspace has it; exit 1 if one differs or is missing. A package the overlay does not
# hold at all is the image's. The overlay may build the baselines' own packages and skid_link_relay (its source carries
# the baselines' link names); nothing else of the environment.
# pci_general must also be the one with patches/after_cute/pci_cam_pitch_init.patch: its header starts current_cam_pitch_
# at 0 and its library is not older than that header.
O=${1:-/baseline_ws}; I=${2:-/skidpp_ws}; bad=0; n=0
for p in skid_exploration pci_general; do
  k=0
  for o in $(find "$I/devel/.private/$p/lib" -type f -perm -u+x -not -name '*.py' -not -name '*.sh' 2>/dev/null | sort); do
    f=$O/devel/.private/$p/lib/${o#$I/devel/.private/$p/lib/}; [ -d "$O/devel/.private/$p" ] || f=$o; n=$((n+1)); k=$((k+1))
    a=$(sha256sum "$o" | cut -c1-64); b=$( [ -e "$f" ] && sha256sum "$f" | cut -c1-64 || echo missing)
    if [ "$a" = "$b" ]; then echo "same ${a:0:16} ${o#$I/devel/.private/}"; else echo "DIFFERS image ${a:0:16} overlay ${b:0:16} ${o#$I/devel/.private/}"; bad=1; fi
  done
  [ "$k" -gt 0 ] || { echo "no file of $p under $I"; bad=1; }
done
h=$(readlink -f "$I/src/cute_planner/thirdparty/gbplanner_ros/ros1/pci_general/include/pci_general/pci_general.h"); l=$I/devel/.private/pci_general/lib/libpci_general.so
if grep -q 'double current_cam_pitch_ = 0.0;' "$h" 2>/dev/null && [ -e "$l" ] && [ ! "$l" -ot "$h" ]; then echo "pci_general: current_cam_pitch_ starts at 0 in the header, and the library is not older than it"
else echo "pci_general WITHOUT pci_cam_pitch_init.patch (header $h, library $l)"; bad=1; fi
built=$(ls "$O/devel/.private" 2>/dev/null | tr '\n' ' ')
echo "packages the overlay holds: $built"
for p in $built; do case "$p" in skid_exploration|skid_link_relay|skidpp_gazebo|skid_mgg|skid_heha|mgg*|skid_tare|skid_mtare|mtare_planner|tare_msgs|tare_team|skid_muitare|catkin_tools_prebuild) ;; *) [ -n "${SKID_BASELINE_OVERLAY_EXTRA:-}" ] && grep -qw "$p" <<< "$SKID_BASELINE_OVERLAY_EXTRA" || { echo "UNEXPECTED package in the overlay: $p"; bad=1; } ;; esac; done
[ "$bad" = 0 ] && echo "IMAGE BINARIES OK: $n files of skid_exploration and pci_general" || { echo "IMAGE BINARIES NOT OK"; exit 1; }
