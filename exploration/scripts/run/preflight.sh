#!/usr/bin/env bash
# What a run needs of this machine, checked before anything starts. Called by run_profile.sh with the profile's settings in the environment.
# Prints one line for every missing thing: what it is and how to get it. Exit 2 when the run cannot start. Steps: docs/GUIDE_run_all.md
#   SKID_MIN_DISK_GB (default 5)      free space needed where the results go
#   SKID_MIN_MEMORY_GB (default 24)   available memory; less gives only a warning
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); bad=0; A=${SKID_ASSETS_DIR:-/opt/skid_assets}; O=${SKID_OUTPUTS:-/skidpp_outputs}; G=exploration/docs/GUIDE_run_all.md
no() { echo "MISSING $1: $2" >&2; bad=1; }
[ -s "${SKID_WS:-/skidpp_ws}/devel/setup.bash" ] || no "the built workspace ${SKID_WS:-/skidpp_ws}" "start the run on the host: ./skid run <scene> ($G, step 1)"
free=$(df -BG --output=avail "$O" 2>/dev/null | tail -1 | tr -dc 0-9)
[ "${free:-0}" -ge "${SKID_MIN_DISK_GB:-5}" ] || no "disk space" "${free:-0} GB free in $O, a run needs ${SKID_MIN_DISK_GB:-5} GB ($G, step 1, SKID_OUTPUTS)"
mem=$(awk '/^MemAvailable/{print int($2/1048576)}' /proc/meminfo)
[ "$mem" -ge "${SKID_MIN_MEMORY_GB:-24}" ] || echo "WARNING: $mem GB of memory available; a run uses up to 22 GB" >&2
case "${SKID_SCENE:-campus}" in
  campus|indoor|tunnel) s=${SKID_SCENE:-campus}; [ -s "$here/../../thirdparty/aede/src/vehicle_simulator/mesh/$s/meshes/$s.dae" ] || no "the $s mesh" "bash exploration/scripts/setup/setup_workspace.sh --env campus-ros1 (the image has it; $G, step 1)" ;;
  mine)
    maps=${SKIDPP_GAZEBO_MAPS:-$A/gazebo_maps}
    for f in large_mine_abandoned/lc_mine/untitled2.dae large_mine_abandoned/smaze_wall/model.config common_models/grass_plane/model.config; do
      [ -s "$maps/$f" ] || { no "the mine's map $maps/$f" "bash exploration/scripts/setup/fetch_assets.sh mine ($G, step 2)"; break; }; done ;;
esac
# robot2 is the ANYmal D unless the C is asked for
if [ "${SKID_R2_ROBOT:-anymal_c}" != anymal_c ] && [ "${SKID_R2_PLATFORM:-anymal_c}" = anymal_c ] && [ "${SKID_ANYMAL_CONTROLLER:-tbai}" = tbai ]; then
  D=${SKID_ANYMAL_D_ENV:-$A/anymal_d}
  for f in anymal_d.urdf run.sh config_anymal_d_blind.yaml ws/devel/lib/tbai_ros_bob/simple_blind; do
    [ -e "$D/$f" ] || { no "the ANYmal D of robot2, $D/$f" "bash exploration/scripts/setup/fetch_assets.sh anymal_d (2 minutes, once; $G, step 2)"; break; }; done
fi
# If the controller of the ANYmal D is there but cannot be executed, the run would start and robot2 would never stand up
d=${SKID_ANYMAL_D_ENV:-$A/anymal_d}/ws/devel/lib/tbai_ros_bob/simple_blind
[ "${SKID_R2_ROBOT:-auto}" = anymal_c ] || [ ! -e "$d" ] || [ -x "$d" ] ||
  no "a disk that lets programs start for the ANYmal D (noexec: $d)" "put SKID_ASSETS_DIR on another disk ($G, step 2)"
[ "$bad" = 0 ] || exit 2
echo "preflight: scene ${SKID_SCENE:-campus}, $free GB free in $O, $mem GB memory available, no GPU needed"
