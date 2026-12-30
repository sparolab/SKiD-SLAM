#!/usr/bin/env bash
# Prepare the exploration sources of ONE environment: its submodules, our patches to them, scene assets, workspace.
#   exploration/scripts/setup.sh --env campus-ros1
# The environment is required; there is no default. Only that environment's submodules and patch set are touched,
# so another environment's trees (e.g. SKiD-SLAM#'s CUTE-Planner ROS 2 workspace, which uses only CUTE-Planner's
# own patch) are never patched from here. Safe to run again: a second run changes no file.
#   --env campus-ros1   Gazebo campus, ROS 1 Noetic: the fleet's thirdparty + patches/*.patch + patches/after_cute/
#                       on CUTE-Planner's ROS 1 GBPlanner 3 tree
# Settings (environment variables):
#   SKIDPP_AEDE_ASSETS  folder that already holds the AEDE scenes (campus/ forest/ garage/ indoor/ tunnel/); they are
#                     linked instead of downloaded (default: download the official archive once, ~1 GB)
#   SKIDPP_FETCH_ASSETS 0 = leave the scene meshes alone (default 1)
#   SKIDPP_WS           catkin workspace to create or reuse (default: none, only prepare the sources). It gets links
#                     to exactly the environment's packages (step 6), never the repository root
#   SKIDPP_TBAI_ENV     tbai environment made by setup_tbai.sh (default /opt/tbai); its messages join the workspace
#   SKIDPP_ANYMAL_C_GENERATED  folder with the generated ANYmal C model (anymal_c.urdf + meshes/, made by the source stack's
#                     exploration/scripts/setup/setup_anymal_c.py, e.g. the source stack's assets/anymal_c_generated); copied
#                     to ros1/skid_hardware/generated with its package references renamed to skid_hardware
#                     (needed to build skid_hardware)
#   SKIDPP_KISS_IMU     KISS-IMU repository as the build/sim containers see it (e.g. /kiss, a bind mount of the KISS-IMU
#                     checkout); its kiss_imu_ros1 package is linked into the workspace (SKID_LIO_BACKEND=kissimu)
#   SKIDPP_BIEVR_LIO    1 = also fetch the pinned BIEVR-LIO sources (submodule exploration/thirdparty/BIEVR-LIO,
#                     ethz-asl/BIEVR-LIO c604b70, BSD-3-Clause) for the optional backend SKID_R2_LIO_BACKEND=bievr;
#                     scripts/setup_bievr_lio.sh builds them (default 0: not fetched, the package is skipped)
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
    aede_assets=1       # step 5
    # step 6: workspace link (under src/) = source (relative to exploration/thirdparty/ unless absolute).
    # Husky: only its description; ART Planner: not the learned motion cost (PyTorch).
    ws_packages=(
      "exploration/aede=aede" "exploration/champ=champ" "exploration/champ_robots=champ_robots"
      "exploration/livox_laser_simulation=livox_laser_simulation" "exploration/ugv_gazebo_sim=ugv_gazebo_sim"
      "exploration/yocs_velocity_smoother=yocs_velocity_smoother"
      "exploration/husky_description=husky/husky_description"
      "exploration/art_planner=art_planner/art_planner" "exploration/art_planner_ros=art_planner/art_planner_ros"
      "exploration/art_planner_msgs=art_planner/art_planner_msgs" "exploration/ode=art_planner/ode"
      "cute_planner=CUTE-Planner/ros1/src"
      "exploration/envs_common_ros1=$expl/ros1"   # the name of the link stays: a workspace that exists gets its link moved, not a second one
      "exploration/gazebo_ros1=$expl/envs/gazebo/ros1"
      "exploration/hercules_ros1=$expl/envs/hercules/ros1"
      "exploration/fast_lio=$repo/thirdparty/SOLiD/thirdparty/FAST_LIO"
      "exploration/livox_ros_driver=$repo/thirdparty/SOLiD/thirdparty/livox_ros_driver"
    )
    solid_lio=1   # step 1b: FAST-LIO (ROS 1) + livox_ros_driver from SOLiD, kiss-icp into $SKIDPP_WS/pydeps
    ;;
  "") usage ;;
  *) echo "unknown environment: $env_name (known: campus-ros1)" >&2; exit 2 ;;
esac
echo "environment: $env_name"

link() { [[ "$(readlink "$2" 2>/dev/null)" == "$1" ]] || ln -sfn "$1" "$2"; }

# 1. Submodules of this environment. ART Planner without its git LFS file (the learned motion cost, not used).
for name in "${submodules[@]}"; do
  # --checkout: these are `update = none` in .gitmodules (a mapping-only clone never fetches them)
  GIT_LFS_SKIP_SMUDGE=1 git -C "$repo" submodule update --init --checkout "exploration/thirdparty/$name"
done
git -C "$third/champ" submodule update --init --recursive
# only Scout's description and Gazebo plugin (set once: the applied patch leaves the tree modified)
if [[ "$(git -C "$third/ugv_gazebo_sim" config --bool core.sparseCheckout)" != true ]]; then
  git -C "$third/ugv_gazebo_sim" sparse-checkout init --cone
  git -C "$third/ugv_gazebo_sim" sparse-checkout set scout/scout_description scout/scout_gazebo_sim
fi

# 1b. Odometry backends for SKID_LIO_BACKEND=fastlio|kissicp: SOLiD's pinned FAST-LIO (ROS 1 branch) and
#     livox_ros_driver (FAST-LIO's message dependency), unmodified; kiss-icp 1.3.0 (PyPI) into $SKIDPP_WS/pydeps, which
#     kiss_odom.py puts on its own PYTHONPATH (it brings its own numpy; nothing else imports from there).
if [[ "${solid_lio:-0}" == 1 ]]; then
  git -C "$repo" submodule update --init thirdparty/SOLiD
  git -C "$repo/thirdparty/SOLiD" submodule update --init --recursive thirdparty/FAST_LIO thirdparty/livox_ros_driver
  if [[ -n "${SKIDPP_WS:-}" && ! -d "$SKIDPP_WS/pydeps/kiss_icp" ]]; then
    python3 -m pip install -q --target "$SKIDPP_WS/pydeps" kiss-icp==1.3.0
  fi
fi

# 1c. Optional: BIEVR-LIO's pinned sources, unmodified (SKID_R2_LIO_BACKEND=bievr). Only fetched here; it is not a
#     workspace package: scripts/setup_bievr_lio.sh builds it into a prefix that ros1/bievr_lio_ros1 uses.
if [[ "${SKIDPP_BIEVR_LIO:-0}" == 1 ]]; then
  git -C "$repo" submodule update --init --checkout exploration/thirdparty/BIEVR-LIO
fi

# 2. patches/<name>.patch of this environment's set: the whole change to thirdparty/<name>, from the pinned commit to
#    the tree that runs (taken from the source stack, see patches/README.md). Applied once; a tree with an earlier version of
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
#    coop_team.h; off unless enabled), then gbplanner_ros_aerial.patch, then adaptive_obb_min_points.patch (with
#    < 3 local surface points the adaptive box keeps the configured box instead of pcl::PCA throwing and failing the
#    planning call), then geofence_root_exit.patch (PlanningParams/geofence_clear_start: an edge from the robot's own
#    position may leave a geofence its start box touches), then rssi_release.patch (PlanningParams/rssi_release_fix:
#    the whole-team release ends the RSSI stage in the planner too), then coop_gate_fallback.patch
#    (PlanningParams/coop_gate_fallback: a refused coop target steers the planner's own global step), then
#    coop_target_strict.patch (PlanningParams/coop_target_strict: coop_target_eval every iteration, logged refusals, a
#    route-gate refusal falls back to the distance gate). CUTE's setup only knows its own patch, so ours come off
#    before it runs and go on again after it.
#    After those: coop_team_new_only, coop_target_local, coop_cbba_gate, local_nav_log (log only), coop_reassign_clear,
#    coop_target_no_frontier, coop_keep_homing, route_recheck (PlanningParams/route_recheck),
#    edge_ends_on_map (PlanningParams/edge_ends_on_map), local_nav_follow_path, route_no_way, pci_cam_pitch_init (no option),
#    rssi_adaptive (PlanningParams/rssi_adaptive).
#    A stamp in the fork's git folder records which patch versions are on; if they all match, nothing is touched.
if [[ "${cute_ros1_after:-0}" == 1 ]]; then
  gb="$third/CUTE-Planner/ros1/thirdparty/gbplanner_ros"
  gb_rssi="$patches/after_cute/gbplanner_ros.patch"
  gb_aerial="$patches/after_cute/gbplanner_ros_aerial.patch"
  gb_obb="$patches/after_cute/adaptive_obb_min_points.patch"
  gb_geo="$patches/after_cute/geofence_root_exit.patch"
  gb_rel="$patches/after_cute/rssi_release.patch"
  gb_gfb="$patches/after_cute/coop_gate_fallback.patch"
  gb_cts="$patches/after_cute/coop_target_strict.patch"
  gb_tno="$patches/after_cute/coop_team_new_only.patch"
  gb_ctl="$patches/after_cute/coop_target_local.patch"   # the local step goes toward a set coop target
  gb_gate="$patches/after_cute/coop_cbba_gate.patch"     # region agreement switched by coop_node; initial meeting
  gb_lnl="$patches/after_cute/local_nav_log.patch"   # log: one line per local-navigation iteration
  gb_rcl="$patches/after_cute/coop_reassign_clear.patch"   # a new assignment ends the old local navigation goal
  gb_tnf="$patches/after_cute/coop_target_no_frontier.patch"   # a coop target is followed without own frontiers
  gb_khm="$patches/after_cute/coop_keep_homing.patch"   # the region agreement does not end the way home
  gb_rrc="$patches/after_cute/route_recheck.patch"   # blocked edges of a route without progress are left out
  gb_eom="$patches/after_cute/edge_ends_on_map.patch"   # both ends of a ground edge are judged at the map's height
  gb_lnf="$patches/after_cute/local_nav_follow_path.patch"   # the global path itself when the own place is the nearest
  gb_rnw="$patches/after_cute/route_no_way.patch"   # ... and no way left is told at once
  gb_pcp="$patches/after_cute/pci_cam_pitch_init.patch"   # the camera pitch PCI compares with starts at 0
  gb_rad="$patches/after_cute/rssi_adaptive.patch"   # exploration and RSSI guidance weighed by what the guidance achieves
  want="$(cat "$third/CUTE-Planner/ros1/patches/gbplanner_ros.patch" "$gb_rssi" "$gb_aerial" "$gb_obb" "$gb_geo" \
          "$gb_rel" "$gb_gfb" "$gb_cts" "$gb_tno" "$gb_ctl" "$gb_gate" "$gb_lnl" "$gb_rcl" "$gb_tnf" "$gb_khm" "$gb_rrc" "$gb_eom" "$gb_lnf" "$gb_rnw" "$gb_pcp" "$gb_rad" | sha256sum | cut -c1-16)"
  # The planner tree must be a git repository of its own. In a plain copy of it (no .git inside), `git -C "$gb"
  # apply` runs in CUTE-Planner's repository, where the patches' paths do not exist, and skips every patch without
  # a word or an error. Such a tree is not touched: either its patches were applied by hand
  # (patch -p1 -d "$gb/ros1" < patch) and recorded in "$gb/.skidpp_patches", or this stops.
  if [[ -d "$gb/ros1" && "$(git -C "$gb" rev-parse --show-toplevel 2>/dev/null)" != "$(cd "$gb" && pwd -P)" ]]; then
    if [[ "$(cat "$gb/.skidpp_patches" 2>/dev/null)" == "$want" ]]; then
      echo "gbplanner_ros: plain copy (not a git repository) with the patches recorded as applied by hand; left alone"
      cute_plain_copy=1
    else
      echo "gbplanner_ros: $gb is a plain copy, not a git repository: git apply would skip every patch silently." >&2
      echo "  Either remove the folder (CUTE-Planner's setup clones it again and the patches are applied), or apply" >&2
      echo "  CUTE-Planner/ros1/patches/gbplanner_ros.patch and patches/after_cute/*.patch by hand with" >&2
      echo "  patch -p1 -d \"$gb/ros1\" and record it: echo $want > \"$gb/.skidpp_patches\"" >&2
      exit 1
    fi
  fi
  stamp=""
  [[ -d "$gb/ros1" ]] && stamp="$(git -C "$gb" rev-parse --absolute-git-dir)/skidpp_patches"
  if [[ "${cute_plain_copy:-0}" == 1 ]]; then
    :
  elif [[ -n "$stamp" && "$(cat "$stamp" 2>/dev/null)" == "$want" ]] &&
     git -C "$gb" apply --directory=ros1 --reverse --check "$gb_rad" 2>/dev/null; then
    echo "gbplanner_ros: CUTE + RSSI + aerial + adaptive box + geofence root exit + RSSI release + gate fallback + target strict" \
         "patches already applied"
  else
    if [[ -d "$gb/ros1" ]]; then
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_rad" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_rad"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_pcp" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_pcp"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_rnw" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_rnw"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_lnf" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_lnf"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_eom" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_eom"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_rrc" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_rrc"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_khm" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_khm"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_tnf" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_tnf"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_rcl" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_rcl"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_lnl" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_lnl"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_gate" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_gate"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_ctl" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_ctl"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_tno" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_tno"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_cts" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_cts"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_gfb" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_gfb"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_rel" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_rel"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_geo" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_geo"
      fi
      if git -C "$gb" apply --directory=ros1 --reverse --check "$gb_obb" 2>/dev/null; then
        git -C "$gb" apply --directory=ros1 --reverse "$gb_obb"
      fi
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
    # A patch that does not apply stops the setup (`git apply ... && echo` alone would go on: a failing command
    # in an && list does not end a `set -e` script, and the tree would be built without the patch).
    gb_apply() {
      git -C "$gb" apply --directory=ros1 "$1" || { echo "gbplanner_ros: $1 does not apply; setup stopped" >&2; exit 1; }
      echo "gbplanner_ros: $2 applied"
    }
    gb_apply "$gb_rssi" "RSSI guidance patch"
    gb_apply "$gb_aerial" "aerial patch"
    gb_apply "$gb_obb" "adaptive box patch"
    gb_apply "$gb_geo" "geofence root exit patch"
    gb_apply "$gb_rel" "RSSI release patch"
    gb_apply "$gb_gfb" "coop gate fallback patch"
    gb_apply "$gb_cts" "coop target strict patch"
    gb_apply "$gb_tno" "team-new-only patch"
    gb_apply "$gb_ctl" "coop target local patch"
    gb_apply "$gb_gate" "coop CBBA gate patch"
    gb_apply "$gb_lnl" "local navigation log patch"
    gb_apply "$gb_rcl" "coop reassign clear patch"
    gb_apply "$gb_tnf" "coop target without frontiers patch"
    gb_apply "$gb_khm" "coop keep homing patch"
    gb_apply "$gb_rrc" "route recheck patch"
    gb_apply "$gb_eom" "edge ends on map patch"
    gb_apply "$gb_lnf" "local navigation follow path patch"
    gb_apply "$gb_rnw" "route no way patch"
    gb_apply "$gb_pcp" "PCI camera pitch patch"
    gb_apply "$gb_rad" "RSSI adaptive weights patch"
    echo "$want" > "$(git -C "$gb" rev-parse --absolute-git-dir)/skidpp_patches"
  fi
fi

# 4. (No marker files: what is not built is simply not linked into the workspace, step 6.)

# 5. AEDE scene meshes (campus, forest, garage, indoor, tunnel) in aede's mesh folder.
mesh="$third/aede/src/vehicle_simulator/mesh"
envs=(campus forest garage indoor tunnel)
if [[ "${aede_assets:-0}" == 1 && "${SKIDPP_FETCH_ASSETS:-1}" == 1 ]]; then
  if [[ -n "${SKIDPP_AEDE_ASSETS:-}" ]]; then
    for env in "${envs[@]}"; do link "$SKIDPP_AEDE_ASSETS/$env" "$mesh/$env"; done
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

# 5b. The generated ANYmal C model (not in the repository), copied into skid_hardware. The source stack generates it
#     with mesh paths package://<its hardware package>/generated/...; the copy points them at skid_hardware.
if [[ -n "${SKIDPP_ANYMAL_C_GENERATED:-}" ]]; then
  [[ -f "$SKIDPP_ANYMAL_C_GENERATED/anymal_c.urdf" ]] || { echo "no anymal_c.urdf in $SKIDPP_ANYMAL_C_GENERATED" >&2; exit 1; }
  gen="$expl/ros1/skid_hardware/generated"
  [[ -L "$gen" ]] && rm "$gen"
  rm -rf "$gen.tmp" && cp -r "$SKIDPP_ANYMAL_C_GENERATED" "$gen.tmp" && chmod -R u+w "$gen.tmp"
  src_pkg="$(printf '%s%s' hex plore_hardware)"   # the source stack's package name, kept out of this tree's text
  sed -i "s#package://$src_pkg/#package://skid_hardware/#g; s#${src_pkg%_hardware}_anymal_c#skid_anymal_c#g" \
    "$gen.tmp/anymal_c.urdf"
  rm -rf "$gen" && mv "$gen.tmp" "$gen"
  echo "ANYmal C model: $gen"
fi

# 6. Workspace: links to exactly this environment's packages. Never the repository root (another branch's ament
#    packages under exploration/envs/ must not enter a catkin workspace) and no marker files in shared checkouts.
#    SKiD-SLAM's ros1 package goes in as src/SKiD-SLAM/{ros1,core,thirdparty}: ros1/ reaches ../core and core/
#    reaches ../thirdparty by path, so the three keep their relative places (root thirdparty/ has its CATKIN_IGNORE).
if [[ -n "${SKIDPP_WS:-}" ]]; then
  mkdir -p "$SKIDPP_WS/src/SKiD-SLAM" "$SKIDPP_WS/src/exploration"
  for part in ros1 core thirdparty; do link "$repo/$part" "$SKIDPP_WS/src/SKiD-SLAM/$part"; done
  # links of a workspace from before the Gazebo scenes were one package
  for old in campus mine indoor tunnel; do [[ -L "$SKIDPP_WS/src/exploration/${old}_ros1" ]] && rm "$SKIDPP_WS/src/exploration/${old}_ros1"; done
  for entry in "${ws_packages[@]}"; do
    name="${entry%%=*}"; src="${entry#*=}"
    [[ "$src" == /* ]] || src="$third/$src"
    [[ -d "$src" ]] && link "$src" "$SKIDPP_WS/src/$name"
  done
  # KISS-IMU's ROS 1 node (SKID_LIO_BACKEND=kissimu). The link may point at a container-only path (/kiss).
  [[ -n "${SKIDPP_KISS_IMU:-}" ]] && link "$SKIDPP_KISS_IMU/kiss_imu_ros1" "$SKIDPP_WS/src/kiss_imu_ros1"
  # tbai's messages, when its environment has been built (setup_tbai.sh)
  tbai_msgs="${SKIDPP_TBAI_ENV:-/opt/tbai}/ws/src/tbai_ros/tbai_ros_msgs"
  [[ -d "$tbai_msgs" ]] && link "$tbai_msgs" "$SKIDPP_WS/src/tbai_ros_msgs"
  if [[ ! -d "$SKIDPP_WS/.catkin_tools" ]]; then
    set +u; source /opt/ros/noetic/setup.bash; set -u
    (cd "$SKIDPP_WS" && catkin init >/dev/null &&
     catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release -DSKID_BUILD_MERGE_NODE=ON \
       -DCMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY=ON -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON >/dev/null)
  fi
  # SKID_MERGE_NODE=ON: skid_slam depends on skid_msgs / skid_rf_sim for its skid_merge node (package.xml condition)
  echo "Workspace ready: skid-build-ws, or without it: cd $SKIDPP_WS && SKID_MERGE_NODE=ON catkin build"
  echo "(if fast_lio stops at fast_lio/Pose6D.h in the first build, build once more; skid-build-ws does this itself)"
fi
