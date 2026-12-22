#!/usr/bin/env bash
# Run the Run13-compatible Campus configuration inside ROS 1 Noetic.
# The optional seed is a reproducibility knob, not part of the compatibility
# contract. With no seed argument, run_scene.sh keeps its own default.
set -euo pipefail

name=${1:-run13}
stop=${2:-1700}
seed=${3:-}

exploration=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
repo=$(dirname "$exploration")

kiss_root=${KISS_IMU_ROOT:-$repo/thirdparty/KISS-IMU}
kiss_py=${SKID_KISSIMU_PYTHONPATH:-$kiss_root/.pydeps38}
hf_ws=${SKID_HF_WS:-/hf_ws}
hf_src=${SKID_HF_SRC:-/hf_src}
hf_lib=${SKID_HF_LIB:-/hf_rt/lib}
tbai_env=${SSPP_TBAI_ENV:-${SKID_TBAI_ENV:-/tmp/tbai_env}}
ws=${SKID_WS:-/sspp_ws}
outputs=${SKID_OUTPUTS:-/sspp_outputs}

die() { echo "run13: $*" >&2; exit 2; }

[[ "$stop" =~ ^[0-9]+$ ]] || die "stop must be an integer"
[[ -z "$seed" || "$seed" =~ ^[0-9]+$ ]] || die "seed must be an integer"
want_kiss=d76083be402f817951c57f57711e64ee39bbc7b5
want_hf=6e2b3a8841d022552f83cfa90149ff2044645723
# Do not mutate .git during a run. This matters for containers that mount the
# repository metadata read-only. Checkout/setup is responsible for initializing
# submodules; the launcher only verifies the resolved commits.
kiss_checkout="$repo/thirdparty/KISS-IMU"
hf_checkout="$repo/thirdparty/holistic_fusion"
[[ -e "$kiss_checkout/.git" ]] || die "KISS-IMU submodule is not initialized: $kiss_checkout"
[[ -e "$hf_checkout/.git" ]] || die "Holistic Fusion submodule is not initialized: $hf_checkout"
[[ "$(git -C "$kiss_checkout" rev-parse HEAD 2>/dev/null)" == "$want_kiss" ]] || die "KISS-IMU is not pinned to $want_kiss"
[[ "$(git -C "$hf_checkout" rev-parse HEAD 2>/dev/null)" == "$want_hf" ]] || die "Holistic Fusion is not pinned to $want_hf"

[[ -f "$kiss_root/configs/sim/mid360.yaml" ]] || die "missing KISS-IMU Mid-360 config: $kiss_root"
[[ -f "$kiss_root/kiss_imu_ros1/scripts/kiss_imu_node.py" ]] || die "missing KISS-IMU ROS wrapper: $kiss_root"
[[ -d "$kiss_py" ]] || die "missing KISS-IMU Python deps: $kiss_py"
[[ -x "$hf_ws/devel/lib/anymal_estimator_graph/anymal_estimator_graph_node" ]] || die "missing built HF workspace: $hf_ws"
[[ -d "$hf_src/holistic_fusion" || -d "$hf_src" ]] || die "missing HF source: $hf_src"
[[ -d "$hf_lib" ]] || die "missing HF runtime libraries: $hf_lib"
[[ -d "$tbai_env" ]] || die "missing TBAI environment: $tbai_env"

mkdir -p "$outputs"
export SSPP_TBAI_ENV="$tbai_env" SKID_TBAI_ENV="$tbai_env"
export SSPP_KISS_IMU="$kiss_root" KISS_IMU_ROOT="$kiss_root"
export SKID_KISSIMU_PYTHONPATH="$kiss_py"
export SKID_WS="$ws" SKID_OUTPUTS="$outputs" SKID_SLOT=${SKID_SLOT:-43}
export SKID_CONFIG=sspp SKID_SCENE=campus T=10000 DLIM=10000 STOP="$stop"
export SKID_SIM_RTF_MAX=${SKID_SIM_RTF_MAX:-0.2}
if [[ -n "$seed" ]]; then
  export SKID_GAZEBO_SEED="$seed"
fi
export SKID_RVIZ=false SKID_GAZEBO_GUI=false SKID_RERUN=${SKID_RERUN:-true} SKID_RERUN_CONNECT=
export SKID_GB_COOP=on SKID_COOP_CBBA=on SKID_COOP_KEEP=on SKID_COOP_ROUTE_GATE=on
export SKID_COOP_MAPDUMP=on SKID_MASK_TEAMMATES=on SKID_COOP_NO_EXHAUSTED_PIN=on
# Preserve the original Run13 rendezvous contract: RSSI guidance moves each
# robot to the RF anchor and no planned meeting is imposed before fusion.
# The only new pre-fusion gate is in coop_node, where CBBA stays disabled until
# an accepted fusion callback arrives.
# Keep Run13's initial RSSI/anchor gathering phase.  This is pre-fusion
# registration guidance, not a CBBA/planned second meeting; post-fusion
# rendezvous remains disabled below.
export SKID_TBAI_TWIST=on SKID_WHOLE_TEAM_RENDEZVOUS=true SKID_WHOLE_TEAM_WAIT=explore
# Initial gathering is driven by RSSI and local measurements; no fixed meeting
# point is installed in the cooperative steering layer.
export SKID_INITIAL_MEETING=off
# Run13 uses the native RSSI-gradient rendezvous.  The local sweep is only an
# optional diagnostic and moves robots away from the original Run13 geometry.
export SKID_RSSI_PROBE_SWEEP_M=0.0
export SKID_RSSI_AERIAL_BOOTSTRAP_M=2.0
export SKID_RSSI_GBPLANNER=true SKID_RSSI_ANCHOR_ESTIMATE=true
export SKID_RSSI_ANCHOR_MIN_BASELINE_M=4.0 SKID_RSSI_ANCHOR_MIN_SAMPLES=20
export SKID_RSSI_GUIDE_UNTIL_TEAM_JOINED=true SKID_RSSI_CUE_MIX=true
export SKID_RSSI_MIN_CUE_CONFIDENCE=0.0
# Make the pre-fusion GBPlanner route ranking follow the live RSSI cue when a
# valid cue exists; RSSI cue mixing is disabled after the merge phase.
export SKID_RSSI_GB_WEIGHT_MAX=1.0 SKID_RSSI_GB_FRONTIER_LAMBDA=1.0
export SKID_MEET=periodic SKID_MEET_DIRECT=on SKID_MEET_COPRESENCE=on
export SKID_ROBOT_GRAPH_NOISE=marginal SKID_ART_GOAL_FIX=on SKID_ART_LOG_GOAL_CHECK=true
export SKID_ART_REFUSAL_DUMP_S=10 SKID_COOP_WAY_PROGRESS=on SKID_COOP_AGREED_REGION=on
export SKID_SCAN_TIMEOUT_FIX=on SKID_GRAVITY_LATCH_FIX=on SKID_GEOFENCE_CLEAR_START=true
export SKID_ANYMAL_NAV_FIX=on SKID_DRONE_GROUND_CAP=on
# A failed navigation goal must be returned to CBBA, and a robot with no
# assignment must be allowed to re-auction newly mapped frontier.  Without
# these two switches ANYmal can remain empty after ART reports no_solution.
export SKID_RELAY_LINK_MODE=rssi SKID_COOP_IDLE_ROUND=on SKID_COOP_UNREACHABLE_GIVEBACK=on SKID_RSSI_RELEASE_FIX=on SKID_COOP_GATE_FALLBACK=on
export SKID_HOLD_TILE_LOG=on SKID_MERGE_MIN_AREA=6 SKID_INLIER_GROUND=level
export SKID_MATE_ARRIVAL_LEVEL=on SKID_STEER_CONTINUE_DEADLINE=on
export SKID_R1_LIO_BACKEND=fastlio SKID_R2_LIO_BACKEND=${SKID_R2_LIO_BACKEND:-fastlio_hf} SKID_R3_LIO_BACKEND=kissimu
export SKID_HF_WS="$hf_ws" SKID_HF_SRC="$hf_src" SKID_HF_LIB="$hf_lib"
export SKID_HF_OUTPUT=est SKID_HF_IMU_TOPIC=/robot2/imu/data SKID_HF_INIT_GATE=on
export SKID_HF_RESPAWN=on SKID_COOP_CONTINUE_REKEY=on SKID_COOP_GAIN_ENVELOPE=on
# No planned second meeting. Registration/fusion events are the only trigger
# for a later CBBA re-auction.
export SKID_MEET_MAX_GAP_S=720
# Release-on-arrival CBBA (docs/RUN13_HANDOFF.md section 6): off keeps the 6QKxG0 behaviour.
export SKID_COOP_RELEASE_ON_ARRIVAL=${SKID_COOP_RELEASE_ON_ARRIVAL:-off}
export SKID_COOP_KEEP_TARGET=${SKID_COOP_KEEP_TARGET:-off}
export SKID_COOP_FREE_LOCAL=${SKID_COOP_FREE_LOCAL:-off}
export SKID_COOP_IDLE_GAP=${SKID_COOP_IDLE_GAP:-off}
export SKID_COOP_TARGET_LOCAL=${SKID_COOP_TARGET_LOCAL:-off}
export SKID_COOP_AUCTION_MIN_GAP_S=${SKID_COOP_AUCTION_MIN_GAP_S:-0}
export SKID_INTRA_NATURAL=${SKID_INTRA_NATURAL:-off}
# Intra-robot loops must agree with the keyframes' relative pose (yaw 30 deg, translation 2.0 m): off = as before.
export SKID_INTRA_ODOM_CONSISTENCY=${SKID_INTRA_ODOM_CONSISTENCY:-off}
export SKID_HF_ANCHOR_SETTLE_S=${SKID_HF_ANCHOR_SETTLE_S:-0}
export SKID_HF_BAG=${SKID_HF_BAG:-off}
export SKID_HF_QR=${SKID_HF_QR:-off}
export SKID_HF_FALLBACK=${SKID_HF_FALLBACK:-off}
export SKID_R2_SENSOR_BAG_S=${SKID_R2_SENSOR_BAG_S:-0}
export SKID_HF_ANCHOR_LEVEL=${SKID_HF_ANCHOR_LEVEL:-off}
export SKID_COOP_FREE_EXPLORE_S=${SKID_COOP_FREE_EXPLORE_S:-0}
# ANYmal speed (m/s): empty keeps the platform's 0.3 m/s (local planner, path follower, ART max_lon_vel, GBPlanner
# v_max and the bridge's commit speed follow the same value).
export SKID_R2_MAX_SPEED=${SKID_R2_MAX_SPEED:-}
export SKID_MEET_NEAR=on SKID_MEET_WAYS_ONLY=on SKID_MEET_TIMEBOX=on SKID_MEET_WINDOW=on SKID_MEET_REFILL=off
export SKID_INTRA_LOOP=on SKID_INTRA_AT_MEETINGS=on SKID_INTRA_ROBOTS=
export SKID_TBAI_RESTART_TF_GUARD=on SKID_ART_MAP_STALE=on SKID_TF_TREE_FIX=on
export SKID_CROSS_LEVEL_GATE=on SKID_COOP_UNREACHABLE_MARGIN_M=0.45
export SKID_COOP_CONSUMED_CONFIRM=on SKID_COOP_AIR_BAND=on SKID_DRONE_GROUND_CAP=on
# Drone below the height band (anchor_run_HvnWsl, stuck from 501 s): three separate switches, off = as before.
export SKID_AERIAL_BELOW_BAND_CLIMB=${SKID_AERIAL_BELOW_BAND_CLIMB:-off}
export SKID_AERIAL_INFLIGHT_HEIGHT=${SKID_AERIAL_INFLIGHT_HEIGHT:-off}
export SKID_DRONE_GROUND_CAP_STALE=${SKID_DRONE_GROUND_CAP_STALE:-off}

echo "run13=$name source=$(git -C "$repo" rev-parse HEAD) kiss=$want_kiss holistic_fusion=$want_hf seed=${seed:-run_scene-default} stop=$stop"
cd "$exploration"
exec bash scripts/run_scene.sh
